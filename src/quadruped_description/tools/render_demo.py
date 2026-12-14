#!/usr/bin/env python3
"""Q100 演示视频离线渲染器。

用仓库里真实的控制代码（quadruped_bringup/scripts/q100_ctrl.py）驱动步态，
软件光栅化输出帧序列，再交给 ffmpeg 合成 MP4 / GIF。
不需要 ROS、Gazebo、GPU，任何装了 numpy + Pillow + ffmpeg 的机器都能复现。

说明：这是"步态运动学可视化"，不是 Gazebo 物理录像。足端轨迹、关节角、
相位关系全部来自真实控制器；机身姿态做了理想化（保持水平）。

用法：
  python render_demo.py                      # 渲染完整演示 -> out_demo/
  python render_demo.py --fps 30 --seconds 13
选项：
  --out DIR       帧与视频输出目录（默认 build/demo）
  --fps N         帧率（默认 30）
  --width N       视频宽度（默认 1280，内部 2x 超采样）
  --no-video      只出帧，不调用 ffmpeg
"""
import argparse
import math
import os
import struct
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

# ---------------------------------------------------------------- 路径
TOOLS = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(TOOLS)
ROOT = os.path.dirname(os.path.dirname(PKG))
MESH = os.path.join(PKG, "meshes")
BRINGUP = os.path.join(os.path.dirname(PKG), "quadruped_bringup", "scripts")
sys.path.insert(0, BRINGUP)

import q100_ctrl as C  # noqa: E402  真实控制核心

# ---------------------------------------------------------------- 视觉常量
BG_TOP = (13, 17, 23)
BG_BOTTOM = (22, 30, 41)
FLOOR = (18, 24, 33)
GRID_MINOR = (40, 52, 68)
GRID_MAJOR = (64, 80, 100)
INK = (230, 237, 243)
SUB = (139, 148, 158)
ACCENT = (248, 81, 73)          # GitHub 红
ACCENT_SOFT = (255, 138, 128)
BLUE = (88, 166, 255)
GREEN = (63, 185, 80)
AMBER = (210, 153, 34)

COL_BODY = (104, 114, 128)
COL_HEAD = (118, 128, 142)
COL_LIDAR = (226, 112, 52)
COL_THIGH = (82, 90, 102)
COL_CALF = (66, 72, 82)
COL_FOOT = (232, 238, 244)

FONT_CN = "C:/Windows/Fonts/msyh.ttc"
FONT_CN_BD = "C:/Windows/Fonts/msyhbd.ttc"
FONT_MONO_BD = "C:/Windows/Fonts/consolab.ttf"
FONT_MONO = "C:/Windows/Fonts/consola.ttf"


# ---------------------------------------------------------------- 网格
def read_stl(name):
    with open(os.path.join(MESH, name), "rb") as f:
        data = f.read()
    n = struct.unpack_from("<I", data, 80)[0]
    tris = np.zeros((n, 3, 3))
    off = 84
    for i in range(n):
        vals = struct.unpack_from("<12fH", data, off)
        off += 50
        tris[i] = np.array(vals[3:12]).reshape(3, 3)
    return tris


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def transform(mesh, R, t):
    return (mesh @ R.T) + np.asarray(t)


# ---------------------------------------------------------------- 相机
class Camera:
    def __init__(self, width, height, fov_deg=34.0):
        self.W, self.H = width, height
        self.fov = math.radians(fov_deg)

    def set_view(self, eye, target, up=(0, 0, 1)):
        eye = np.asarray(eye, float)
        target = np.asarray(target, float)
        f = target - eye
        f /= np.linalg.norm(f)
        up = np.asarray(up, float)
        s = np.cross(f, up)
        s /= np.linalg.norm(s)
        u = np.cross(s, f)
        self.eye, self.s, self.u, self.f = eye, s, u, f
        self.focal = 0.5 * self.H / math.tan(self.fov / 2)

    def project(self, pts):
        d = np.asarray(pts, float) - self.eye
        x = d @ self.s
        y = d @ self.u
        z = d @ self.f
        z = np.maximum(z, 1e-3)
        sx = self.W / 2 + self.focal * x / z
        sy = self.H / 2 - self.focal * y / z
        return np.stack([sx, sy], -1), z


# ---------------------------------------------------------------- 场景状态
def smoothstep(u):
    u = max(0.0, min(1.0, u))
    return u * u * (3 - 2 * u)


class Scene:
    """时间轴：站立 -> 对角小跑 -> 停止 -> 弹跳 -> 站立。"""

    HEIGHT = 0.29          # 与 quadruped_gait.py 的 --height 默认值一致
    DUTY = 0.66            # 与 --duty 默认值一致

    def __init__(self, fps):
        self.fps = fps
        self.ctrl = C.QuadrupedController(height=self.HEIGHT, freq=1.7,
                                          duty=self.DUTY)
        self.ctrl.set_cmd(0.0, 0.0, 0.0)
        self.forward = 0.0          # 累计前进距离（驱动地面滚动）
        self.joints = [self.ctrl.stand_joints()[j] for j in C.JOINTS]
        self.mode = "stand"
        self.phase_label = "站立"
        self.speed_cmd = 0.45
        self.t = 0.0
        self.jump_t = None
        self.jump_body_z = self.HEIGHT
        self.jump_leg_h = self.HEIGHT
        self.jump_vz = 0.0

    # ---- 时间轴参数
    T_STAND = 1.0
    T_TROT = 8.2
    T_STOP = 0.9
    T_JUMP = 2.6

    def total_time(self):
        return self.T_STAND + self.T_TROT + self.T_STOP + self.T_JUMP

    def step(self):
        dt = 1.0 / self.fps
        self.t += dt
        t = self.t

        if t < self.T_STAND:
            self.mode = "stand"
            self.phase_label = "站立保持"
            self.ctrl.set_cmd(0.0, 0.0, 0.0)
            joints, _ = self.ctrl.step(dt)
            self.joints = list(joints)
            self.jump_body_z = self.HEIGHT
            return

        if t < self.T_STAND + self.T_TROT:
            self.mode = "trot"
            self.phase_label = "对角小跑"
            self.ctrl.set_cmd(self.speed_cmd, 0.0, 0.0)
            joints, _ = self.ctrl.step(dt)
            self.joints = list(joints)
            self.forward += self.speed_cmd * self.ctrl.speed_scale * dt
            self.jump_body_z = self.HEIGHT
            return

        if t < self.T_STAND + self.T_TROT + self.T_STOP:
            self.mode = "stop"
            self.phase_label = "减速停止"
            self.ctrl.set_cmd(0.0, 0.0, 0.0)
            joints, _ = self.ctrl.step(dt)
            self.joints = list(joints)
            self.jump_body_z = self.HEIGHT
            return

        # ---------------- 弹跳（简化垂直动力学，参数取自 q100_ctrl.JUMP_*）
        self.mode = "jump"
        jt = t - (self.T_STAND + self.T_TROT + self.T_STOP)
        self.jump_t = jt

        CROUCH_T, PUSH_T = C.JUMP_CROUCH_T, C.JUMP_PUSH_T      # 0.42 / 0.18
        H0, HC = self.HEIGHT, C.JUMP_CROUCH                      # 0.29 / 0.135
        HMAX = C.JUMP_LAUNCH                                    # 0.405
        V_TAKEOFF = 1.18
        G = 9.8

        if jt < CROUCH_T:
            u = smoothstep(jt / CROUCH_T)
            z = H0 + (HC - H0) * u
            leg_h = z
            self.phase_label = "蓄力"
            self.jump_vz = (HC - H0) / CROUCH_T * 0.6
        elif jt < CROUCH_T + PUSH_T:
            u = (jt - CROUCH_T) / PUSH_T
            z = HC + (HMAX - HC) * (u * u)
            leg_h = z
            self.phase_label = "蹬伸"
            self.jump_vz = (HMAX - HC) * 2 * u / PUSH_T
        else:
            tf = jt - CROUCH_T - PUSH_T
            z_flight = HMAX + V_TAKEOFF * tf - 0.5 * G * tf * tf
            if z_flight >= HMAX - 0.001 and tf < 0.85:
                z = z_flight
                leg_h = HMAX
                self.phase_label = "腾空"
                self.jump_vz = V_TAKEOFF - G * tf
            else:
                # 落地：阻尼余弦回弹，把冲击拉长成可见的缓冲
                if not hasattr(self, "land_tau0"):
                    self.land_tau0 = tf
                tau = tf - self.land_tau0
                amp = 0.130
                z = H0 + amp * math.exp(-6.5 * tau) * math.cos(10.5 * tau)
                leg_h = max(z, 0.105)
                self.phase_label = "落地缓冲" if tau < 0.55 else "站立保持"
                self.jump_vz = -amp * 6.5 * math.exp(-6.5 * tau) * math.cos(
                    10.5 * tau) - amp * 10.5 * math.exp(-6.5 * tau) * math.sin(
                    10.5 * tau)

        self.jump_body_z = z
        self.jump_leg_h = leg_h
        self.joints = [self.ctrl.stand_joints(leg_h)[j] for j in C.JOINTS]

    # ---- 当前机身高度 / 前进距离
    def body_z(self):
        return self.jump_body_z if self.mode == "jump" else self.HEIGHT

    # ---- 相位信息（四条腿 支撑/摆动）
    def leg_phase(self, leg):
        if self.mode != "trot":
            return 1.0 if self.mode in ("stand", "stop") else 0.0
        u = (self.ctrl.phase + C.PHASE[leg]) % 1.0
        return u


# ---------------------------------------------------------------- 绘制
class Renderer:
    def __init__(self, width, height, ss=2):
        self.W, self.H = width, height
        self.ss = ss
        self.cam = Camera(width * ss, height * ss)
        self.cam_az = -95.0
        self.cam_el = 13.0
        self.cam_dist = 1.34
        self.meshes = {
            "body": read_stl("body.stl"),
            "head": read_stl("head.stl"),
            "lidar": read_stl("lidar.stl"),
            "thigh": read_stl("thigh.stl"),
            "calf": read_stl("calf.stl"),
        }
        self._bg = self._make_bg()
        self._fonts = {}

    def font(self, path, size):
        key = (path, size)
        if key not in self._fonts:
            self._fonts[key] = ImageFont.truetype(path, size * self.ss)
        return self._fonts[key]

    def _make_bg(self):
        W, H = self.W * self.ss, self.H * self.ss
        grad = np.zeros((H, W, 3), np.uint8)
        for y in range(H):
            u = y / (H - 1)
            col = np.array(BG_TOP) * (1 - u) + np.array(BG_BOTTOM) * u
            grad[y, :] = col.astype(np.uint8)
        return Image.fromarray(grad)

    # ---- 装配机器人（返回带颜色的三角面列表，世界坐标）
    def robot_parts(self, scene):
        z0 = scene.body_z()
        parts = []

        def add(mesh, R, t, color):
            if R is None:
                parts.append((transform(mesh, np.eye(3), t), color))
            else:
                parts.append((transform(mesh, R, t), color))

        add(self.meshes["body"], None, (0, 0, z0), COL_BODY)
        add(self.meshes["head"], None, (0.228, 0, z0), COL_HEAD)
        add(self.meshes["lidar"], None, (-0.05, 0, z0 + 0.108), COL_LIDAR)

        for leg in C.LEGS:
            q1 = scene.joints[C.JOINTS.index(f"{leg}_hip_joint")]
            q2 = scene.joints[C.JOINTS.index(f"{leg}_thigh_joint")]
            q3 = scene.joints[C.JOINTS.index(f"{leg}_calf_joint")]
            hx = C.HIP_X_SIGN[leg] * C.HIP_X
            hy = C.SIDE[leg] * 0.125
            hip = np.array([hx, hy, z0])
            R_hip = rot_x(q1)
            R_thigh = R_hip @ rot_y(q2)
            add(self.meshes["thigh"], R_thigh, hip, COL_THIGH)
            knee = hip + R_thigh @ np.array([0, 0, -C.L_THIGH])
            R_calf = R_hip @ rot_y(q2 + q3)
            add(self.meshes["calf"], R_calf, knee, COL_CALF)

        return parts

    def feet_world(self, scene):
        """足端世界坐标（两段式 FK：大腿 -> 膝 -> 小腿），用于接地高亮与足印。"""
        z0 = scene.body_z()
        feet = {}
        for leg in C.LEGS:
            q1 = scene.joints[C.JOINTS.index(f"{leg}_hip_joint")]
            q2 = scene.joints[C.JOINTS.index(f"{leg}_thigh_joint")]
            q3 = scene.joints[C.JOINTS.index(f"{leg}_calf_joint")]
            hx = C.HIP_X_SIGN[leg] * C.HIP_X
            hy = C.SIDE[leg] * 0.125
            hip = np.array([hx, hy, z0])
            R_hip = rot_x(q1)
            R_thigh = R_hip @ rot_y(q2)
            knee = hip + R_thigh @ np.array([0, 0, -C.L_THIGH])
            R_calf = R_hip @ rot_y(q2 + q3)
            p = knee + R_calf @ np.array([0, 0, -C.L_CALF])
            p[2] -= C.FOOT_R
            feet[leg] = p
        return feet

    # ---- 地面
    def draw_ground(self, draw, scene):
        W, H = self.W * self.ss, self.H * self.ss
        # 大地面
        quad = np.array([[-8, -8, 0], [8, -8, 0], [8, 8, 0], [-8, 8, 0]], float)
        pts, _ = self.cam.project(quad)
        draw.polygon([tuple(p) for p in pts], fill=FLOOR)

        # 机身下方的一块柔光（让主体从暗背景里浮出来）
        glow = np.array([[x, y, 0.001] for x in (-0.55, 0.65) for y in (-0.42, 0.42)])
        gpts, _ = self.cam.project(glow[[0, 1, 3, 2]])
        draw.polygon([tuple(p) for p in gpts], fill=(26, 34, 46))

        scroll = scene.forward
        # 纵向线（行进方向）
        for y in np.arange(-1.5, 1.51, 0.5):
            xs = np.linspace(-6, 6, 2)
            pts3 = np.array([[x, y, 0] for x in xs])
            p2, _ = self.cam.project(pts3)
            draw.line([tuple(p2[0]), tuple(p2[1])], fill=GRID_MINOR,
                      width=max(1, self.ss // 2))
        # 横向刻度线（随前进滚动）
        step = 0.25
        off = scroll % step
        x = -3.0 - off
        while x <= 3.0:
            major = abs(((x - scroll) / 0.5) - round((x - scroll) / 0.5)) < 1e-6
            # 每 1 m 一条更亮的线
            dist = x - scroll
            bright = abs(dist - round(dist)) < 1e-6
            pts3 = np.array([[x, -1.5, 0], [x, 1.5, 0]])
            p2, _ = self.cam.project(pts3)
            draw.line([tuple(p2[0]), tuple(p2[1])],
                      fill=GRID_MAJOR if bright else GRID_MINOR,
                      width=max(1, self.ss // 2))
            x += step

        # 足印：每次落足留一个点，随时间淡出
        for p in getattr(scene, "prints", []):
            age = scene.t - p[3]
            if age > 4.0:
                continue
            alpha = max(0.0, 1.0 - age / 4.0)
            q = np.array([[p[0], p[1], 0.001]])
            p2, _ = self.cam.project(q)
            r = 2.6 * self.ss
            base = np.array(FLOOR)
            col = base + (np.array((70, 120, 90)) - base) * (0.55 * alpha)
            draw.ellipse([p2[0][0] - r, p2[0][1] - r,
                          p2[0][0] + r, p2[0][1] + r],
                         fill=tuple(int(v) for v in col))

    # ---- 机器人本体
    def draw_robot(self, draw, scene):
        parts = self.robot_parts(scene)
        light1 = np.array([0.45, -0.65, 0.62])
        light1 /= np.linalg.norm(light1)
        light2 = np.array([-0.6, 0.35, 0.4])
        light2 /= np.linalg.norm(light2)

        tris_all = []
        cols_all = []
        for tris, color in parts:
            n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
            ln = np.linalg.norm(n, axis=1, keepdims=True)
            n = n / np.where(ln == 0, 1, ln)
            # 主光 + 补光 + 来自相机的轮廓光
            lam = np.clip(n @ light1, 0, 1) * 0.70 + np.clip(n @ light2, 0, 1) * 0.30
            view = self.cam.eye - tris.mean(1)
            view /= np.maximum(np.linalg.norm(view, axis=1, keepdims=True), 1e-6)
            rim = np.clip(np.abs(n * view).sum(1), 0, 1) ** 3
            shade = 0.42 + 0.72 * lam
            cols = np.clip(np.array(color)[None, :] * shade[:, None], 0, 255)
            cols = np.clip(cols + np.array([20, 34, 52])[None, :] * rim[:, None],
                           0, 255)
            tris_all.append(tris)
            cols_all.append(cols)
        tris = np.concatenate(tris_all, 0)
        cols = np.concatenate(cols_all, 0)

        p2, depth = self.cam.project(tris.reshape(-1, 3))
        p2 = p2.reshape(-1, 3, 2)

        # 背面剔除（屏幕空间有向面积）
        a = p2[:, 1] - p2[:, 0]
        b = p2[:, 2] - p2[:, 0]
        area = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
        keep = np.abs(area) > 1e-6
        tris, cols, p2 = tris[keep], cols[keep], p2[keep]
        area = area[keep]
        # 保证法线朝外：朝相机的三角面不翻转颜色，背面剔除靠深度排序+朝向
        order = np.argsort(-depth.reshape(-1, 3)[keep].mean(1))
        for i in order:
            poly = [(float(p2[i, k, 0]), float(p2[i, k, 1])) for k in range(3)]
            c = tuple(int(v) for v in cols[i])
            draw.polygon(poly, fill=c, outline=tuple(int(v * 0.82) for v in c))

        # 足端接触点
        feet = self.feet_world(scene)
        for leg, p in feet.items():
            contact = False
            if scene.mode in ("stand", "stop", "jump"):
                contact = True if scene.mode != "jump" else (
                    abs(p[2]) < 0.012)
            else:
                u = (scene.ctrl.phase + C.PHASE[leg]) % 1.0
                contact = u < scene.ctrl.duty
            q2d, _ = self.cam.project([p])
            r = 4.0 * self.ss
            col = GREEN if contact else AMBER
            x, y = q2d[0]
            draw.ellipse([x - r, y - r, x + r, y + r], fill=col)

    # ---- HUD
    def draw_hud(self, draw, scene, frame_idx, n_frames):
        S = self.ss
        W, H = self.W * S, self.H * S
        pad = 34 * S

        f_title = self.font(FONT_CN_BD, 26)
        f_sub = self.font(FONT_CN, 13)
        f_mono = self.font(FONT_MONO_BD, 14)
        f_small = self.font(FONT_CN, 12)

        # 标题
        draw.text((pad, pad - 4 * S), "Q100 四足机器狗", font=f_title, fill=INK)
        draw.text((pad, pad + 30 * S), "ROS 2 + Gazebo Harmonic · 步态运动学可视化",
                  font=f_sub, fill=SUB)

        # 右上角状态
        label = {"stand": "STAND", "stop": "STOP", "trot": "TROT",
                 "jump": "JUMP"}[scene.mode]
        txt = f"{label} · {scene.phase_label}"
        f_hud = self.font(FONT_CN, 13)
        tw = draw.textlength(txt, font=f_hud)
        bx = W - pad - tw - 40 * S
        by = pad - 4 * S
        draw.rounded_rectangle([bx, by, bx + tw + 40 * S, by + 30 * S],
                               radius=8 * S, fill=(26, 33, 43),
                               outline=(46, 60, 78), width=S)
        col = {"trot": BLUE, "jump": ACCENT_SOFT}.get(scene.mode, SUB)
        draw.ellipse([bx + 10 * S, by + 11 * S, bx + 18 * S, by + 19 * S], fill=col)
        draw.text((bx + 24 * S, by + 6 * S), txt, font=f_hud, fill=INK)

        # 左下：相位条
        base_y = H - pad - 68 * S
        draw.text((pad, base_y - 24 * S), "步态相位", font=f_small, fill=SUB)
        bw, bh = 250 * S, 8 * S
        bx0 = pad
        f_leg = self.font(FONT_MONO_BD, 10)
        for i, leg in enumerate(C.LEGS):
            y = base_y + i * 17 * S
            tag = {"front_left": "FL", "front_right": "FR",
                   "rear_left": "RL", "rear_right": "RR"}[leg]
            draw.text((bx0, y - 5 * S), tag, font=f_leg, fill=SUB)
            x0 = bx0 + 30 * S
            draw.rounded_rectangle([x0, y, x0 + bw, y + bh], radius=bh // 2,
                                   fill=(30, 38, 50))
            if scene.mode == "trot":
                u = (scene.ctrl.phase + C.PHASE[leg]) % 1.0
                duty = scene.ctrl.duty
                seg = int(bw * duty)
                if u < duty:
                    draw.rounded_rectangle([x0, y, x0 + seg, y + bh],
                                           radius=bh // 2, fill=(45, 96, 158))
                else:
                    draw.rounded_rectangle([x0 + seg, y, x0 + bw, y + bh],
                                           radius=bh // 2, fill=(88, 64, 34))
                px = x0 + bw * u
                draw.rectangle([px - 1 * S, y - 3 * S, px + 1 * S, y + bh + 3 * S],
                               fill=INK)
            else:
                fill = (45, 96, 158) if scene.mode in ("stand", "stop") else (88, 64, 34)
                draw.rounded_rectangle([x0, y, x0 + bw, y + bh], radius=bh // 2,
                                       fill=fill)

        # 右下：距离 / 帧
        f_big = self.font(FONT_MONO_BD, 22)
        dist = f"{scene.forward:5.2f} m"
        label2 = "已前进"
        tw2 = draw.textlength(label2, font=f_small)
        dw = draw.textlength(dist, font=f_big)
        draw.text((W - pad - dw, H - pad - 30 * S), dist, font=f_big, fill=INK)
        draw.text((W - pad - dw, H - pad - 4 * S), label2, font=f_small, fill=SUB)

        # 进度条（极简）
        prog = frame_idx / max(1, n_frames - 1)
        draw.rectangle([0, H - 3 * S, int(W * prog), H], fill=(60, 70, 84))

    def render(self, scene, frame_idx, n_frames):
        S = self.ss
        W, H = self.W * S, self.H * S
        img = self._bg.copy()
        draw = ImageDraw.Draw(img)

        # 相机：缓慢环绕，弹跳时抬升目标
        t = scene.t
        az = math.radians(self.cam_az + 5 * math.sin(t * 0.32))
        el = math.radians(self.cam_el + 2 * math.sin(t * 0.21))
        z_target = 0.24 + 0.55 * max(0.0, scene.body_z() - 0.32)
        target = np.array([0.02, 0.0, z_target])
        dist = self.cam_dist + 0.12 * max(0.0, scene.body_z() - 0.32)
        eye = target + dist * np.array([math.cos(el) * math.cos(az),
                                        math.cos(el) * math.sin(az),
                                        math.sin(el)])
        self.cam.set_view(eye, target)

        self.draw_ground(draw, scene)

        # 机身投影阴影（一块柔和的暗色椭圆，避免四团黑斑）
        z = scene.body_z()
        lift = max(0.0, z - Scene.HEIGHT)
        shadow = np.array([[-0.30, -0.13, 0.002], [0.30, 0.13, 0.002],
                           [0.30, -0.13, 0.002], [-0.30, 0.13, 0.002]])
        p2, _ = self.cam.project(shadow)
        cx = (p2[0][0] + p2[1][0]) / 2
        cy = (p2[0][1] + p2[1][1]) / 2
        rx = abs(p2[1][0] - p2[0][0]) * 0.52 * (1.0 + 0.5 * lift)
        ry = abs(p2[1][1] - p2[0][1]) * 0.34 * (1.0 + 0.5 * lift)
        draw.ellipse([cx - rx, cy - ry, cx + rx, cy + ry], fill=(17, 22, 30))
        draw.ellipse([cx - rx * 0.6, cy - ry * 0.6,
                      cx + rx * 0.6, cy + ry * 0.6], fill=(15, 20, 27))

        self.draw_robot(draw, scene)
        self.draw_hud(draw, scene, frame_idx, n_frames)

        img = img.resize((self.W, self.H), Image.LANCZOS)
        return img


# ---------------------------------------------------------------- 主流程
def pick_ffmpeg():
    import shutil
    p = shutil.which("ffmpeg")
    if p:
        return p
    for cand in (r"D:\ffmpeg-n9.0-latest-win64-gpl-9.0\bin\ffmpeg.exe",
                 r"C:\ffmpeg\bin\ffmpeg.exe"):
        if os.path.isfile(cand):
            return cand
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "build", "demo"))
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--no-video", action="store_true")
    args = ap.parse_args()

    height = int(args.width * 9 / 16)
    os.makedirs(args.out, exist_ok=True)

    scene = Scene(args.fps)
    n_frames = int(round(scene.total_time() * args.fps))
    renderer = Renderer(args.width, height, ss=2)

    print(f"渲染 {n_frames} 帧 @ {args.width}x{height}, fps={args.fps}")
    scene.prints = []
    prev_u = {(leg): (scene.ctrl.phase + C.PHASE[leg]) % 1.0 for leg in C.LEGS}
    for i in range(n_frames):
        scene.step()
        # 检测"落足"（相位回绕）并记录足印
        if scene.mode == "trot":
            feet = renderer.feet_world(scene)
            for leg in C.LEGS:
                u = (scene.ctrl.phase + C.PHASE[leg]) % 1.0
                if u < prev_u[leg]:
                    p = feet[leg]
                    scene.prints.append((scene.forward + p[0], p[1], 0.0, scene.t))
                prev_u[leg] = u
        img = renderer.render(scene, i, n_frames)
        img.save(os.path.join(args.out, f"frame_{i:04d}.png"))
        if (i + 1) % 30 == 0 or i + 1 == n_frames:
            print(f"  {i + 1}/{n_frames}")

    if args.no_video:
        return
    ff = pick_ffmpeg()
    if not ff:
        print("未找到 ffmpeg，跳过视频合成")
        return

    mp4 = os.path.join(args.out, "q100-demo.mp4")
    subprocess.run([ff, "-y", "-framerate", str(args.fps), "-i",
                    os.path.join(args.out, "frame_%04d.png"),
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "19",
                    "-movflags", "+faststart", mp4], check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print("MP4 ->", mp4)

    gif = os.path.join(args.out, "q100-demo.gif")
    subprocess.run([ff, "-y", "-i", mp4, "-vf",
                    "fps=15,scale=720:-1:flags=lanczos,split[s0][s1];"
                    "[s0]palettegen=max_colors=128[p];[s1][p]paletteuse=dither=bayer",
                    gif], check=True, stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL)
    print("GIF ->", gif)
    print("封面 -> frame_0000.png")


if __name__ == "__main__":
    main()
