#!/usr/bin/env python3
"""Q100 四足机器狗网格生成器：按实机尺寸生成二进制 STL。

坐标系约定：x 前、y 左、z 上，单位米。
网格原点 = 对应 link 原点（大腿/小腿取关节中心，向下延伸 -z）。

用法: python3 generate_meshes.py [输出目录]
"""
import math
import os
import struct
import sys

# ---------------------------------------------------------------- STL 工具

def _rot_x(p, ang):
    c, s = math.cos(ang), math.sin(ang)
    y, z = p[1] * c - p[2] * s, p[1] * s + p[2] * c
    return (p[0], y, z)


def _rot_y(p, ang):
    c, s = math.cos(ang), math.sin(ang)
    x, z = p[0] * c + p[2] * s, -p[0] * s + p[2] * c
    return (x, p[1], z)


def _rot_z(p, ang):
    c, s = math.cos(ang), math.sin(ang)
    x, y = p[0] * c - p[1] * s, p[0] * s + p[1] * c
    return (x, y, p[2])


def _move(p, t):
    return (p[0] + t[0], p[1] + t[1], p[2] + t[2])


def box_tris(cx, cy, cz, sx, sy, sz, rx=0.0, ry=0.0, rz=0.0):
    """轴对齐长方体（可绕自身中心转 rx/ry/rz），返回三角形列表。"""
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    v = [(sx0, sy0, sz0)
         for sx0 in (-hx, hx) for sy0 in (-hy, hy) for sz0 in (-hz, hz)]
    faces = [
        ((4, 5, 7, 6), (1, 0, 0)),    # +x
        ((1, 0, 2, 3), (-1, 0, 0)),   # -x
        ((6, 7, 3, 2), (0, 1, 0)),    # +y
        ((0, 1, 5, 4), (0, -1, 0)),   # -y
        ((5, 1, 3, 7), (0, 0, 1)),    # +z
        ((0, 4, 6, 2), (0, 0, -1)),   # -z
    ]
    tris = []
    for idx, _n in faces:
        pts = [v[i] for i in idx]
        pts = [_move(_rot_z(_rot_y(_rot_x(p, rx), ry), rz), (cx, cy, cz))
               for p in pts]
        a, b, c, d = pts
        tris += [(a, b, c), (a, c, d)]
    return tris


def cylinder_tris(cx, cy, cz, r, h, axis="z", seg=36, r_top=None):
    """圆柱/圆台。axis 为轴向。"""
    r_top = r if r_top is None else r_top
    hh = h / 2.0
    ring = [(math.cos(2 * math.pi * i / seg) * r,
             math.sin(2 * math.pi * i / seg) * r) for i in range(seg)]
    ring_t = [(math.cos(2 * math.pi * i / seg) * r_top,
               math.sin(2 * math.pi * i / seg) * r_top) for i in range(seg)]

    def pt(uv, d):
        if axis == "z":
            return (cx + uv[0], cy + uv[1], cz + d)
        if axis == "x":
            return (cx + d, cy + uv[0], cz + uv[1])
        return (cx + uv[0], cy + d, cz + uv[1])

    if axis == "z":
        bot_c, top_c = (cx, cy, cz - hh), (cx, cy, cz + hh)
    elif axis == "x":
        bot_c, top_c = (cx - hh, cy, cz), (cx + hh, cy, cz)
    else:
        bot_c, top_c = (cx, cy - hh, cz), (cx, cy + hh, cz)

    tris = []
    for i in range(seg):
        j = (i + 1) % seg
        lo_i, lo_j, hi_i, hi_j = pt(ring[i], -hh), pt(ring[j], -hh), \
            pt(ring_t[i], hh), pt(ring_t[j], hh)
        tris.append((lo_i, lo_j, hi_j))
        tris.append((lo_i, hi_j, hi_i))
        tris.append((lo_i, bot_c, lo_j))
        tris.append((hi_i, hi_j, top_c))
    return tris


def _normal(a, b, c):
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    ln = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
    return (nx / ln, ny / ln, nz / ln)


def write_stl(path, tris):
    with open(path, "wb") as f:
        f.write(b"Q100 quadruped model".ljust(80, b"\0"))
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            n = _normal(a, b, c)
            for p in (n, a, b, c):
                f.write(struct.pack("<3f", *p))
            f.write(struct.pack("<H", 0))  # 标准 STL 属性位（2 字节，必须写）
    print(f"  {os.path.basename(path):<14} {len(tris):>5} tris  "
          f"{os.path.getsize(path) / 1024:.1f} KB")


# ---------------------------------------------------------------- 实机几何

THIGH, CALF, FOOT_R = 0.210, 0.200, 0.022

tris = {}

# 躯干：主舱体 + 顶盖 + 前后 25° 斜坡脸 + 底部电池包
tris["body.stl"] = (
    box_tris(0, 0, 0, 0.420, 0.180, 0.140)
    + box_tris(0, 0, 0.065, 0.380, 0.160, 0.030)
    + box_tris(0.212, 0, 0.005, 0.014, 0.176, 0.120, ry=math.radians(-25))
    + box_tris(-0.212, 0, 0.005, 0.014, 0.176, 0.120, ry=math.radians(25))
    + box_tris(0, 0, -0.085, 0.240, 0.140, 0.025)
)

# 头部：前箱体 + 前脸面板 + 双目镜头 + 顶部传感脊
tris["head.stl"] = (
    box_tris(0.045, 0, 0, 0.090, 0.130, 0.100)
    + box_tris(0.095, 0, -0.005, 0.008, 0.125, 0.070)
    + cylinder_tris(0.099, -0.033, 0.012, 0.013, 0.010, axis="x", seg=20)
    + cylinder_tris(0.099, 0.033, 0.012, 0.013, 0.010, axis="x", seg=20)
    + box_tris(0.030, 0, 0.058, 0.060, 0.080, 0.020)
)

# 大腿：主梁 + 髋电机鼓 + 膝电机鼓（y 向对称，左右腿通用）
tris["thigh.stl"] = (
    box_tris(0, 0, -THIGH / 2, 0.055, 0.045, THIGH)
    + cylinder_tris(0, 0, -0.012, 0.035, 0.075, axis="y", seg=28)
    + cylinder_tris(0, 0, -THIGH, 0.030, 0.060, axis="y", seg=28)
)

# 小腿：细梁 + 膝鼓 + 橡胶足端
tris["calf.stl"] = (
    box_tris(0, 0, -(CALF - FOOT_R) / 2, 0.035, 0.032, CALF - FOOT_R + 0.02)
    + cylinder_tris(0, 0, 0, 0.028, 0.050, axis="y", seg=24)
    + cylinder_tris(0, 0, -(CALF - FOOT_R), FOOT_R, 0.042, axis="y", seg=24)
)

# RPLIDAR S2（Φ68 × 59.5 mm）：主体 + 顶部扫描窗 + 尾部线缆仓
tris["lidar.stl"] = (
    cylinder_tris(0, 0, 0, 0.034, 0.0595, seg=40)
    + cylinder_tris(0, 0, 0.0298, 0.030, 0.0012, seg=40)
    + box_tris(-0.038, 0, -0.004, 0.016, 0.024, 0.018)
)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "meshes")
    os.makedirs(out, exist_ok=True)
    print(f"生成 Q100 网格 -> {os.path.abspath(out)}")
    for name, t in tris.items():
        write_stl(os.path.join(out, name), t)


if __name__ == "__main__":
    main()
