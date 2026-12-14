#!/usr/bin/env python3
"""Q100 预览渲染器：直接解析 STL + 按站立姿态装配，输出四视图 PNG。

不依赖 URDF/GPU，纯 matplotlib 软渲染，用于快速目检模型。

用法: python3 render_preview.py [输出PNG]
默认输出到工作区根目录 q100_preview.png
"""
import math
import os
import struct
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MESH = os.path.join(PKG, "meshes")

THIGH, CALF = 0.210, 0.200
STAND_THIGH, STAND_CALF = 0.80, -1.60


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


def roty(pts, ang):
    c, s = math.cos(ang), math.sin(ang)
    r = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return pts @ r.T


def place(mesh, xyz, ang_y=0.0):
    return roty(mesh, ang_y) + np.asarray(xyz)


def assemble():
    """按站立姿态装配整机（与 URDF 一致）。"""
    parts = []  # (tris, 颜色)
    dark, blk, org = (0.25, 0.26, 0.28), (0.12, 0.12, 0.13), (0.92, 0.45, 0.12)

    parts.append((read_stl("body.stl"), (0, 0, 0), 0.0, dark))
    parts.append((read_stl("head.stl"), (0.23, 0, 0), 0.0, dark))
    parts.append((read_stl("lidar.stl"), (-0.06, 0, 0.115), 0.0, org))

    thigh_m, calf_m = read_stl("thigh.stl"), read_stl("calf.stl")
    for xs in (1, -1):
        for ry in (1, -1):
            hip = (xs * 0.190, ry * 0.125, 0.0)
            parts.append((thigh_m, hip, STAND_THIGH, blk))
            knee_off = roty(np.array([[0, 0, -THIGH]]), STAND_THIGH)[0]
            knee = (hip[0] + knee_off[0], hip[1], hip[2] + knee_off[2])
            parts.append((calf_m, tuple(knee), STAND_THIGH + STAND_CALF, blk))
    return parts


def render(ax, parts):
    light = np.array([0.45, -0.5, 0.75])
    light /= np.linalg.norm(light)
    for mesh, xyz, ang, color in parts:
        tris = place(mesh, xyz, ang)
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        ln = np.linalg.norm(n, axis=1, keepdims=True)
        n = n / np.where(ln == 0, 1, ln)
        shade = 0.35 + 0.65 * np.clip(n @ light, 0, 1)
        cols = np.clip(np.array(color)[None, :] * shade[:, None], 0, 1)
        pc = Poly3DCollection(tris, facecolors=cols, edgecolors="none")
        ax.add_collection3d(pc)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(PKG), "..", "q100_preview.png")
    parts = assemble()

    all_pts = np.vstack([place(m, xyz, ang).reshape(-1, 3)
                         for m, xyz, ang, _ in parts])
    c = (all_pts.min(0) + all_pts.max(0)) / 2
    r = (all_pts.max(0) - all_pts.min(0)).max() / 2 * 1.25

    views = [("等轴测", 22, -55), ("正前", 0, 0), ("左侧", 0, 90), ("俯视", 89, -90)]
    fig = plt.figure(figsize=(14, 12), facecolor="white")
    fig.suptitle("Q100 四足机器狗 · 站立姿态 · 四视图预览", fontsize=17,
                 fontfamily=["Noto Sans CJK SC", "AR PL UMing CN", "AR PL UKai CN"])
    for i, (title, elev, azim) in enumerate(views, 1):
        ax = fig.add_subplot(2, 2, i, projection="3d")
        render(ax, parts)
        ax.set_xlim(c[0] - r, c[0] + r)
        ax.set_ylim(c[1] - r, c[1] + r)
        ax.set_zlim(c[2] - r, c[2] + r)
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(title, fontfamily=["Noto Sans CJK SC", "AR PL UMing CN", "AR PL UKai CN"], fontsize=13)
        ax.set_axis_off()
        ax.set_box_aspect((1, 1, 1))
    plt.tight_layout()
    plt.savefig(out, dpi=110, facecolor="white")
    print(f"预览图 -> {os.path.abspath(out)}")


if __name__ == "__main__":
    main()
