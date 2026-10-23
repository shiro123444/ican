#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
fix_map_baffle.py —— 把左上角那条"半观测"点链（挡板）补成一条实心薄墙

背景：
  test_map.pgm 里 x=-7.4..-7.0 m / y=4.33..4.58 m 附近有一串灰色点（205=未知），
  那是雷达对左上那块挡板只打到一两下的结果。trinary 渲染成"未知"，
  而 nav_Smac.yaml 里 track_unknown_space: true（未知=致命代价），
  所以这串点现在是"一堵漏风的墙"，规划器可能从缝里钻。本脚本把它补实。

做法（只动这一小块，别处不碰）：
  1) 找出该区域里"孤立半观测格"（值是 205，且 5x5 窗口内自由格 >= 10，
     且离最近的障碍格 >= 3 px / 0.15 m，即不是贴墙的毛边）；
  2) 按列排序，用 Bresenham 把相邻点连起来，全部写成 0（占用）；
  3) 原文件备份成 *.bak_before_baffle_fix，然后原地覆盖。

用法（车端）：
    python3 fix_map_baffle.py                          # 默认改 src/racecar/map/test_map.pgm
    python3 fix_map_baffle.py -f /path/to/test_map.pgm
    python3 fix_map_baffle.py --dry-run                # 只看会改哪些格，不写文件

注意：
  * 重新执行 save.sh / 网页「保存地图」会把这张图覆盖掉，补丁随之丢失，
    重新存图后再跑一遍本脚本即可。
  * 改完要重启 nav（nav.sh / nav_one.sh）才会加载新地图。
"""

import argparse
import os
import shutil
import sys

import numpy as np

RES = 0.05          # m/px，取自 test_map.yaml
ORIGIN = (-9.03, -7.22)
# 挡板点链所在范围（单位：米）——换场地时改这里
BOX_M = (-7.6, -6.6, 4.1, 4.9)   # x_min, x_max, y_min, y_max


def load_pgm(path):
    with open(path, "rb") as fh:
        data = fh.read()
    # P5\n<w> <h>\n<max>\n
    parts = []
    idx = 0
    while len(parts) < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b"#":
            while data[idx:idx + 1] != b"\n":
                idx += 1
            continue
        start = idx
        while not data[idx:idx + 1].isspace():
            idx += 1
        parts.append(data[start:idx])
    magic, w, h, maxv = parts[0], int(parts[1]), int(parts[2]), int(parts[3])
    idx += 1
    body = np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape(h, w)
    return magic, maxv, body, data[:idx]


def integral(M):
    p = np.zeros((M.shape[0] + 1, M.shape[1] + 1), np.int64)
    p[1:, 1:] = M.cumsum(0).cumsum(1)
    return p


def win(p, h, w, k):
    y0 = np.clip(np.arange(h) - k, 0, h); y1 = np.clip(np.arange(h) + k + 1, 0, h)
    x0 = np.clip(np.arange(w) - k, 0, w); x1 = np.clip(np.arange(w) + k + 1, 0, w)
    return p[y1][:, x1] - p[y0][:, x1] - p[y1][:, x0] + p[y0][:, x0]


def bres(x0, y0, x1, y1):
    out = []
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
    err = dx - dy
    while True:
        out.append((x0, y0))
        if x0 == x1 and y0 == y1:
            return out
        e2 = 2 * err
        if e2 > -dy:
            err -= dy; x0 += sx
        if e2 < dx:
            err += dx; y0 += sy


def main():
    ap = argparse.ArgumentParser(description="把左上挡板的半观测点链补成实心墙")
    ap.add_argument("-f", "--file", default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "src", "racecar", "map", "test_map.pgm"))
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    if not os.path.isfile(args.file):
        print("找不到地图文件: %s" % args.file)
        return 1

    magic, maxv, a, header = load_pgm(args.file)
    h, w = a.shape
    print("地图 %s: %dx%d px, 0.05 m/px" % (args.file, w, h))

    free = (a == 254).astype(np.int32)
    occ = (a == 0).astype(np.int32)
    p = integral(free)
    f5 = win(p, h, w, 2)
    occ3 = win(integral(occ), h, w, 3)
    weak = (a == 205)
    chain = weak & (f5 >= 10) & (occ3 == 0)

    x0m, x1m, y0m, y1m = BOX_M
    c0 = int((x0m - ORIGIN[0]) / RES); c1 = int((x1m - ORIGIN[0]) / RES)
    r0 = int(h - (y1m - ORIGIN[1]) / RES); r1 = int(h - (y0m - ORIGIN[1]) / RES)
    sel = np.zeros_like(chain)
    sel[max(0, r0):min(h, r1), max(0, c0):min(w, c1)] = True
    tgt = chain & sel

    ys, xs = np.where(tgt)
    pts = sorted(zip(xs.tolist(), ys.tolist()))
    if len(pts) < 2:
        print("该区域内没找到半观测点链（len=%d），不动。" % len(pts))
        return 1
    print("找到 %d 个半观测格: x %.2f..%.2f m, y %.2f..%.2f m" % (
        len(pts), ORIGIN[0] + pts[0][0] * RES, ORIGIN[0] + pts[-1][0] * RES,
        ORIGIN[1] + (h - 1 - max(p[1] for p in pts)) * RES,
        ORIGIN[1] + (h - 1 - min(p[1] for p in pts)) * RES))

    line = set()
    for pa, pb in zip(pts, pts[1:]):
        line.update(bres(pa[0], pa[1], pb[0], pb[1]))
    print("连线后共 %d 格要写成障碍(0)" % len(line))

    if args.dry_run:
        for (x, y) in sorted(line):
            print("  px(%3d,%3d) -> (%.2f, %.2f) m" % (x, y, ORIGIN[0] + x * RES, ORIGIN[1] + (h - 1 - y) * RES))
        return 0

    out = a.copy()
    for (x, y) in line:
        out[y, x] = 0
    bak = args.file + ".bak_before_baffle_fix"
    if not os.path.exists(bak):
        shutil.copy2(args.file, bak)
        print("已备份原图 -> %s" % bak)
    else:
        print("备份已存在，保留: %s" % bak)

    with open(args.file, "wb") as fh:
        fh.write(header)
        fh.write(out.astype(np.uint8).tobytes())
    print("已写入 %s（改完记得重启 nav 才会加载）" % args.file)
    return 0


if __name__ == "__main__":
    sys.exit(main())
