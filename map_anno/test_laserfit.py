#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线验证「激光 vs 地图」的对齐打分：用地图造一帧假扫描，看能不能把位姿找回来。

不需要车。用法: python test_laserfit.py [图名]
"""
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import serve as S        # noqa: E402
import run_task1 as R    # noqa: E402
import export_csv        # noqa: E402


def fake_scan(ent, x, y, yaw, rays=360, rmax=6.0, step=0.01, noise=0.02):
    w, h, res, ox, oy = ent["w"], ent["h"], ent["res"], ent["origin"][0], ent["origin"][1]
    data = ent["data"]
    pts = []
    for k in range(rays):
        a = yaw + 2 * math.pi * k / rays
        dx, dy = math.cos(a), math.sin(a)
        r = 0.20
        hit = None
        while r < rmax:
            qx, qy = x + dx * r, y + dy * r
            c = int(round((qx - ox) / res))
            rw = int(round(h - (qy - oy) / res))
            if not (0 <= c < w and 0 <= rw < h):
                break
            v = data[rw * w + c]
            if v == 0 or v == 205:      # 障碍 / 未知 = 有回波
                hit = [qx, qy]
                break
            r += step
        if hit:
            if noise:
                hit = [hit[0] + random.uniform(-noise, noise), hit[1] + random.uniform(-noise, noise)]
            pts.append(hit)
    return pts


def move_pts(pts, bx, by, dx, dy, dyaw):
    """模拟「按偏了的位姿画扫描」：绕机器人原点刚性变换 dx/dy/dyaw。"""
    c, s = math.cos(dyaw), math.sin(dyaw)
    out = []
    for px, py in pts:
        rx, ry = px - bx, py - by
        out.append([bx + dx + c * rx - s * ry, by + dy + s * rx + c * ry])
    return out


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "test_map_run"
    ent = S.load_map(name, fresh=True)
    rows = export_csv.rows_of(S.load_anno(name)["waypoints"])

    for idx in (4, 12, 20):
        x, y, qz, qw = rows[idx]
        yaw = 2 * math.atan2(qz, qw)
        pts = fake_scan(ent, x, y, yaw)
        st = R._scan_stats(ent, pts, (x, y, yaw))
        print("点 %2d (%.2f, %.2f, %.1f°)  假扫描 %d 点  真实位姿打分: 中位 %.3f m"
              % (idx + 1, x, y, math.degrees(yaw), len(pts), st["med"]))

        err = (0.30, -0.20, math.radians(4))
        pts_wrong = move_pts(pts, x, y, err[0], err[1], err[2])
        px, py, pyaw = x + err[0], y + err[1], yaw + err[2]
        st_bad = R._scan_stats(ent, pts_wrong, (x, y, yaw))
        st_at_wrong = R._scan_stats(ent, pts_wrong, (px, py, pyaw))
        dx, dy, dyaw, st3 = R.best_fit(ent, pts_wrong, (px, py, pyaw))
        ex, ey, eyaw = dx + err[0], dy + err[1], math.degrees(dyaw + err[2])
        print("        故意偏 (0.30, -0.20, +4°)：在真实位姿打分 %.3f m，在偏的位姿打分 %.3f m"
              % (st_bad["med"], st_at_wrong["med"]))
        print("        搜索回来修正 (%+.2f, %+.2f, %+.1f°) → 残差 (%+.2f, %+.2f, %+.1f°)，修完中位 %.3f m"
              % (dx, dy, math.degrees(dyaw), ex, ey, eyaw, st3["med"]))
        ok = abs(ex) < 0.06 and abs(ey) < 0.06 and abs(eyaw) < 2.0
        print("        %s" % ("找回 ✔" if ok else "!! 没找回"))
    print("\n说明：残差是「真实位姿 - (提示位姿 + 修正)」，越接近 0 越好。")


if __name__ == "__main__":
    main()
