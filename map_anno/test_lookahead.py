# -*- coding: utf-8 -*-
"""扫一遍前视距离，看哪个横向误差最小（只跑几何仿真）"""
import math
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pursuit_geom as PF
import export_csv
import serve as S


def sim(pts, total, look, vcruise=0.20, vmax=0.40, dt=0.05):
    x, y = pts[0]
    yaw = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
    worst, at = 0.0, None
    s_prev = 0.0
    seg_hint = 0
    t = 0.0
    while t < 600:
        s, seg, off = PF.project(pts, x, y, max(0, seg_hint - 1))
        seg_hint = seg
        if off > worst:
            worst, at = off, (round(x, 2), round(y, 2), round(s, 2))
        if total - s < 0.12:
            break
        tx, ty = PF.point_at(pts, min(s + look, total))
        dx, dy = tx - x, ty - y
        Ld = math.hypot(dx, dy) or 1e-6
        alpha = PF.wrap(math.atan2(dy, dx) - yaw)
        v, w = PF.command(alpha, Ld, vcruise, vmax)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = PF.wrap(yaw + w * dt)
        t += dt
    return worst, at, math.hypot(x - pts[-1][0], y - pts[-1][1]), t


rows = export_csv.rows_of(S.load_anno("test_map_run")["waypoints"])
pts = [(r[0], r[1]) for r in rows]
total = PF.route_len(pts)
for look in (0.20, 0.25, 0.30, 0.35, 0.40, 0.50):
    worst, at, enderr, t = sim(pts, total, look)
    print("前视 %.2f m → 最大横向偏差 %.3f m 终点误差 %.2f m  用时 %.0f s  (%s)"
          % (look, worst, enderr, t, at))
