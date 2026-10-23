#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线验证 scan_match：用地图造扫描，看能不能从「偏了的先验」追回到真实位姿。

不需要车。用法: python test_scanmatch.py [图名]
"""
import math
import random
import sys
import time
import os

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scan_match as SM      # noqa: E402
import serve as S            # noqa: E402
import export_csv            # noqa: E402


def fake_scan(ent, x, y, yaw, rays=300, rmax=6.0, step=0.02, noise=0.02):
    """在真实位姿上打一圈射线，得到 base 系下的点。"""
    w, h, res, ox, oy = ent["w"], ent["h"], ent["res"], ent["origin"][0], ent["origin"][1]
    data = ent["data"]
    pts = []
    for k in range(rays):
        a_rel = 2 * math.pi * k / rays          # 机器人坐标系下的射线角
        a_w = yaw + a_rel                       # 世界坐标系下的方向
        dx, dy = math.cos(a_w), math.sin(a_w)
        r = 0.2
        while r < rmax:
            qx, qy = x + dx * r, y + dy * r
            c = int((qx - ox) / res + 0.5)
            rw = int(h - (qy - oy) / res + 0.5)
            if not (0 <= c < w and 0 <= rw < h):
                break
            v = data[rw * w + c]
            if v == 0 or v == 205:
                pts.append([r * math.cos(a_rel) + random.uniform(-noise, noise),
                            r * math.sin(a_rel) + random.uniform(-noise, noise)])
                break
            r += step
    return pts


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "test_map_run"
    ent = S.load_map(name, fresh=True)
    rows = export_csv.rows_of(S.load_anno(name)["waypoints"])

    t0 = time.time()
    m = SM.Matcher(os.path.join(HERE, "maps", name + ".pgm"),
                   os.path.join(HERE, "maps", name + ".yaml"))
    print("建表面距离场: %.2f s" % (time.time() - t0))

    worst = 0.0
    for idx in (2, 8, 14, 20):
        x, y, qz, qw = rows[idx]
        yaw = 2 * math.atan2(qz, qw)
        pts = fake_scan(ent, x, y, yaw)
        base = SM.thin(pts, 110)

        # 先验故意偏 6cm / 3°
        px, py, pyaw = x + 0.06, y - 0.04, yaw + math.radians(3)
        t1 = time.time()
        rx, ry, ryaw, sc, gd = m.match(base, (px, py, pyaw))
        dt = time.time() - t1
        err = math.hypot(rx - x, ry - y)
        eyaw = abs(math.degrees(ryaw - yaw))
        worst = max(worst, err)
        print("点%2d 先验偏 6cm/3° → 追回误差 %.3f m / %.2f°  打分 %.3f  贴合率 %.0f%%  用时 %.2f s"
              % (idx + 1, err, eyaw, sc, gd * 100, dt))

    print("\n最大位置误差 %.3f m  →  %s" % (worst, "够用 ✔" if worst < 0.06 else "偏大 ✘"))


if __name__ == "__main__":
    main()
