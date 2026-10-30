#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线验证「全图重定位」（scan_match.global_match）：用地图造一帧假扫描，
看能不能在**不知道起点**的情况下把位姿找回来。不需要车、不需要 ROS。

用法:
    python test_globalreloc.py            # 默认用 test_map + out/test_map_run_smooth.csv
    python test_globalreloc.py --noise 0.03 --rays 120
"""
import argparse
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scan_match as SM  # noqa: E402

MAPS = os.path.join(HERE, "maps")
OUT = os.path.join(HERE, "out")


def fake_scan(m, x, y, yaw, rays=180, rmax=6.0, step=0.02, noise=0.02):
    """在地图里从 (x,y,yaw) 射线投射，返回 base 系下的点（和真雷达一样带 7cm 前移）。"""
    w, h, res, data = m.w, m.h, m.res, m.data
    ox, oy = m.origin
    pts = []
    for k in range(rays):
        a = -math.pi + 2 * math.pi * k / rays          # 雷达 -180..180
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
            if v == 0 or v == 205:                      # 障碍 / 未知 = 有回波
                hit = (qx, qy)
                break
            r += step
        if hit is None:
            continue
        if noise:
            hit = (hit[0] + random.uniform(-noise, noise),
                   hit[1] + random.uniform(-noise, noise))
        # 世界系命中点 → base 系（和 map_localizer 送进匹配器的点一致）
        c, s = math.cos(yaw), math.sin(yaw)
        rx, ry = hit[0] - x, hit[1] - y
        pts.append((c * rx + s * ry, -s * rx + c * ry))
    return pts


def load_route(n=6):
    p = os.path.join(OUT, "test_map_run_smooth.csv")
    if not os.path.isfile(p):
        return []
    rows = []
    with open(p, "r", encoding="utf-8") as fh:
        for line in fh:
            v = line.strip().split(",")
            if len(v) >= 4:
                rows.append(tuple(float(t) for t in v[:4]))
    if not rows:
        return []
    idx = [int(i * (len(rows) - 1) / (n - 1)) for i in range(n)]
    return [(i, rows[i][0], rows[i][1], 2 * math.atan2(rows[i][2], rows[i][3])) for i in idx]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="test_map")
    ap.add_argument("--noise", type=float, default=0.02)
    ap.add_argument("--rays", type=int, default=180)
    ap.add_argument("--step", type=float, default=0.20, help="粗搜网格 m")
    ap.add_argument("--yaw", type=float, default=15.0, help="粗搜朝向步长 度")
    ap.add_argument("--top", type=int, default=6)
    ap.add_argument("--seed", type=int, default=None,
                    help="随机种子（复现某次噪声；默认随机）")
    args = ap.parse_args()
    if args.seed is not None:
        random.seed(args.seed)

    t0 = time.time()
    m = SM.Matcher(os.path.join(MAPS, args.map + ".pgm"),
                   os.path.join(MAPS, args.map + ".yaml"))
    print("地图 %s  %dx%d  res=%.2f  自由格候选(0.25m)=%d  距离场 %.2f s"
          % (args.map, m.w, m.h, m.res, len(m.free_cells(args.step)), time.time() - t0))

    poses = load_route()
    if not poses:
        poses = [(0, -6.98, 4.85, math.radians(-35.1))]
    ok = 0
    unsafe = 0
    for idx, x, y, yaw in poses:
        pts = fake_scan(m, x, y, yaw, rays=args.rays, noise=args.noise)
        if len(pts) < 40:
            print("点 %3d: 假扫描只有 %d 点，跳过" % (idx, len(pts)))
            continue
        t1 = time.time()
        res = m.global_match(pts, yaw_step=math.radians(args.yaw),
                            step_m=args.step, top=args.top)
        dt = time.time() - t1
        if not res:
            print("点 %3d: 没有候选" % idx)
            continue
        bx, by, bw, bsc, bgd = res[0]
        ex, ey = bx - x, by - y
        eyaw = math.degrees(SM.wrap(bw - yaw))
        err = math.hypot(ex, ey)
        second = res[1][3] if len(res) > 1 else 9.9
        tsc, tgd = m.score(pts, x, y, yaw)
        good = err < 0.15 and abs(eyaw) < 6.0
        # 和 map_localizer 用同一个策略函数（cold 路径）
        cand, pick = SM.pick_reloc_candidate(res, None, 0.12, 1.2, 0.7)
        if cand is None and pick == "ambiguous":
            ranked = sorted((m.score(pts, c[0], c[1], c[2], keep=1.0)[0], c)
                            for c in res[:4])
            if ranked[0][0] <= 0.12 and ranked[0][0] < 0.7 * ranked[1][0]:
                cand = ranked[0][1]
                pick = "cold-all"
        if cand is not None:
            bx, by, bw, bsc, bgd = cand
            err = math.hypot(bx - x, by - y)
            eyaw = math.degrees(SM.wrap(bw - yaw))
            good = err < 0.15 and abs(eyaw) < 6.0
        if cand is not None and good:
            verdict = "✔ 采用且正确"
            ok += 1
        elif cand is None:
            verdict = "○ 拒绝（%s，安全）" % pick
        else:
            verdict = "!! 采用但偏了"
            unsafe += 1
        # ---- 热启动策略：车已经有个（可能错的）位姿时，不许跳远 ----
        for label, old in (("热·真值", (x, y, yaw)),
                           ("热·对侧 2m", (x + 2.0 * math.cos(yaw + math.pi / 2),
                                          y + 2.0 * math.sin(yaw + math.pi / 2),
                                          SM.wrap(yaw + math.pi)))):
            c2, p2 = SM.pick_reloc_candidate(res, old, 0.12, 1.2, 0.7)
            if c2 is not None:
                jump = math.hypot(c2[0] - old[0], c2[1] - old[1])
                assert jump <= 1.2001, "热启动跳了 %.2f m（%s）" % (jump, label)
        print("点 %3d 真值(%.2f,%.2f,%.0f°) → 最佳(%.2f,%.2f,%.0f°) 误差 %.2fm/%+.1f°"
              "  score=%.3f good=%.0f%%  次优=%.3f  真值处=%.3f  %.1fs  %s"
              % (idx, x, y, math.degrees(yaw), bx, by, math.degrees(bw),
                 err, eyaw, bsc, bgd * 100, second, tsc, dt, verdict))
    print("\n正确采用 %d/%d，跳错 %d 次" % (ok, len(poses), unsafe))
    return 0 if unsafe == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
