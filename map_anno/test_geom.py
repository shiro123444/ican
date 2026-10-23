#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pursuit_geom 的回归测试（纯 PC，不用车）。

锁住 2026-10-23 修的两个坑：
  1. project() 的 s 必须是**绝对里程**（换段后不能掉回 0）
  2. project() 不许跨段乱跳（这条路线 wp3→4 和 wp20→21 只差 2 cm）

用法: python test_geom.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pursuit_geom as PF  # noqa: E402

CSV = os.path.join(HERE, "out", "test_map_run_waypoints.csv")

FAILS = []


def check(name, cond, detail=""):
    print(("  ✔ " if cond else "  ✘ ") + name + (("  " + detail) if detail else ""))
    if not cond:
        FAILS.append(name)


def main():
    pts = PF.load_route(CSV)
    total = PF.route_len(pts)
    check("航点表能读出来", len(pts) == 27, "n=%d" % len(pts))
    check("总长 32.5 m", 32.0 < total < 33.0, "%.2f" % total)

    # ---------------------------------------------------------- project: 绝对里程
    print("\nproject(): 每一段上的点，s 要等于「前面所有段 + 段内偏移」")
    prefix = [0.0]
    for i in range(len(pts) - 1):
        prefix.append(prefix[-1] + math.hypot(pts[i + 1][0] - pts[i][0],
                                              pts[i + 1][1] - pts[i][1]))
    worst = 0.0
    worst_at = None
    for i in range(len(pts) - 1):
        L = prefix[i + 1] - prefix[i]
        for f in (0.1, 0.5, 0.9):
            x = pts[i][0] + (pts[i + 1][0] - pts[i][0]) * f
            y = pts[i][1] + (pts[i + 1][1] - pts[i][1]) * f
            s, seg, off = PF.project(pts, x, y, seg_from=i)
            want = prefix[i] + L * f
            e = abs(s - want)
            if e > worst:
                worst, worst_at = e, (i, f, round(s, 3), round(want, 3))
    check("段内点的 s = 绝对里程", worst < 0.01, "最大误差 %.3f m %s" % (worst, worst_at))

    # ---------------------------------------------------------- project: 不跳段
    print("\nproject(): 全段搜索会跳段的地方（wp3→4 与 wp20→21 只差 2 cm）")
    # wp4 拐角前 0.15 m 的点，从段 3 起搜，只能停在段 3/4
    a, b = pts[4], pts[5]
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
    p = (a[0] - ux * 0.15, a[1] - uy * 0.15)
    s, seg, off = PF.project(pts, p[0], p[1], seg_from=3)
    check("拐角前不远跳段", seg in (3, 4), "seg=%d s=%.2f" % (seg, s))
    check("s 仍在 5~6 m 附近", 4.5 < s < 6.0, "s=%.2f" % s)

    # ---------------------------------------------------------- project: 单调
    print("\nproject(): 沿路线走一圈，seg 不回退、s 不倒退")
    bad = None
    seg_hint = 0
    prev_s = -1.0
    for i in range(len(pts) - 1):
        for k in range(1, 10):
            f = k / 10.0
            x = pts[i][0] + (pts[i + 1][0] - pts[i][0]) * f
            y = pts[i][1] + (pts[i + 1][1] - pts[i][1]) * f
            s, seg, off = PF.project(pts, x, y, seg_from=seg_hint)
            if seg < seg_hint or s < prev_s - 0.02:
                bad = (i, round(f, 1), seg, seg_hint, round(s, 2), round(prev_s, 2))
                break
            seg_hint, prev_s = seg, s
        if bad:
            break
    check("全程单调", bad is None, str(bad) if bad else "")

    # ---------------------------------------------------------- follow_step
    print("\nfollow_step(): 输出范围")
    x, y = pts[0]
    yaw = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
    r = PF.follow_step(pts, total, x, y, yaw, 0, look=0.5, vcruise=0.15,
                       vmax=0.40, vmin=0.10, kappa_max=2.86, wmax=0.77)
    check("起点不判完成", not r["done"])
    check("起点直行几乎不转", abs(r["w"]) < 0.05, "w=%+.3f" % r["w"])
    check("速度在 [vmin, vmax]", 0.10 <= r["v"] <= 0.40, "v=%.2f" % r["v"])

    # 航向差 90°：曲率必须被夹住，w 不能超过 wmax
    r2 = PF.follow_step(pts, total, x, y, yaw + math.pi / 2, 0, look=0.5,
                        vcruise=0.15, vmax=0.40, vmin=0.10, kappa_max=2.86, wmax=0.77)
    check("曲率被夹到上限", abs(r2["kappa"]) <= 2.86 + 1e-9, "kappa=%+.2f" % r2["kappa"])
    check("舵量不超满舵", abs(r2["w"]) <= 0.77 + 1e-9, "w=%+.2f" % r2["w"])
    check("大航向差会减速", r2["v"] <= 0.12, "v=%.2f" % r2["v"])

    # 终点
    xe, ye = pts[-1]
    r3 = PF.follow_step(pts, total, xe, ye, 0.0, len(pts) - 2,
                        look=0.5, vcruise=0.15, vmax=0.40, vmin=0.10,
                        kappa_max=2.86, wmax=0.77, goal_tol=0.15)
    check("最后一点判完成", r3["done"], "s=%.2f/%.2f" % (r3["s"], total))

    print("")
    if FAILS:
        print("✘ 失败 %d 项：%s" % (len(FAILS), "，".join(FAILS)))
        return 1
    print("✔ 全部通过（%d 项）" % 13)
    return 0


if __name__ == "__main__":
    sys.exit(main())
