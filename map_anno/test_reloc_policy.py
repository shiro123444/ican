#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线测「采用哪个位姿」的策略（scan_match.pick_reloc_candidate）。

这块策略是 2026-10-29/30 连着出问题的地方，单独锁住：
  * 冷启动：只有一个明显更好的才采用；两个一样好（对称房间另一头）就拒绝
  * 热启动：已经有位姿时**绝不大跳**（哪怕另一个候选分数一样好），
    只在 1.2 m 内细化；附近没有合格候选就拒绝
不需要车、不需要 ROS，直接跑：
    python test_reloc_policy.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scan_match as SM  # noqa: E402


def cand(x, y, yaw_deg, score, good=0.8):
    return (x, y, math.radians(yaw_deg), score, good)


def check(name, res, old, expect, why_expect=None):
    got, why = SM.pick_reloc_candidate(res, old)
    ok = (got is None and expect is None) or (
        got is not None and expect is not None and got == expect)
    line = "%-34s -> %-9s %s" % (
        name, why, "✔" if ok else "✘")
    print(line)
    if not ok:
        raise AssertionError("%s: 期望 %s，实际 %s (%s)"
                             % (name, expect, got, why))
    if why_expect and why != why_expect:
        raise AssertionError("%s: 期望原因 %s，实际 %s" % (name, why_expect, why))


def main():
    # ---------- 冷启动 ----------
    clear = [cand(1.0, 2.0, 30, 0.03), cand(4.0, 2.0, 30, 0.09)]
    check("冷启动·明显更好", clear, None, clear[0], "cold")

    mirror = [cand(1.0, 2.0, 30, 0.045), cand(1.0, 0.2, -150, 0.050)]
    check("冷启动·对称歧义(1.8m外)", mirror, None, None, "ambiguous")

    near = [cand(1.00, 2.00, 30, 0.045), cand(1.10, 2.05, 31, 0.049)]
    check("冷启动·前两名同地", near, None, near[0], "cold")

    check("冷启动·分数太差", [cand(1, 2, 30, 0.30)], None, None, "bad")

    check("冷启动·没有候选", [], None, None, "empty")

    # ---------- 热启动 ----------
    old = (1.0, 2.0, math.radians(30))

    # 车没动，附近有更好的解：允许（细化）
    refine = [cand(1.12, 2.03, 31, 0.03), cand(3.0, 2.0, 30, 0.031)]
    check("热启动·附近细化", refine, old, refine[0], "warm")

    # 对称房间另一头（1.7 m 外）分数一样好：绝不跳
    flip = [cand(1.0, 0.3, -150, 0.040), cand(3.3, 2.0, 30, 0.045)]
    check("热启动·另一头(1.7m)", flip, old, None, "far")

    # 附近有候选但也偏一点（0.9 m）：允许（还在 1.2 m 内）
    drift = [cand(1.85, 2.1, 35, 0.05)]
    check("热启动·0.9m 内允许", drift, old, drift[0], "warm")

    # 附近最好的也太差（score 0.2 > 0.12）：拒绝
    bad_near = [cand(1.3, 2.1, 32, 0.20)]
    check("热启动·附近候选太差", bad_near, old, None, "far")

    # 朝向差太多（90°）：即使位置近也不跳
    wrong_yaw = [cand(1.2, 2.1, 120, 0.03)]
    check("热启动·朝向差 90°", wrong_yaw, old, None, "far")

    print("\n全部策略用例通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
