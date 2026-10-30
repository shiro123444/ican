#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""motion_math 单元测试（PC 上跑，不需要 ROS）。"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "car"))

import motion_math as MM  # noqa: E402


def ok(cond, msg):
    if not cond:
        raise AssertionError(msg)


def _scan(ranges, angle_min=-math.pi, angle_inc=None, rmin=0.05, rmax=12.0):
    n = len(ranges)
    inc = angle_inc if angle_inc is not None else (2.0 * math.pi / n)
    return {"ranges": ranges, "angle_min": angle_min,
            "angle_increment": inc, "range_min": rmin, "range_max": rmax}


def test_clamp():
    ok(MM.clamp_lin_ang(2000, 200) == (1680.0, 126.0), "上限")
    ok(MM.clamp_lin_ang(1000, 0) == (1330.0, 54.0), "下限")
    ok(MM.clamp_lin_ang(float("nan"), "x") == (1500.0, 90.0), "非法值")
    ok(MM.clamp_command(1500, 90, 3.0, 80.0, 100.0) == (1500.0, 93.0), "trim")
    ok(MM.clamp_command(1500, 90, 30.0, 80.0, 100.0) == (1500.0, 100.0), "上限夹紧")


def test_angles_and_wrap():
    angs = MM.scan_angles(4, math.pi / 2.0, -math.pi)
    ok(angs[0] == -180.0 or abs(angs[0] + 180.0) < 1e-9, "0")
    ok(abs(angs[1] + 90.0) < 1e-9, "1")
    ok(abs(angs[2]) < 1e-9, "2")
    ok(abs(angs[3] - 90.0) < 1e-9, "3")
    ok(abs(MM.wrap180(190.0) + 170.0) < 1e-9, "wrap")


def test_sector_and_blocked():
    # 360 个点，正前方（索引 180 附近）放一个 0.6m 的障碍
    ranges = [5.0] * 360
    for i in list(range(176, 185)):
        ranges[i] = 0.6
    scan = _scan(ranges)
    cnt, near = MM.sector_net(scan, 0.0, 35.0, 0.8)
    ok(cnt >= 2, "前方应有点数：%s" % cnt)
    ok(near is not None and abs(near - 0.6) < 1e-6, "最近距离：%s" % near)
    blk = MM.blocked_reason(scan, True, guard_angle=35.0, guard_dist=0.8,
                            hard_dist=0.4, min_points=2)
    ok(blk is not None and blk["dir"] == "前", "应拦下前进")
    ok(MM.blocked_reason(scan, False, guard_angle=35.0, guard_dist=0.8,
                         hard_dist=0.4, min_points=2) is None, "后方应通")


def test_net_offset():
    ranges = [1.0] * 360
    scan = _scan(ranges)
    off = {"front": 0.2, "rear": 0.0, "left": 0.0, "right": 0.0}
    _cnt, near = MM.sector_net(scan, 0.0, 10.0, 0.9, off["front"])
    ok(near is not None and abs(near - 0.8) < 1e-6, "净距：%s" % near)
    blk = MM.blocked_reason(scan, True, guard_angle=10.0, guard_dist=0.9,
                            offsets=off, hard_dist=0.0, min_points=2)
    ok(blk is not None, "0.8m 应进 0.9m 阈值")
    blk = MM.blocked_reason(scan, True, guard_angle=10.0, guard_dist=0.79,
                            offsets=off, hard_dist=0.0, min_points=2)
    ok(blk is None, "0.8m 不应进 0.79m 阈值")


def test_nearest_return():
    ranges = [3.0] * 360
    ranges[270] = 0.45          # 车体右侧
    scan = _scan(ranges)
    ret = MM.nearest_return(scan)
    ok(ret is not None and abs(ret["dist"] - 0.45) < 1e-6, "最近回波")
    ok(MM.side_of(270.0) == "right", "侧别")


if __name__ == "__main__":
    tests = [(k, v) for k, v in sorted(globals().items())
             if k.startswith("test_") and callable(v)]
    for name, fn in tests:
        fn()
        print("OK  %s" % name)
    print("\n全部 %d 项通过" % len(tests))
