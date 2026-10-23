#!/usr/bin/env python3
"""把雷达一圈打成"极坐标直方图"：每 10° 一格，给出该格最近距离 + 阈值内点数。
   用途：判断"到底哪个方向有东西、避障为什么会拦"（比 8 方向更细）。
   用法：python3 scan_hist.py [阈值m，默认0.8]
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

BIN = 10.0
THR = float(sys.argv[1]) if len(sys.argv) > 1 else 0.8


class N(Node):
    def __init__(self):
        super().__init__("scan_hist")
        self.m = None
        self.create_subscription(LaserScan, "/scan", self.cb, 10)

    def cb(self, m):
        self.m = m


def main():
    rclpy.init()
    n = N()
    t = time.time()
    while time.time() - t < 10 and n.m is None:
        rclpy.spin_once(n, timeout_sec=0.2)
    m = n.m
    if m is None:
        print("  10 秒没收到 /scan")
        rclpy.shutdown()
        return
    print("  角度范围 %.1f~%.1f° 步进 %.2f° 共 %d 点  range_min=%.2fm"
          % (math.degrees(m.angle_min), math.degrees(m.angle_max),
             math.degrees(m.angle_increment), len(m.ranges), m.range_min))
    bins = {}
    for i, r in enumerate(m.ranges):
        a = ((math.degrees(m.angle_min + i * m.angle_increment) + 180.0) % 360.0) - 180.0
        v = float(r)
        if v != v or v in (float("inf"), float("-inf")) or v < m.range_min or v > 6.0:
            continue
        c = int(math.floor((a + 180.0) / BIN)) * BIN - 180
        d = bins.setdefault(c, {"min": None, "cnt": 0})
        if d["min"] is None or v < d["min"]:
            d["min"] = v
        if v < THR:
            d["cnt"] += 1
    print("  每 %g° 一格（0°=雷达 0°，正角=偏左）：最近距离 / %.1fm 内点数" % (BIN, THR))
    for c in sorted(bins):
        d = bins[c]
        if d["min"] is None:
            continue
        bar = "#" * min(50, int(d["cnt"] // 2)) if d["cnt"] else ""
        flag = "  ← 阈值内" if d["cnt"] else ""
        print("  %+5d°  %5.2f m  %4d  %s%s" % (c, d["min"], d["cnt"], bar, flag))
    near = [c for c in sorted(bins) if bins[c]["cnt"]]
    print()
    print("  阈值内有点的角度格: %s" % (near if near else "无（阈值内一个点都没有）"))
    rclpy.shutdown()


main()
