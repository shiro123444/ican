#!/usr/bin/env python3
"""直接读 /scan 原始数据（**不截断 6 m**），逐 10° 格显示最近回波 + 无效点统计。

用途：判定"某个方向没有回波"到底是
  ① 太远（>6m，只是被我们的 6m 截断丢掉了）  还是
  ② 太近（<range_min 0.2m，被雷达自己的盲区丢掉 / 被车体自遮挡）
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class N(Node):
    def __init__(self):
        super().__init__("scan_raw")
        self.m = None
        self.create_subscription(LaserScan, "/scan", self.cb, 5)

    def cb(self, m):
        self.m = m


def main():
    rclpy.init()
    n = N()
    t0 = time.time()
    while time.time() - t0 < 8 and n.m is None:
        rclpy.spin_once(n, timeout_sec=0.2)
    m = n.m
    if m is None:
        print("  8 秒内没收到 /scan")
        rclpy.shutdown()
        return
    print("  range_min=%s  range_max=%s  点数=%d  angle_min=%.3f  inc=%.4f"
          % (m.range_min, m.range_max, len(m.ranges), m.angle_min, m.angle_increment))
    rngs = m.ranges
    nan = sum(1 for r in rngs if r != r)
    inf = sum(1 for r in rngs if r == float("inf"))
    below = sum(1 for r in rngs if r == r and r < float("inf") and r < m.range_min)
    over6 = sum(1 for r in rngs if r == r and r < float("inf") and r > 6.0)
    print("  统计: NaN=%d  inf=%d  <range_min(%s)=%d  >6m=%d" %
          (nan, inf, m.range_min, below, over6))
    print()
    print("  10° 格 | 最近原始回波 | 有效点数  (雷达系；0°=雷达自己的正前)")
    for c in range(0, 360, 10):
        best = None
        cnt = 0
        for i, r in enumerate(rngs):
            a = math.degrees(m.angle_min + i * m.angle_increment)
            d = abs(((a - c + 180.0) % 360.0) - 180.0)
            if d > 5.0:
                continue
            if r != r or r == float("inf"):
                continue
            if r < m.range_min:
                continue
            cnt += 1
            if best is None or r < best:
                best = r
        cc = c if c <= 180 else c - 360
        print("   %+4d°  |  %s  |  %d"
              % (cc, ("%7.2f m" % best) if best is not None else "     --  ", cnt))
    rclpy.shutdown()


main()
