#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""读一帧 /scan，打印正前方 ±25° 最近距离。只读。"""
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class N(Node):
    def __init__(self):
        super().__init__("scan_min")
        self.m = None
        self.create_subscription(LaserScan, "/scan", self.cb, 10)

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
        print("no scan", flush=True)
        return 1
    best = 9.9
    for i, r in enumerate(m.ranges):
        try:
            r = float(r)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(r) or r < 0.12 or r > 6.0:
            continue
        a = m.angle_min + i * m.angle_increment
        a = (a + math.pi) % (2 * math.pi) - math.pi
        if abs(a) <= math.radians(25.0) and r < best:
            best = r
    print("front_min=%.2f" % best, flush=True)
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
