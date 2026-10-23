#!/usr/bin/env python3
"""按时间记录"雷达各窗口的原始最近距离"，专查"贴着反而更大 / 数字乱跳"这类怪现象。

用法: python3 cal_trace.py [秒数=90] [间隔秒=0.3]
输出: stdout（一般重定向到 /tmp/caltrace.log）

窗口说明（角度是**雷达坐标系**；「雷达朝向」=0 时与车体系一致）：
    前±5 / ±10 / ±22 / ±35 / ±45   —— 越小越"只盯着正前方"，用来判断"到底有没有看到正前方那个东西"
    后±35                          —— 倒车判据用的窗口
    全车最近 = 所有有效回波里最近的那一个（含角度），用来找"它到底看见了什么"
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class Tracer(Node):
    def __init__(self):
        super().__init__("cal_trace")
        self.scan = None
        self.create_subscription(LaserScan, "/scan", self._cb, 5)

    def _cb(self, m):
        self.scan = m


def win(scan, center, half):
    """窗口内最近的有效回波 -> (距离, 角度)"""
    best = None
    ba = None
    a0 = scan.angle_min
    inc = scan.angle_increment
    rmax = min(scan.range_max, 6.0)
    for i, r in enumerate(scan.ranges):
        if not (scan.range_min <= r <= rmax):
            continue
        a = math.degrees(a0 + i * inc)
        d = abs(((a - center + 180.0) % 360.0) - 180.0)
        if d <= half and (best is None or r < best):
            best, ba = r, a
    return best, ba


def nearest(scan):
    best = None
    ba = None
    a0 = scan.angle_min
    inc = scan.angle_increment
    rmax = min(scan.range_max, 6.0)
    for i, r in enumerate(scan.ranges):
        if not (scan.range_min <= r <= rmax):
            continue
        if best is None or r < best:
            best, ba = r, math.degrees(a0 + i * inc)
    return best, ba


def f(x):
    return "  --  " if x is None else "%5.2f" % x


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 90.0
    iv = float(sys.argv[2]) if len(sys.argv) > 2 else 0.3
    rclpy.init()
    n = Tracer()
    t0 = time.time()
    while time.time() - t0 < 8 and n.scan is None:
        rclpy.spin_once(n, timeout_sec=0.2)
    if n.scan is None:
        print("  8 秒内没收到 /scan —— 雷达在跑吗？")
        rclpy.shutdown()
        return
    print("  开始记录 %g 秒，间隔 %gs（角度=雷达坐标系）" % (dur, iv))
    print("      t |  前±5  前±10  前±22  前±35  前±45 |  后±35 | 全车最近")
    print("  ------+----------------------------------------+--------+----------")
    t0 = time.time()
    nxt = 0.0
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.05)
        now = time.time() - t0
        if now < nxt:
            continue
        nxt = now + iv
        s = n.scan
        w = [win(s, 0.0, h)[0] for h in (5, 10, 22, 35, 45)]
        b = win(s, 180.0, 35)[0]
        nd, na = nearest(s)
        print("  %6.1fs | %s %s %s %s %s | %s | %s @ %s"
              % (now, f(w[0]), f(w[1]), f(w[2]), f(w[3]), f(w[4]), f(b),
                 f(nd), "--" if na is None else "%.1f°" % (na % 360.0)),
              flush=True)
    rclpy.shutdown()


main()
