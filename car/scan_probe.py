#!/usr/bin/env python3
"""被动读一次 /scan，按 15° 一圈打印最近距离，看清雷达到底"看得到"什么。
不发任何控制指令。"""
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class Probe(Node):
    def __init__(self):
        super().__init__("scan_probe2")
        self.msg = None
        self.create_subscription(LaserScan, "/scan", self.cb, 10)

    def cb(self, m):
        self.msg = m


def main():
    rclpy.init()
    n = Probe()
    t0 = time.time()
    while time.time() - t0 < 10 and n.msg is None:
        rclpy.spin_once(n, timeout_sec=0.2)
    m = n.msg
    if m is None:
        print("10 秒内没收到 /scan")
        rclpy.shutdown()
        return
    inc = m.angle_increment
    rmax = min(m.range_max, 12.0)
    buckets = {}
    total_valid = 0
    for i, r in enumerate(m.ranges):
        try:
            r = float(r)
        except (TypeError, ValueError):
            continue
        if not (m.range_min <= r <= rmax):
            continue
        total_valid += 1
        a = m.angle_min + i * inc
        a = math.degrees(math.atan2(math.sin(a), math.cos(a)))   # 归一化到 -180~180
        k = int((a + 180) // 15) * 15 - 180
        if k not in buckets or r < buckets[k][0]:
            buckets[k] = (r, a)
    print(f"frame_id={m.header.frame_id}  点数={len(m.ranges)}  有效点={total_valid}  "
          f"量程 {m.range_min:.2f}~{m.range_max:.1f} m")
    print("角度区间        最近距离   备注")
    for k in range(-180, 180, 15):
        if k in buckets:
            r, a = buckets[k]
            mark = "  <== 正前(0°)" if k == 0 else ("  <== 正后(180°)" if k == -180 else "")
            bar = "#" * max(0, int((3.0 - min(r, 3.0)) * 16))
            print(f"{k:+5d}°~{k + 15:+4d}°   {r:6.2f} m  {bar}{mark}")
        else:
            mark = "  <== 正前(0°)" if k == 0 else ("  <== 正后(180°)" if k == -180 else "")
            print(f"{k:+5d}°~{k + 15:+4d}°      ---     （没有回波）{mark}")
    rclpy.shutdown()


main()
