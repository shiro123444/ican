#!/usr/bin/env python3
"""手推车，看 /odom 报出来的位移方向 —— 用来判定「雷达 0° 朝车头还是车尾」。

原理：rf2o 激光里程计用 /scan 算位移。若雷达实际是反装的、而里程计按"没反"算，
       那么车被往前推时，/odom 会报成"往后退"（dx 变负）。
       反之若 dx 为正、且大小与推的距离接近 → 雷达朝向与里程计一致。

不用电机、不动避障，安全。用法：
    python3 push_probe.py [观察秒数，默认 30]
把车**沿车头方向往前推 30cm 左右**，然后松手。脚本会把位移实时打出来。
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

TOPICS = ("/odom", "/odom_rf2o")


class P(Node):
    def __init__(self):
        super().__init__("push_probe")
        self.data = {}
        for t in TOPICS:
            self.create_subscription(
                Odometry, t, (lambda msg, tt=t: self._cb(msg, tt)), 10)

    def _cb(self, m, topic):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        self.data[topic] = (p.x, p.y, yaw, time.time())


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    rclpy.init()
    n = P()
    t0 = time.time()
    while time.time() - t0 < 8 and not n.data:
        rclpy.spin_once(n, timeout_sec=0.2)
    if not n.data:
        print("  8 秒内没收到 /odom —— rf2o 没在跑？")
        rclpy.shutdown()
        return
    topics = sorted(n.data)
    print("  收到话题:", topics)
    base = {t: n.data[t] for t in topics}
    print("  请现在把车【沿车头方向慢慢往前推 30cm 左右】，然后松手…")
    print()
    print("      t    话题          dx(前+)    dy(左+)   走多远    yaw变化")
    t0 = time.time()
    last = 0.0
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.1)
        now = time.time() - t0
        if now - last < 1.0:
            continue
        last = now
        for t in topics:
            b = base[t]
            c = n.data[t]
            dx, dy = c[0] - b[0], c[1] - b[1]
            d = math.hypot(dx, dy)
            if d < 0.01 and abs(c[2] - b[2]) < 1.0:
                continue
            print("  %5.1fs  %-12s %+8.3f  %+8.3f  %7.3f m  %+7.1f°"
                  % (now, t, dx, dy, d, c[2] - b[2]))
    print()
    print("  判读：dx 明显为正 且 |dy| 很小 → 里程计的『前』就是车的『前』（雷达朝向与里程计一致）")
    print("        dx 明显为负              → rf2o 把车的『前』算成了『后』（雷达是反装的）")
    print("        |dy| 与 dx 相当          → 差了 90°，雷达是侧装的")
    rclpy.shutdown()


main()
