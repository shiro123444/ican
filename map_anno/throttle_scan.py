#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 /scan 限流成 /scan_nav（默认 4 Hz），只给 nav2（AMCL + 代价地图）用。

为什么需要：RF2O 的 ICP 在这块板子上只能跑 ~5 Hz，而雷达是 10 Hz。
nav2 的 MessageFilter 消化不了 10 Hz，队列越积越老，最后全被判成
"timestamp earlier than all data" 丢掉 —— 现象就是 AMCL 一帧都不更新。

RF2O 仍然吃原始 /scan（不影响里程计精度）。
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class Throttle(Node):
    def __init__(self):
        super().__init__("scan_throttle")
        self.declare_parameter("rate", 4.0)
        self.declare_parameter("src", "/scan")
        self.declare_parameter("dst", "/scan_nav")
        rate = float(self.get_parameter("rate").value)
        src = self.get_parameter("src").value
        dst = self.get_parameter("dst").value
        self.min_gap = 1.0 / max(rate, 0.5)
        self.pub = self.create_publisher(LaserScan, dst, 5)
        self.sub = self.create_subscription(LaserScan, src, self.cb, 5)
        self.last = -1e9
        self.n_in = self.n_out = 0
        self.create_timer(10.0, self.report)
        self.get_logger().info("throttle %s -> %s @ %.1f Hz" % (src, dst, rate))

    def cb(self, m):
        self.n_in += 1
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if st - self.last < self.min_gap:
            return
        self.last = st
        self.pub.publish(m)
        self.n_out += 1

    def report(self):
        self.get_logger().info("in=%d out=%d" % (self.n_in, self.n_out))
        self.n_in = self.n_out = 0


def main():
    rclpy.init()
    n = Throttle()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
