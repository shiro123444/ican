#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""scan_delay.py —— 把激光延迟 N 秒再发到另一个话题。

为什么需要：
  RF2O 的 odom->base_footprint TF 比 /scan 晚到一点，AMCL 的 message filter
  在扫描时刻查不到 TF，就会一直丢帧（车上见过 500+ 次）。
  把扫描缓冲 0.15 s 再发出去，等 TF 追上，AMCL 就能正常匹配。

注意：这是“用位姿延迟换 TF 可用”，delay 不要设太大：
  0.15 s 在 0.4 m/s 下约 6 cm；0.5 s 会到 18 cm，转弯时航向差十几度。

参数：
  delay         缓冲秒数，默认 0.15（0 表示只转发不延迟）
  input_topic   默认 /scan
  output_topic  默认 /scan_delayed
  beams         降采样到多少线，默认 450；0 = 保持原样
  max_queue     最多缓存多少帧，默认 60（防止上游突然爆量吃内存）

时间戳保持不变（非常重要）：AMCL 要拿“扫描时刻”去查 TF，改了 stamp 就白等。
"""
import collections
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanDelay(Node):
    def __init__(self):
        super().__init__("scan_delay")
        self.declare_parameter("delay", 0.15)
        self.declare_parameter("input_topic", "/scan")
        self.declare_parameter("output_topic", "/scan_delayed")
        self.declare_parameter("beams", 450)
        self.declare_parameter("max_queue", 60)

        self.delay = max(0.0, float(self.get_parameter("delay").value))
        in_topic = str(self.get_parameter("input_topic").value)
        out_topic = str(self.get_parameter("output_topic").value)
        self.beams = int(self.get_parameter("beams").value)
        self.max_queue = max(1, int(self.get_parameter("max_queue").value))

        self.buf = collections.deque()
        self.pub = self.create_publisher(LaserScan, out_topic, qos_profile_sensor_data)
        self.sub = self.create_subscription(
            LaserScan, in_topic, self._cb, qos_profile_sensor_data)
        self.timer = self.create_timer(0.02, self._tick)  # 50 Hz
        self.get_logger().info(
            "scan_delay: %s -> %s, delay=%.3fs, beams=%s"
            % (in_topic, out_topic, self.delay,
               self.beams if self.beams > 0 else "keep"))

    def _cb(self, msg):
        # 记“收到时刻”，不是 header.stamp：要等的是 TF 到达，不是雷达采样
        self.buf.append((self.get_clock().now().nanoseconds / 1e9, msg))
        while len(self.buf) > self.max_queue:
            self.buf.popleft()

    def _tick(self):
        if not self.buf:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        while self.buf and now - self.buf[0][0] >= self.delay:
            _, msg = self.buf.popleft()
            self.pub.publish(self._downsample(msg))

    def _downsample(self, msg):
        n = len(msg.ranges)
        if self.beams <= 0 or n <= self.beams:
            return msg
        step = int(math.ceil(n / float(self.beams)))
        msg.ranges = list(msg.ranges)[::step]
        if msg.intensities:
            msg.intensities = list(msg.intensities)[::step]
        msg.angle_increment = float(msg.angle_increment) * step
        msg.angle_max = float(msg.angle_min) + (
            max(0, len(msg.ranges) - 1) * float(msg.angle_increment))
        return msg


def main():
    rclpy.init()
    node = ScanDelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
