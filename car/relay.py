#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""测试用临时转发器：/cmd_vel → /car_cmd_vel（不带红绿灯逻辑）。

nav2 的控制器发的是 /cmd_vel，车底盘听的是 /car_cmd_vel，中间本来是 go.py 在转发。
所以「先跑一个 1.5 m 小目标」的时候车上还没有 go.py，必须先用这个东西把指令接上。

只转发，不改任何值。由 run_task1.py --test 起，跑完就杀掉。
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Relay(Node):
    def __init__(self):
        super().__init__("cmd_vel_relay_test")
        self.pub = self.create_publisher(Twist, "/car_cmd_vel", 10)
        self.create_subscription(Twist, "/cmd_vel", self.cb, 10)
        self.get_logger().info("relay /cmd_vel -> /car_cmd_vel")

    def cb(self, m):
        self.pub.publish(m)


def main():
    rclpy.init()
    n = Relay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
