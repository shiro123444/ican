#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一次性诊断：只发静态打舵指令，打印 /car_cmd_vel 的订阅者数量。

不发 linear.x（恒 0），车不会平移。
"""
import time

import rclpy
from geometry_msgs.msg import Twist


def main():
    rclpy.init()
    n = rclpy.create_node("probe_cmd")
    p = n.create_publisher(Twist, "/car_cmd_vel", 10)
    print("publisher created", flush=True)
    for i in range(10):
        print("subs=%d" % n.count_subscribers("/car_cmd_vel"), flush=True)
        time.sleep(0.5)
    m = Twist()
    m.linear.x = 0.0
    m.angular.z = 0.3
    t0 = time.time()
    nsend = 0
    while time.time() - t0 < 8.0:
        p.publish(m)
        nsend += 1
        rclpy.spin_once(n, timeout_sec=0.0)
        time.sleep(0.05)
    print("sent=%d subs=%d" % (nsend, n.count_subscribers("/car_cmd_vel")), flush=True)
    m.angular.z = 0.0
    for _ in range(10):
        p.publish(m)
        time.sleep(0.05)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
