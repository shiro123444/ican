#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""驱动轮架空时的方向/死区/刹车测试。只发 /car_cmd_vel，车不会平移。"""
import time

import rclpy
from geometry_msgs.msg import Twist

STEPS = [
    ("+0.30 (PWM 1530) 前?", 0.30, 1.5),
    ("+0.60 (PWM 1560) 前?", 0.60, 1.5),
    ("-0.30 (PWM 1470) 后?", -0.30, 1.5),
    ("-0.60 (PWM 1440) 后?", -0.60, 1.5),
    ("+0.60 1.0s 后 -1.50 刹 0.5s", 0.60, 1.0),
]


def main():
    rclpy.init()
    n = rclpy.create_node("wheel_test")
    p = n.create_publisher(Twist, "/car_cmd_vel", 10)

    def send(v, sec):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = 0.0
        t0 = time.time()
        k = 0
        while time.time() - t0 < sec:
            p.publish(m)
            k += 1
            rclpy.spin_once(n, timeout_sec=0.0)
            time.sleep(0.05)
        return k

    try:
        t0 = time.time()
        while time.time() - t0 < 3.0 and n.count_subscribers("/car_cmd_vel") < 1:
            time.sleep(0.1)
        print("subs=%d" % n.count_subscribers("/car_cmd_vel"), flush=True)
        for i, (label, v, sec) in enumerate(STEPS, 1):
            print("\n[%d/%d] %s" % (i, len(STEPS), label), flush=True)
            print("  2…", flush=True)
            time.sleep(1.0)
            print("  1… 发", flush=True)
            time.sleep(1.0)
            send(v, sec)
            if i == 5:
                print("  brake -1.50 × 0.5", flush=True)
                send(-1.50, 0.5)
            send(0.0, 1.0)
            print("  已停 1s", flush=True)
        print("\n完成", flush=True)
        return 0
    finally:
        try:
            send(0.0, 0.8)
        except Exception:  # noqa: BLE001
            pass
        try:
            n.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
