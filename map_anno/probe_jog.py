#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一次性直行/打舵脉冲：确认底盘到底动没动。

只发很短的一段时间，然后连续发零速。默认 0.30 m/s × 0.5 s。
不依赖 TF/地图，适合台架/短距离诊断。

用法：
  python3 probe_jog.py --v 0.30 --sec 0.5
  python3 probe_jog.py --v 0.12 --sec 0.5 --steer 0.1
"""
import argparse
import time

import rclpy
from geometry_msgs.msg import Twist


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--v", type=float, default=0.30, help="linear.x，m/s")
    ap.add_argument("--sec", type=float, default=0.5, help="保持秒数")
    ap.add_argument("--steer", type=float, default=0.0, help="angular.z，±0.3 以内")
    ap.add_argument("--rate", type=float, default=20.0)
    a = ap.parse_args()
    if abs(a.v) > 0.30 + 1e-9:
        raise SystemExit("--v 超过 0.30，拒绝")
    if abs(a.steer) > 0.30 + 1e-9:
        raise SystemExit("--steer 超过 0.30，拒绝")
    if a.sec > 2.0:
        raise SystemExit("--sec 超过 2.0，拒绝")

    rclpy.init()
    n = rclpy.create_node("probe_jog")
    p = n.create_publisher(Twist, "/car_cmd_vel", 10)

    def send(v, steer, sec):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(steer)
        t0 = time.time()
        k = 0
        while time.time() - t0 < sec:
            p.publish(m)
            k += 1
            time.sleep(1.0 / max(5.0, a.rate))
        return k

    try:
        t0 = time.time()
        while time.time() - t0 < 3.0 and n.count_subscribers("/car_cmd_vel") < 1:
            time.sleep(0.1)
        subs = n.count_subscribers("/car_cmd_vel")
        print("subs=%d  v=%.2f steer=%+.2f sec=%.2f" % (subs, a.v, a.steer, a.sec),
              flush=True)
        if subs < 1:
            print("没有 /car_cmd_vel 订阅者，拒绝发", flush=True)
            return 2
        print("go", flush=True)
        k = send(a.v, a.steer, a.sec)
        send(0.0, 0.0, 0.6)
        print("sent=%d，已发零速" % k, flush=True)
        return 0
    finally:
        try:
            send(0.0, 0.0, 0.4)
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
    raise SystemExit(main())
