#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一次性速度序列测试：按 "v:sec,v:sec,..." 发脉冲，段间停车。

例：
  python3 probe_sequence.py --seq "0.60:0.35,0.38:1.0"
  python3 probe_sequence.py --seq "0.50:1.0"

只用于台架/短距离诊断；前后各发零速，最长 1.5 s 一段。
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.time import Time
import tf2_ros


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seq", required=True, help="v:秒,v:秒，例如 0.60:0.35,0.38:1.0")
    ap.add_argument("--steer", type=float, default=0.0)
    ap.add_argument("--gap", type=float, default=0.6, help="段间停车秒数")
    ap.add_argument("--brake-v", type=float, default=0.0, help="结束反向点刹速度，0=不刹")
    ap.add_argument("--brake-sec", type=float, default=0.25)
    ap.add_argument("--rate", type=float, default=20.0)
    a = ap.parse_args()
    seq = []
    for part in a.seq.split(","):
        v, sec = part.split(":")
        seq.append((float(v), float(sec)))
    if not seq:
        raise SystemExit("--seq 为空")
    if abs(a.steer) > 0.3:
        raise SystemExit("--steer 超过 0.3")
    for v, sec in seq:
        if abs(v) > 0.6 + 1e-9 or sec > 1.5 + 1e-9:
            raise SystemExit("单段 v 不能超过 0.6、sec 不能超过 1.5")

    rclpy.init()
    n = rclpy.create_node("probe_sequence")
    p = n.create_publisher(Twist, "/car_cmd_vel", 10)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)

    def pose():
        try:
            tr = buf.lookup_transform("map", "base_footprint", Time())
        except Exception:  # noqa: BLE001
            return None
        return (tr.transform.translation.x, tr.transform.translation.y,
                yaw_of(tr.transform.rotation))

    def send(v, sec):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(a.steer)
        t0 = time.time()
        k = 0
        while time.time() - t0 < sec:
            p.publish(m)
            k += 1
            rclpy.spin_once(n, timeout_sec=0.0)
            time.sleep(1.0 / max(5.0, a.rate))
        return k

    try:
        t0 = time.time()
        while time.time() - t0 < 3.0 and n.count_subscribers("/car_cmd_vel") < 1:
            rclpy.spin_once(n, timeout_sec=0.1)
        subs = n.count_subscribers("/car_cmd_vel")
        print("subs=%d seq=%s" % (subs, a.seq), flush=True)
        if subs < 1:
            print("没有 /car_cmd_vel 订阅者，拒绝发", flush=True)
            return 2
        p0 = pose()
        print("start pose=%s" % (p0,), flush=True)
        for i, (v, sec) in enumerate(seq):
            print("  [%d] v=%.2f sec=%.2f" % (i + 1, v, sec), flush=True)
            send(v, sec)
            if i != len(seq) - 1:
                send(0.0, a.gap)
        if a.brake_v > 0 and a.brake_sec > 0:
            print("  [brake] v=%.2f sec=%.2f" % (-a.brake_v, a.brake_sec), flush=True)
            # send() 用的是全局 steer；刹车时舵机回中
            old = a.steer
            a.steer = 0.0
            send(-a.brake_v, a.brake_sec)
            a.steer = old
        send(0.0, 0.6)
        p1 = pose()
        print("end pose=%s" % (p1,), flush=True)
        if p0 and p1:
            print("disp=%.3f m dyaw=%+.1f deg" % (
                math.hypot(p1[0] - p0[0], p1[1] - p0[1]),
                math.degrees(math.atan2(math.sin(p1[2] - p0[2]),
                                        math.cos(p1[2] - p0[2])))), flush=True)
        return 0
    finally:
        try:
            send(0.0, 0.4)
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
