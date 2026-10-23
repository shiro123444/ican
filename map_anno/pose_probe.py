#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""读一次 map -> base_footprint，打印位姿（给 slam_toolbox 定位核对用）。

用法: python3 pose_probe.py [目标帧，默认 base_footprint]
输出: POSE x y yaw_deg
"""
import math
import sys

import rclpy
import tf2_ros
from rclpy.node import Node
from rclpy.time import Time


def main():
    target = sys.argv[1] if len(sys.argv) > 1 else "base_footprint"
    rclpy.init()
    n = Node("pose_probe_once")
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)
    tr = None
    for _ in range(60):
        try:
            tr = buf.lookup_transform("map", target, Time())
            break
        except Exception:
            rclpy.spin_once(n, timeout_sec=0.1)
    if tr is None:
        print("NO_TF")
        rclpy.shutdown()
        return 1
    t = tr.transform.translation
    q = tr.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    print("POSE %.3f %.3f %.1f" % (t.x, t.y, math.degrees(yaw)))
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
