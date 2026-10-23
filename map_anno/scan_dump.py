#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""车端一次性小工具：把 /scan 的一帧转到 map 坐标系，写 /tmp/scan_map.json。

只读，不发任何控制指令。由 run_task1.py --pose 推上来执行。

输出 JSON:
  {"ok": true, "frame": "laser_link", "n": 312,
   "pts": [[x, y], ...],              # 已变换到 map 坐标系
   "robot": [x, y, yaw],              # map <- base_footprint
   "scan_stamp": 1234.5}
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

OUT = "/tmp/scan_map.json"
RMIN, RMAX = 0.15, 6.0


class N(Node):
    def __init__(self):
        super().__init__("scan_dump_once")
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.msg = None
        self.create_subscription(LaserScan, "/scan", self.cb, 10)

    def cb(self, m):
        self.msg = m


def lookup(node, target, source, stamp=None):
    """先按时间戳，再退回最新，最多等 5 秒。"""
    last = None
    for _ in range(50):
        for t in ([Time.from_msg(stamp)] if stamp is not None else []) + [Time()]:
            try:
                return node.buf.lookup_transform(target, source, t)
            except Exception as exc:  # noqa: BLE001
                last = exc
        rclpy.spin_once(node, timeout_sec=0.1)
    raise RuntimeError("TF %s<-%s 拿不到: %s" % (target, source, last))


def main():
    rclpy.init()
    n = N()
    t0 = time.time()
    while time.time() - t0 < 12 and n.msg is None:
        rclpy.spin_once(n, timeout_sec=0.2)
    m = n.msg
    if m is None:
        print("12 秒没收到 /scan（雷达/nav 起了吗）")
        rclpy.shutdown()
        return 1

    frame = (m.header.frame_id or "laser_link").lstrip("/")
    try:
        tr = lookup(n, "map", frame, m.header.stamp)
        robot = lookup(n, "map", "base_footprint")
    except RuntimeError as exc:
        print(str(exc))
        rclpy.shutdown()
        return 1

    tx = tr.transform.translation
    q = tr.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    rot = ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
           (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
           (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))

    pts = []
    inc = m.angle_increment
    a0 = m.angle_min
    for i, r in enumerate(m.ranges):
        try:
            r = float(r)
        except (TypeError, ValueError):
            continue
        if not (RMIN <= r <= RMAX) or not math.isfinite(r):
            continue
        a = a0 + i * inc
        px, py = r * math.cos(a), r * math.sin(a)
        qx = rot[0][0] * px + rot[0][1] * py + rot[0][2] * 0.0 + tx.x
        qy = rot[1][0] * px + rot[1][1] * py + rot[1][2] * 0.0 + tx.y
        pts.append([round(qx, 3), round(qy, 3)])

    rq = robot.transform.rotation
    ryaw = math.atan2(2 * (rq.w * rq.z + rq.x * rq.y),
                      1 - 2 * (rq.y * rq.y + rq.z * rq.z))
    rt = robot.transform.translation

    data = {"ok": True, "frame": frame, "n": len(pts), "pts": pts,
            "robot": [round(rt.x, 3), round(rt.y, 3), round(ryaw, 4)],
            "scan_stamp": round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 3)}
    with open(OUT, "w", encoding="utf-8") as fh:
        json.dump(data, fh)
    print("OK n=%d frame=%s robot=(%.2f, %.2f, %.1f°)" %
          (len(pts), frame, rt.x, rt.y, math.degrees(ryaw)))
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
