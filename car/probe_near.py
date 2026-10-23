#!/usr/bin/env python3
"""近场真相三件套：
  ① 无效回波(inf/NaN)出现在哪些角度 —— 有东西挡在极近处会让那一小片角度变成 inf
  ② 所有 < 0.8 m 的有效回波 —— 看"最近到底看到了什么"
  ③ 抓一帧摄像头画面存到 /tmp/frame.jpg（独立证据，不依赖雷达）
用法: python3 probe_near.py
"""
import math
import sys
import time
import urllib.request

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class N(Node):
    def __init__(self):
        super().__init__("probe_near")
        self.m = None
        self.create_subscription(LaserScan, "/scan", self._cb, 5)

    def _cb(self, m):
        self.m = m


def grab_frame(out="/tmp/frame.jpg"):
    try:
        data = b""
        with urllib.request.urlopen("http://127.0.0.1:8088/stream.mjpg",
                                    timeout=10) as r:
            while len(data) < 800000:
                chunk = r.read(8192)
                if not chunk:
                    break
                data += chunk
                i = data.find(b"\xff\xd8")
                j = data.find(b"\xff\xd9", i + 2)
                if i >= 0 and j > i:
                    with open(out, "wb") as f:
                        f.write(data[i:j + 2])
                    return j + 2 - i
    except Exception as e:  # noqa: BLE001
        return "抓帧失败: %s" % e
    return None


def main():
    rclpy.init()
    n = N()
    t0 = time.time()
    while time.time() - t0 < 8 and n.m is None:
        rclpy.spin_once(n, timeout_sec=0.2)
    m = n.m
    if m is None:
        print("  没收到 /scan")
        return
    rngs = m.ranges
    a0, inc = m.angle_min, m.angle_increment
    print("  range_min=%.2f  点数=%d" % (m.range_min, len(rngs)))
    bad = []
    near = []
    for i, r in enumerate(rngs):
        a = math.degrees(a0 + i * inc)
        a = a % 360.0
        if r != r or r == float("inf"):
            bad.append(a)
            continue
        if r < m.range_min:
            bad.append(a)
            continue
        if r < 0.8:
            near.append((round(a, 1), round(r, 2)))
    print()
    print("  ① 无效/极近（被 range_min 丢掉）的回波角度：共 %d 个" % len(bad))
    if bad:
        # 连续的归成区间
        bad.sort()
        segs = []
        s = p = bad[0]
        for x in bad[1:]:
            if x - p > 1.2:
                segs.append((s, p))
                s = x
            p = x
        segs.append((s, p))
        print("     角度区间:", "  ".join("%.1f~%.1f°" % (x, y) for x, y in segs))
        print("     原始角度:", "  ".join("%.0f" % x for x in bad[:40]))
    else:
        print("     没有 —— 说明没有任何一条光束被极近的物体挡住")
    print()
    print("  ② < 0.8 m 的有效回波：共 %d 个" % len(near))
    if near:
        near.sort(key=lambda t: t[1])
        for a, r in near[:20]:
            print("     %6.1f°  %.2f m" % (a, r))
    else:
        print("     一个都没有 —— 0.8 m 内雷达『什么也没看到』")
    print()
    n_frame = grab_frame()
    print("  ③ 摄像头帧: %s" % (n_frame if isinstance(n_frame, str)
                              else "%s 字节 -> /tmp/frame.jpg" % n_frame))
    rclpy.shutdown()


main()
