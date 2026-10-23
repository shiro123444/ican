#!/usr/bin/env python3
"""用"车自己慢慢前进/后退"来标定各方向读数 —— 拿位移当尺子。

一次脉冲 = 低速点动 (默认 PWM+90 / 500ms)，脉冲前后各记一次各 10° 格的最近原始回波。
前进时如果 0° 附近读数**变小**、180° 附近**变大** → 雷达 0° 就是车头（朝向正确）；
        若正好相反                       → 雷达装反了，把「雷达朝向」设 180°。

安全：每步之前先看读数，太近就中止；退出时停车（atexit + SIGTERM）。
用法: python3 dist_probe.py fwd|back|both [脉冲数=5] [PWM=90] [ms=500]
"""
import atexit
import json
import math
import signal
import sys
import time
import urllib.request

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

W = "http://127.0.0.1:8088"
# 只统计这 12 个方向的 ±15° 窗（雷达系角度）
BINS = [0, 30, 60, 90, 120, 150, 180, -150, -120, -90, -60, -30]
FRONT_SAFE = 0.35    # 前方最近点小于这个值就不敢再往前
REAR_SAFE = 0.5      # 后方最近点小于这个值就不敢再往后


class N(Node):
    def __init__(self):
        super().__init__("dist_probe")
        self.m = None
        self.create_subscription(LaserScan, "/scan", self._cb, 5)

    def _cb(self, m):
        self.m = m


def post(u):
    with urllib.request.urlopen(urllib.request.Request(W + u, method="POST"),
                                timeout=5) as r:
        return json.load(r)


def pump(node, sec=0.8):
    """把回调转起来，收够当前帧（少了这一句就会一直读第一帧，数据是"冻"的）"""
    t0 = time.time()
    while time.time() - t0 < sec:
        rclpy.spin_once(node, timeout_sec=0.05)


def snap(node):
    pump(node, 0.6)
    m = node.m
    if m is None:
        return None
    out = {}
    for c in BINS:
        cc = float(c % 360)
        best = None
        for i, r in enumerate(m.ranges):
            a = math.degrees(m.angle_min + i * m.angle_increment)
            d = abs(((a - cc + 180.0) % 360.0) - 180.0)
            if d > 15.0:
                continue
            if r != r or r == float("inf") or r < m.range_min:
                continue
            if best is None or r < best:
                best = r
        out[c] = None if best is None else round(best, 2)
    return out


def wedge_min(s, center):
    """±35° 内最近（避障判据用的那个）"""
    vals = []
    for c in BINS:
        d = abs(((c - center + 180.0) % 360.0) - 180.0)
        if d <= 35.0 and s.get(c) is not None:
            vals.append(s[c])
    return min(vals) if vals else None


def fmt(v):
    return "  -- " if v is None else "%5.2f" % v


def restore():
    try:
        post("/api/teleop/stop")
    except Exception:
        pass


def main():
    direction = sys.argv[1] if len(sys.argv) > 1 else "both"
    npulse = int(sys.argv[2]) if len(sys.argv) > 2 else 5
    spd = float(sys.argv[3]) if len(sys.argv) > 3 else 90.0
    ms = int(sys.argv[4]) if len(sys.argv) > 4 else 500
    rclpy.init()
    n = N()
    t0 = time.time()
    while time.time() - t0 < 8 and n.m is None:
        rclpy.spin_once(n, timeout_sec=0.2)
    if n.m is None:
        print("  没收到 /scan")
        return
    atexit.register(restore)
    signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))
    post("/api/teleop/stop")
    time.sleep(0.5)
    print("  列 = 雷达系角度（0=雷达正前）；每格是 ±15° 窗内的最近原始回波")
    print("  脉冲: PWM+%g / %dms，共 %d 次/方向" % (spd, ms, npulse))
    print()
    hdr = "     步 | " + " ".join("%6d" % c for c in BINS)
    for d in (("fwd", "back") if direction == "both" else (direction,)):
        base = snap(n)
        print("  ---- %s ----" % ("前进" if d == "fwd" else "后退"))
        print(hdr)
        print("      0 | " + " ".join(fmt(base.get(c)) for c in BINS))
        for k in range(1, npulse + 1):
            s0 = snap(n)
            if d == "fwd":
                m = wedge_min(s0, 0.0)
                if m is not None and m < FRONT_SAFE:
                    print("  ⚠ 前方最近 %.2f m < %.2f m，停止前进测试" % (m, FRONT_SAFE))
                    break
            else:
                m = wedge_min(s0, 180.0)
                if m is not None and m < REAR_SAFE:
                    print("  ⚠ 后方最近 %.2f m < %.2f m，停止后退测试" % (m, REAR_SAFE))
                    break
            post("/api/jog?dir=%s&ms=%d&spd=%g" % (d, ms, spd))
            time.sleep(ms / 1000.0 + 1.3)
            s = snap(n)
            print("  %5d | " % k + " ".join(fmt(s.get(c)) for c in BINS))
        post("/api/teleop/stop")
        time.sleep(1.0)
    print()
    print("  判读：")
    print("   · 前进时 0° 附近 变小、180° 附近 变大（后退相反）→ 雷达 0° = 车头（朝向保持 0°）")
    print("   · 若正好相反 → 雷达 0° = 车尾（把「雷达朝向」设 180°）")
    print("   · 读数变化量 ≈ 车实际走的距离 → 读数与距离是线性的（可以放心用安装偏置去校准）")
    restore()
    rclpy.shutdown()


main()
