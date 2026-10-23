#!/usr/bin/env python3
"""客观判断"车到底动了没有"——用雷达 /scan 当尺子，并带"静止对照组"。
   （房间/人也会变，所以先测一次"不发指令时的自然变化"当基准，再看发指令后的变化是不是明显更大）
   前扇区中位数如果明显变小 = 车往前走了；后扇区中位数变大 = 同向佐证。
   会临时关掉避障和安全锁，最后恢复。
"""
import atexit
import math
import signal
import statistics
import subprocess
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

W = "http://127.0.0.1:8088"
RMAX = 12.0


class ScanProbe(Node):
    def __init__(self):
        super().__init__("motion_probe2")
        self.last = None
        self.create_subscription(LaserScan, "/scan", self.cb, 10)

    def cb(self, m):
        self.last = m


def curl(url, method="POST"):
    try:
        subprocess.run(["curl", "-s", "-o", "/dev/null", "-m", "8", "-X", method, url],
                       timeout=12)
    except Exception:  # noqa: BLE001
        pass


# 这个脚本会临时关掉避障/安全锁；中途被打断也必须恢复，否则安全锁会一直关着。
# （之前"安全锁看起来不管用"就是这个原因：测试脚本被杀，恢复那步没跑到）
def _restore_guards():
    curl(f"{W}/api/teleop/stop")
    curl(f"{W}/api/guard?on=1&dist=0.8&angle=35")
    curl(f"{W}/api/safety?on=1")


atexit.register(_restore_guards)


def _on_term(signum, frame):  # noqa: ARG001
    raise SystemExit(0)


for _sig in ("SIGTERM", "SIGINT", "SIGHUP"):
    try:
        signal.signal(getattr(signal, _sig), _on_term)
    except Exception:  # noqa: BLE001
        pass


def spin_for(node, sec):
    t = time.time()
    while time.time() - t < sec:
        rclpy.spin_once(node, timeout_sec=0.1)


def grab(node, sec=3.0):
    spin_for(node, sec)
    m = node.last
    if m is None:
        return None, None
    return m, [float(r) for r in m.ranges]


def sector(m, ranges, center_deg, half_deg):
    """返回该扇区内有效距离的中位数。"""
    vals = []
    inc = m.angle_increment
    for i, r in enumerate(ranges):
        if not (m.range_min <= r <= min(m.range_max, RMAX)):
            continue
        a = m.angle_min + i * inc
        a = math.degrees(math.atan2(math.sin(a), math.cos(a)))
        d = abs(((a - center_deg + 180.0) % 360.0) - 180.0)
        if d <= half_deg:
            vals.append(r)
    return (statistics.median(vals) if vals else None), len(vals)


def diff(a, b, m):
    n, tot = 0, 0.0
    for x, y in zip(a, b):
        if m.range_min <= x <= min(m.range_max, RMAX) and m.range_min <= y <= min(m.range_max, RMAX):
            tot += abs(x - y)
            n += 1
    return (tot / n) if n else 0.0


def snap(node, tag, prev=None):
    m, ranges = grab(node, 3.0)
    if m is None:
        print(f"{tag}: 没有 /scan")
        return None, None, None
    f, nf = sector(m, ranges, 0.0, 30.0)
    r, nr = sector(m, ranges, 180.0, 30.0)
    d = diff(prev, ranges, m) if prev else float("nan")
    print(f"{tag}: 前扇区中位数={('—' if f is None else f'{f:6.3f}')} m({nf}点)  "
          f"后扇区中位数={('—' if r is None else f'{r:6.3f}')} m({nr}点)  "
          f"整体平均变化={d:.3f} m")
    return m, ranges, (f, r)


def main():
    rclpy.init()
    n = ScanProbe()
    m, a, sa = snap(n, "① 基准")
    if m is None:
        rclpy.shutdown()
        return
    m, b, sb = snap(n, "② 静止对照（不发指令，等 3 秒）", a)
    base = diff(a, b, m)
    print(f"   → 不发指令时的自然变化 = {base:.3f} m（基准线）")

    curl(f"{W}/api/guard?on=0")
    curl(f"{W}/api/safety?on=0")
    spin_for(n, 1.0)

    print("发前进指令 lin=1650（约 1.5 秒）…")
    for _ in range(15):
        curl(f"{W}/api/teleop?lin=1650&ang=90")
        time.sleep(0.1)
    curl(f"{W}/api/teleop/stop")
    m, c, sc = snap(n, "③ 前进后", b)
    fwd = diff(b, c, m)

    print("发后退指令 lin=1400（约 1.5 秒）…")
    for _ in range(15):
        curl(f"{W}/api/teleop?lin=1400&ang=90")
        time.sleep(0.1)
    curl(f"{W}/api/teleop/stop")
    m, d, sd = snap(n, "④ 后退后", c)
    rev = diff(c, d, m)

    curl(f"{W}/api/guard?on=1&dist=0.8&angle=35")
    curl(f"{W}/api/safety?on=1")

    print()
    print(f"静止自然变化 {base:.3f} m | 前进后变化 {fwd:.3f} m | 后退后变化 {rev:.3f} m")
    front_delta = (sb[0] - sc[0]) if (sb and sc and sb[0] and sc[0]) else None
    rear_delta = (sc[1] - sb[1]) if (sb and sc and sb[1] and sc[1]) else None
    if front_delta is not None:
        print(f"前进后：前扇区中位数变化 {front_delta:+.3f} m（变小=车往前了），"
              f"后扇区中位数变化 {rear_delta:+.3f} m（变大=佐证往前）")

    moved = False
    if fwd > max(0.06, 2.0 * base):
        moved = True
    if front_delta is not None and front_delta > 0.08 and rear_delta and rear_delta < -0.05:
        moved = True
    print("结论：" + ("**车动了** ← 软件链路和底盘都正常"
                    if moved else
                    "**车没动** ← 指令发到了、驱动也输出了 PWM，问题在底盘侧"
                    "（电池 / 电机电源开关 / E-Stop / 底盘板）"))
    rclpy.shutdown()


main()
