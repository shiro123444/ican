#!/usr/bin/env python3
"""客观量"前进跑不跑偏"：用 /odom（RF2O 激光里程计）量一次前进、一次后退的航向变化。

为什么要它：靠眼睛看"偏不偏"很容易吵；用里程计算「每走 1 米偏多少度」才可比较，
调「直行微调」时一次调 0.5°，多跑几次看 °/m 是不是在往 0 收。

安全：
  · 开始前先看正前方距离，< 2.5 m 直接拒绝跑（怕一冲撞墙）；
  · 会临时关掉避障 + 安全锁，**结束或中途被打断都会恢复**；
  · 默认只跑 1.5 秒一趟，前进/后退各一趟。

用法：
  python3 drift_probe.py            # 默认各 1.5 秒
  python3 drift_probe.py 2.0        # 各 2 秒（场地要更大）
  python3 drift_probe.py 1.5 1560 1440   # 自定义前进/后退 PWM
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
from nav_msgs.msg import Odometry

W = "http://127.0.0.1:8088"


def api(path, method="GET"):
    try:
        req = urllib.request.Request(W + path, method=method)
        with urllib.request.urlopen(req, timeout=8) as r:
            return json.loads(r.read().decode())
    except Exception:  # noqa: BLE001
        return {}


def _restore():
    api("/api/teleop/stop", "POST")
    api("/api/guard?on=1&dist=0.8&angle=35", "POST")
    api("/api/safety?on=1", "POST")


atexit.register(_restore)


def _on_term(signum, frame):  # noqa: ARG001
    raise SystemExit(0)


for _sig in ("SIGTERM", "SIGINT", "SIGHUP"):
    try:
        signal.signal(getattr(signal, _sig), _on_term)
    except Exception:  # noqa: BLE001
        pass


class Odom(Node):
    def __init__(self):
        super().__init__("drift_probe")
        self.last = None
        self.count = 0
        self.create_subscription(Odometry, "/odom", self.cb, 10)

    def cb(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        self.last = (p.x, p.y, yaw)
        self.count += 1


def spin_for(node, sec):
    t = time.time()
    while time.time() - t < sec:
        rclpy.spin_once(node, timeout_sec=0.1)


def run(node, pwm, sec):
    """发一段恒定 PWM，返回 (位移 m, 航向变化 °)。"""
    a = node.last
    for _ in range(int(sec / 0.1)):
        api(f"/api/teleop?lin={pwm}&ang=90", "POST")
        time.sleep(0.1)
    api("/api/teleop/stop", "POST")
    spin_for(node, 1.2)
    b = node.last
    if not a or not b:
        return None, None
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    return d, b[2] - a[2]


def main():
    sec = float(sys.argv[1]) if len(sys.argv) > 1 else 1.5
    fwd = int(sys.argv[2]) if len(sys.argv) > 2 else 1560
    rev = int(sys.argv[3]) if len(sys.argv) > 3 else 1440

    st = api("/api/status")
    g = st.get("guard") or {}
    front = g.get("front")
    print(f"当前正前方最近 {front} m（阈值 {g.get('dist')} m）")
    if front is None or front < 2.5:
        print("前方不足 2.5 m —— 拒绝跑（先把车挪到开阔处；这一冲会走 1~2 米）")
        return
    if not st.get("driver_ready"):
        print("底盘驱动没在跑（driver_ready=false），先启动 car.sh")
        return

    rclpy.init()
    n = Odom()
    t0 = time.time()
    while time.time() - t0 < 12 and n.count < 20:
        rclpy.spin_once(n, timeout_sec=0.2)
    if n.count < 20:
        print(f"/odom 没数据（收到 {n.count} 帧）—— rf2o_laser_odometry 没在跑？")
        rclpy.shutdown()
        return
    print(f"/odom 就绪（{n.count} 帧）。临时关避障+安全锁，各跑 {sec} 秒…")
    api("/api/guard?on=0", "POST")
    api("/api/safety?on=0", "POST")
    spin_for(n, 0.6)

    df, yf = run(n, fwd, sec)
    spin_for(n, 0.8)
    dr, yr = run(n, rev, sec)

    rows = []
    if df is not None and df > 0.02:
        rows.append(("前进", fwd, df, yf))
    if dr is not None and dr > 0.02:
        rows.append(("后退", rev, dr, yr))

    print()
    print("  方向   指令PWM   位移(m)   航向变化(°)   每米偏(°/m)   判读")
    for name, pwm, d, y in rows:
        per = y / d if d else 0.0
        verdict = "直" if abs(per) < 3 else ("偏左" if per > 0 else "偏右")
        print(f"  {name}   {pwm:>6}   {d:8.3f}   {y:+10.1f}   {per:+10.1f}   {verdict}")
    if not rows:
        print("  两趟位移都太小（<2cm）—— 车可能没动：检查电机开关/电池/避障")
    else:
        print()
        print("  参考：°/m 越接近 0 越直。前进偏左就 +直行微调，偏右就 −，一次 0.5°。")
        print("  用法：curl -X POST 'http://127.0.0.1:8088/api/trim?deg=0.5'（或在遥控页滑条调）")
        print("  注意：这里用的是激光里程计，短距离(1~2m)本身有误差，看趋势别看绝对值。")
    rclpy.shutdown()


main()
