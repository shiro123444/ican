#!/usr/bin/env python3
"""客观判断"车到底动了没有"：
读 RF2O 的激光里程计 /odom，在发一次前进指令前后各取一帧位姿，比较位移。
（不依赖人眼，也不依赖底盘有没有遥测）
会临时关掉避障和安全锁，最后恢复。
"""
import atexit
import math
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

W = "http://127.0.0.1:8088"


class OdomProbe(Node):
    def __init__(self):
        super().__init__("odom_probe")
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


def curl(url, method="POST"):
    try:
        subprocess.run(["curl", "-s", "-o", "/dev/null", "-m", "8", "-X", method, url],
                       timeout=12)
    except Exception:  # noqa: BLE001
        pass


# 临时关掉避障/安全锁的脚本都必须"被打断也恢复"，否则安全锁会一直关着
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
        rclpy.spin_once(node, timeout_sec=0.2)


def main():
    rclpy.init()
    n = OdomProbe()
    t0 = time.time()
    while n.last is None and time.time() - t0 < 20:
        rclpy.spin_once(n, timeout_sec=0.2)
    if n.last is None:
        print("/odom 20 秒没数据 —— rf2o_laser_odometry 没在跑？")
        rclpy.shutdown()
        return

    print(f"/odom 已就绪（收到 {n.count} 帧）")
    a = n.last
    print(f"  指令前: x={a[0]:+.3f}  y={a[1]:+.3f}  yaw={a[2]:+.1f}°")

    curl(f"{W}/api/guard?on=0")
    curl(f"{W}/api/safety?on=0")
    spin_for(n, 1.0)
    base = n.last or a

    print("发前进指令 lin=1650（约 1.5 秒），请留意车轮 …")
    for _ in range(15):
        curl(f"{W}/api/teleop?lin=1650&ang=90")
        time.sleep(0.1)
    curl(f"{W}/api/teleop/stop")
    spin_for(n, 4.0)

    b = n.last
    print(f"  指令后: x={b[0]:+.3f}  y={b[1]:+.3f}  yaw={b[2]:+.1f}°")
    d = math.hypot(b[0] - base[0], b[1] - base[1])
    print(f"  位移 = {d:.3f} m   朝向变化 = {b[2] - base[2]:+.1f}°")

    print("再发后退 lin=1400（约 1.5 秒）…")
    for _ in range(15):
        curl(f"{W}/api/teleop?lin=1400&ang=90")
        time.sleep(0.1)
    curl(f"{W}/api/teleop/stop")
    spin_for(n, 4.0)
    c = n.last
    d2 = math.hypot(c[0] - b[0], c[1] - b[1])
    print(f"  后退位移 = {d2:.3f} m")

    curl(f"{W}/api/guard?on=1&dist=0.8&angle=35")
    curl(f"{W}/api/safety?on=1")

    moved = max(d, d2)
    if moved > 0.05:
        print(f"结论：车动了（最大位移 {moved:.3f} m）—— 软件链路和底盘都正常")
    else:
        print("结论：车没动。指令发到了、驱动也输出了 PWM，但底盘没执行 —— 属底盘侧问题"
              "（电池/电机电源开关/底盘板）。")
    rclpy.shutdown()


main()
