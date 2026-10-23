#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""静态打舵标定：`linear.x` 恒为 0，只发 `angular.z` 看前轮。

用途：
  * 确认正 `angular.z` 让前轮朝左还是朝右 → `car_params.json` 的 `steer_sign`
  * 量左右满舵角 `δmax` → 算 `K = tan(δmax)/(L·0.77)`
  * 看舵机响应/回中是否正常

安全：
  * 全程 `linear.x=0`，车不会平移；但底盘中位可能有偏差，车仍可能轻微动。
  * 发之前必须停掉 `waypoint_follower.py` / `path_follower.py` / `go.py` / nav2，
    否则它们会同时往 `/car_cmd_vel` 发速度。
  * 场地清空，手放物理急停。

用法：
  python3 steer_probe.py                          # +0.77，2 s
  python3 steer_probe.py --values=-0.77           # 反方向
  python3 steer_probe.py --values=0.30,0.55,0.77  # 阶梯，每档之间回中
  python3 steer_probe.py --values=0.77 --no-wait  # 不倒数，直接打
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--values", default="0.77",
                    help="逗号分隔的 angular.z，例如 0.30,0.55,0.77（负号=反向）")
    ap.add_argument("--seconds", type=float, default=2.0, help="每档保持秒数")
    ap.add_argument("--settle", type=float, default=0.8, help="每档之后回中秒数")
    ap.add_argument("--wait", type=float, default=3.0, help="每档之前倒数秒数")
    ap.add_argument("--no-wait", action="store_true", help="不倒数")
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--limit", type=float, default=0.85,
                    help="|angular.z| 上限（默认 0.85，正常满舵 0.77）")
    args = ap.parse_args()

    try:
        values = [float(v) for v in args.values.split(",") if v.strip()]
    except ValueError:
        raise SystemExit("--values 要写成逗号分隔的数字，例如 0.30,0.55,0.77")
    if not values:
        raise SystemExit("--values 是空的")
    for v in values:
        if abs(v) > args.limit + 1e-9:
            raise SystemExit("|%.2f| 超过 --limit %.2f，拒绝发送" % (v, args.limit))
    rate = max(5.0, min(50.0, args.rate))

    rclpy.init()
    node = rclpy.create_node("steer_probe")
    pub = node.create_publisher(Twist, "/car_cmd_vel", 10)

    def send(steer, seconds):
        t0 = time.time()
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = float(steer)
        while time.time() - t0 < seconds:
            pub.publish(msg)
            time.sleep(1.0 / rate)

    try:
        # 等订阅者（底盘驱动）出现，避免“发了没人收”。DDS 发现可能要几秒。
        t0 = time.time()
        while time.time() - t0 < 5.0 and node.count_subscribers("/car_cmd_vel") < 1:
            time.sleep(0.1)
        if node.count_subscribers("/car_cmd_vel") < 1:
            print("没有 /car_cmd_vel 订阅者 —— 先起底盘（car.sh）再试", flush=True)
            return 2

        print("静态打舵：linear.x 恒为 0；手放急停。", flush=True)
        send(0.0, 0.4)
        for i, v in enumerate(values, 1):
            print("\n[%d/%d] 即将发 angular.z=%+.2f（保持 %.1f s）"
                  % (i, len(values), v, args.seconds), flush=True)
            if not args.no_wait:
                left = args.wait
                while left > 0:
                    print("  %.0f…" % math.ceil(left), flush=True)
                    time.sleep(min(1.0, left))
                    left -= 1.0
            print("  → 发！看前轮朝哪边、量角度", flush=True)
            send(v, args.seconds)
            send(0.0, args.settle)
            print("  ← 已回中", flush=True)
        print("\n完成。全程 linear.x=0。", flush=True)
        return 0
    finally:
        try:
            for _ in range(10):
                send(0.0, 0.05)
        except Exception:  # noqa: BLE001
            pass
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    raise SystemExit(main())
