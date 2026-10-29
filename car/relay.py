#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Nav2 转发器：/cmd_vel → /car_cmd_vel，并按左右机械差异做转向补偿。

nav2 的控制器发的是 /cmd_vel，车底盘听的是 /car_cmd_vel。
这里只改 `angular.z`（转向），`linear.x` 原样转发。

补偿参数在 `nav_steer_comp.json`：
  enabled / left_pwm_per_rad_s / right_pwm_per_rad_s /
  left_max_pwm / right_max_pwm / center_offset_pwm
文件改了会自动重载（约 0.5 s 内），不用重启 nav。

默认 `enabled=false`，行为和旧 relay 完全一样；配置坏了也原样透传。
"""
import argparse
import json
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

try:
    import nav_steer_comp as NSC
except Exception:  # pragma: no cover - 没部署 .py 时退化为纯转发
    NSC = None


def _here():
    return os.path.dirname(os.path.abspath(__file__))


def _read_scale_from_tuning(default=1300.0):
    """没传 --scale 时，从 tuning.json 读（和驱动启动时同一个文件）。"""
    p = os.path.join(_here(), "src", "racecar", "config", "tuning.json")
    try:
        with open(p, "r", encoding="utf-8") as f:
            return float(json.load(f).get("navigation_steering_scale", default))
    except Exception:  # noqa: BLE001
        return float(default)


class Relay(Node):
    def __init__(self, scale=None, comp_path=None):
        super().__init__("cmd_vel_relay_test")
        self.pub = self.create_publisher(Twist, "/car_cmd_vel", 10)
        self.create_subscription(Twist, "/cmd_vel", self.cb, 10)

        try:
            self.scale = float(scale) if scale is not None else _read_scale_from_tuning()
        except (TypeError, ValueError):
            self.scale = None
        if self.scale is not None and self.scale <= 0:
            self.scale = None

        self.comp_path = comp_path or os.path.join(_here(), "nav_steer_comp.json")
        self.comp = dict(NSC.DEFAULTS) if NSC else None
        self.comp_err = None
        self.comp_mtime = self._mtime()
        self.last_check = 0.0
        self._reload(initial=True)

        self.get_logger().info(
            "relay /cmd_vel -> /car_cmd_vel | comp=%s | scale=%s"
            % (self.comp_path, ("%.1f" % self.scale) if self.scale else "未知"))
        self._log_comp()

    def _mtime(self):
        try:
            return os.stat(self.comp_path).st_mtime
        except OSError:
            return None

    def _reload(self, initial=False):
        if NSC is None:
            self.comp, self.comp_err = None, "nav_steer_comp.py 未部署"
        else:
            self.comp, self.comp_err = NSC.load_config(self.comp_path)
        if not initial:
            self._log_comp()

    def _log_comp(self):
        if NSC is None:
            self.get_logger().warn("[navcomp] nav_steer_comp.py 未部署，原样透传")
            return
        if self.comp_err:
            self.get_logger().warn("[navcomp] %s（按默认关闭处理）" % self.comp_err)
        if not self.scale:
            self.get_logger().warn("[navcomp] scale 未知，原样透传")
            return
        self.get_logger().info("[navcomp] " + NSC.describe(self.scale, self.comp))

    def _check_reload(self):
        now = time.monotonic()
        if now - self.last_check < 0.5:
            return
        self.last_check = now
        mt = self._mtime()
        if mt == self.comp_mtime:
            return
        self.comp_mtime = mt
        self._reload()

    def cb(self, m):
        self._check_reload()
        out = Twist()
        out.linear.x = m.linear.x
        out.linear.y = m.linear.y
        out.linear.z = m.linear.z
        out.angular.x = m.angular.x
        out.angular.y = m.angular.y
        if NSC is None:
            out.angular.z = m.angular.z
        else:
            out.angular.z = NSC.apply(m.angular.z, self.scale, self.comp)
        self.pub.publish(out)


def main():
    ap = argparse.ArgumentParser(description="Nav2 /cmd_vel -> /car_cmd_vel relay")
    ap.add_argument("--scale", type=float, default=None,
                    help="驱动的 navigation_steering_scale；默认从 tuning.json 读")
    ap.add_argument("--comp", default=None,
                    help="nav_steer_comp.json 路径；默认与本脚本同目录")
    args = ap.parse_args()

    rclpy.init()
    n = Relay(scale=args.scale, comp_path=args.comp)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001 - 被 SIGTERM 打断时可能已 shutdown
            pass


if __name__ == "__main__":
    main()
