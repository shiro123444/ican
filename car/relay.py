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

try:
    import motion_math as MM
except Exception:  # pragma: no cover
    MM = None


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
    def __init__(self, scale=None, comp_path=None, trim_path=None, neutral_pwm=None):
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
        self.trim_path = trim_path or os.path.join(_here(), "steer_trim.json")
        self._explicit_neutral = float(neutral_pwm) if neutral_pwm is not None else None
        self.neutral_pwm = self._explicit_neutral if self._explicit_neutral is not None else 1500.0
        self.trim_err = None
        self.trim_mtime = self._mtime_of(self.trim_path)
        self.comp = dict(NSC.DEFAULTS) if NSC else None
        self.comp_err = None
        self.comp_mtime = self._mtime()
        self.last_check = 0.0
        self._reload_trim()
        self._reload(initial=True)

        self.get_logger().info(
            "relay /cmd_vel -> /car_cmd_vel | comp=%s | trim=%s (u0=%.0f) | scale=%s"
            % (self.comp_path, self.trim_path, self.neutral_pwm,
               ("%.1f" % self.scale) if self.scale else "未知"))
        self._log_comp()

    @staticmethod
    def _mtime_of(path):
        try:
            return os.stat(path).st_mtime
        except OSError:
            return None

    def _mtime(self):
        return self._mtime_of(self.comp_path)

    def _reload_trim(self):
        if self._explicit_neutral is not None:
            self.neutral_pwm = self._explicit_neutral
            self.trim_err = None
            return
        if MM is not None:
            cfg, err = MM.load_steer_center(self.trim_path)
            self.neutral_pwm = float(cfg["neutral_servo_pwm"])
            self.trim_err = err
        else:
            try:
                with open(self.trim_path, "r", encoding="utf-8") as f:
                    d = json.load(f)
                if "neutral_servo_pwm" in d:
                    self.neutral_pwm = max(1334.0, min(1666.0, float(d["neutral_servo_pwm"])))
                elif "deg" in d:
                    deg = max(-15.0, min(15.0, float(d["deg"])))
                    self.neutral_pwm = max(1334.0, min(1666.0, float(round(1500.0 - deg * 2000.0 / 180.0))))
                else:
                    self.neutral_pwm = 1500.0
                self.trim_err = None
            except FileNotFoundError:
                self.neutral_pwm = 1500.0
                self.trim_err = None
            except Exception as exc:  # noqa: BLE001
                self.neutral_pwm = 1500.0
                self.trim_err = str(exc)

    def _reload(self, initial=False):
        if NSC is None:
            self.comp, self.comp_err = None, "nav_steer_comp.py 未部署"
        else:
            self.comp, self.comp_err = NSC.load_config(self.comp_path)
        if not initial:
            self._log_comp()

    def _log_comp(self):
        if self.trim_err:
            self.get_logger().warn("[navcomp] 读取 steer_trim.json 失败（按 1500 处理）：%s" % self.trim_err)
        if NSC is None:
            self.get_logger().warn("[navcomp] nav_steer_comp.py 未部署，原样透传")
            return
        if self.comp_err:
            self.get_logger().warn("[navcomp] %s（按默认关闭处理）" % self.comp_err)
        if not self.scale:
            self.get_logger().warn("[navcomp] scale 未知，无法执行机械限幅保护，原样透传")
            return
        self.get_logger().info("[navcomp] " + NSC.describe(self.scale, self.comp, neutral_pwm=self.neutral_pwm))

    def _check_reload(self):
        now = time.monotonic()
        if now - self.last_check < 0.5:
            return
        self.last_check = now
        mt = self._mtime()
        tmt = self._mtime_of(self.trim_path)
        if mt == self.comp_mtime and tmt == self.trim_mtime:
            return
        changed = False
        if tmt != self.trim_mtime:
            self.trim_mtime = tmt
            self._reload_trim()
            changed = True
        if mt != self.comp_mtime:
            self.comp_mtime = mt
            self._reload(initial=True)
            changed = True
        if changed:
            self._log_comp()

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
            out.angular.z = NSC.apply(m.angular.z, self.scale, self.comp, neutral_pwm=self.neutral_pwm)
        self.pub.publish(out)


def main():
    ap = argparse.ArgumentParser(description="Nav2 /cmd_vel -> /car_cmd_vel relay")
    ap.add_argument("--scale", type=float, default=None,
                    help="驱动的 navigation_steering_scale；默认从 tuning.json 读")
    ap.add_argument("--comp", default=None,
                    help="nav_steer_comp.json 路径；默认与本脚本同目录")
    ap.add_argument("--trim", default=None,
                    help="steer_trim.json 路径；默认与本脚本同目录")
    ap.add_argument("--neutral", type=float, default=None,
                    help="显式指定 neutral_servo_pwm（不传则读 steer_trim.json）")
    args = ap.parse_args()

    rclpy.init()
    n = Relay(scale=args.scale, comp_path=args.comp, trim_path=args.trim, neutral_pwm=args.neutral)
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
