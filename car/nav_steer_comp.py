#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Nav2 单边转向补偿（纯函数，无 ROS 依赖）。

背景：车体左右舵机/连杆不对称，实测同样 PWM 偏移右转横摆比左转大约 40%
（左 306 PWM/(rad/s)，右 215）。Nav2 用的是对称增益
`servo_pwm = neutral + angular.z * navigation_steering_scale`，
所以右转会过冲、左转偏软。这里在 `/cmd_vel -> /car_cmd_vel` 之间把 z
换成“PWM 偏移”，按左右各自比例/上限再换回 z。

单位：
  z                    Nav2 的 angular.z（正 = 左转）
  scale                驱动的 navigation_steering_scale（PWM / (rad/s)）
  *_pwm_per_rad_s      实测的 PWM / (rad/s)
  *_max_pwm            相对中位 1500 的最大 PWM 偏移（正数）

公式：
  delta = z * side_gain + center_offset
  delta = clamp(delta, -right_max, +left_max)
  z_out = delta / scale

默认 enabled=False，原样透传；配置损坏时也按默认（关闭）处理。
"""
import json
import math
import os
import time

DEFAULTS = {
    "enabled": False,
    "left_pwm_per_rad_s": 306.0,
    "right_pwm_per_rad_s": 215.0,
    "left_max_pwm": 400.0,
    "right_max_pwm": 300.0,
    "center_offset_pwm": 0.0,
}


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _flag(v, default=False):
    if isinstance(v, bool):
        return v
    if isinstance(v, (int, float)):
        return bool(v)
    if isinstance(v, str):
        return v.strip().lower() in ("1", "true", "on", "yes", "y")
    return bool(default)


def normalize(raw):
    """校验并补齐配置；非法值抛 ValueError（Web POST 直接返回 400）。"""
    if not isinstance(raw, dict):
        raise ValueError("配置必须是 JSON 对象")

    def num(key, lo, hi, default):
        try:
            v = float(raw.get(key, default))
        except (TypeError, ValueError):
            raise ValueError("%s 不是数字" % key)
        if not math.isfinite(v):
            raise ValueError("%s 不是有限数字" % key)
        if not (lo <= v <= hi):
            raise ValueError("%s 超出范围 %g..%g（当前 %g）" % (key, lo, hi, v))
        return round(v, 3)

    return {
        "enabled": _flag(raw.get("enabled"), False),
        # 实测 306 / 215；给一个宽一点的合法范围，方便以后重标定
        "left_pwm_per_rad_s": num("left_pwm_per_rad_s", 10.0, 3000.0, 306.0),
        "right_pwm_per_rad_s": num("right_pwm_per_rad_s", 10.0, 3000.0, 215.0),
        # 机械量程 1089..1911 → 相对 1500 最大约 411 PWM
        "left_max_pwm": num("left_max_pwm", 10.0, 410.0, 400.0),
        "right_max_pwm": num("right_max_pwm", 10.0, 410.0, 300.0),
        "center_offset_pwm": num("center_offset_pwm", -100.0, 100.0, 0.0),
        "updated_at": str(raw.get("updated_at") or ""),
    }


def load_config(path):
    """读配置。返回 (cfg, error)。

    - 文件不存在：默认配置（关闭），error=None
    - 读/解析/校验失败：默认配置（关闭），error=说明
    这样 relay 永远不会因为配置文件坏了而乱打方向。
    """
    cfg = dict(DEFAULTS)
    cfg["updated_at"] = ""
    try:
        with open(path, "r", encoding="utf-8") as f:
            raw = json.load(f)
    except FileNotFoundError:
        return cfg, None
    except Exception as exc:  # noqa: BLE001
        return cfg, "读取失败：%s" % exc
    try:
        return normalize(raw), None
    except Exception as exc:  # noqa: BLE001
        return cfg, "配置无效：%s" % exc


def save_config(path, raw):
    """校验后原子写入（tmp + os.replace），relay 不会读到半截 JSON。"""
    cfg = normalize(raw)
    cfg["updated_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)
        f.write("\n")
    os.replace(tmp, path)
    return cfg


def apply(z, scale, cfg):
    """把 Nav2 的 angular.z 换成补偿后的 angular.z。

    - cfg.enabled=False / scale 非法 / z 非有限值 → 原样返回（z 非有限时回 0）
    - 正 z = 左转，用 left_pwm_per_rad_s；负 z = 右转，用 right_pwm_per_rad_s
    """
    try:
        z = float(z)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(z):
        return 0.0
    if not cfg or not cfg.get("enabled"):
        return z
    try:
        scale = float(scale)
    except (TypeError, ValueError):
        return z
    if not math.isfinite(scale) or scale <= 0:
        return z

    gain = float(cfg["left_pwm_per_rad_s"] if z >= 0 else cfg["right_pwm_per_rad_s"])
    delta = z * gain + float(cfg.get("center_offset_pwm", 0.0))
    delta = _clamp(delta, -float(cfg["right_max_pwm"]), float(cfg["left_max_pwm"]))
    return delta / scale


def describe(scale, cfg):
    """给日志看的摘要。"""
    if not cfg or not cfg.get("enabled"):
        return "关闭（原样透传）"
    try:
        scale = float(scale)
    except (TypeError, ValueError):
        scale = 0.0

    def pwm(z):
        try:
            return 1500.0 + apply(z, scale, cfg) * scale
        except Exception:  # noqa: BLE001
            return float("nan")

    return (
        "启用 左=%.0f 右=%.0f PWM/(rad/s) 上限=+%.0f/-%.0f 中位偏置=%+.0f "
        "scale=%.1f | z=+1→PWM %.0f  z=-1→PWM %.0f"
        % (cfg["left_pwm_per_rad_s"], cfg["right_pwm_per_rad_s"],
           cfg["left_max_pwm"], cfg["right_max_pwm"],
           cfg.get("center_offset_pwm", 0.0), scale, pwm(1.0), pwm(-1.0))
    )


__all__ = ["DEFAULTS", "normalize", "load_config", "save_config", "apply", "describe"]
