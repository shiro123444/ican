#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阿克曼模型 + 纯追踪控制核心（纯 Python，不依赖 ROS）。

为什么单独一份：
  * `/car_cmd_vel.angular.z` 在这台车上是**归一化转向指令**（驱动
    `servo_pwm = 1500 + angular.z * 1300`），不是 yaw rate。
  * 所以模型必须写成 `κ = K · steer`，控制器输出 `steer = κ_des / K`。
  * 车不能原地转：`v=0` 时打舵不会改变 yaw；所有转弯都靠前进弧线。

约定：
  * steer 单位 = `/car_cmd_vel.angular.z`，范围 ±steer_cmd_max（默认 1.47，增益 280）
  * κ 单位 = 1/m，K 单位 = (1/m) / steer
  * x/y/yaw 用 map 坐标系，yaw 逆时针为正
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PARAMS = os.path.join(HERE, "car_params.json")

PARAM_DEFAULTS = {
    "wheelbase_m": 0.26,
    "steer_cmd_max": 1.47,
    "steer_sign": 1,
    "steer_angle_max_deg": 22.0,
    "steer_angle_design_deg": 18.0,
    "curvature_per_cmd": 0.8501300267736952,
    "curvature_per_cmd_estimate": 1.0571068179883747,
    "max_curvature": 1.249691139357332,
    "min_radius_m": 0.8001977196655659,
    "max_lateral_accel": 0.40,
    "max_decel": 0.50,
    "v_cruise": 0.52,
    "v_max": 0.55,
    "v_min": 0.45,
    "lookahead_min_m": 0.50,
    "lookahead_max_m": 0.80,
    "lookahead_k_s": 0.8,
    "alpha_deadband_deg": 6.0,
    "steer_gain": 1.0,
    "steer_rate_max": 2.5,
    "brake_enable": True,
    "brake_v": 0.8,
    "brake_sec": 0.25,
    "brake_min_v": 0.05,
    "steer_latency_s": 0.10,
    "speed_latency_s": 0.12,
    "cmd_latency_s": 0.10,
    "goal_tol_m": 0.15,
    "clearance_threshold_m": 0.30,
    "body_front_m": 0.31,
    "body_rear_m": 0.21,
    "body_left_m": 0.19,
    "body_right_m": 0.19,
}


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def load_params(path=None, overrides=None):
    """读 car_params.json，缺省字段用 PARAM_DEFAULTS 补齐。"""
    p = dict(PARAM_DEFAULTS)
    src = path or DEFAULT_PARAMS
    if src and os.path.isfile(src):
        with open(src, "r", encoding="utf-8") as fh:
            obj = json.load(fh)
        for k, v in obj.items():
            if not k.startswith("_"):
                p[k] = v
    if overrides:
        for k, v in overrides.items():
            if v is not None:
                p[k] = v
    # 一致性：K 和最大曲率至少有一个能对上；显式给了 K 就以 K 为准。
    if p.get("curvature_per_cmd", 0) <= 0:
        raise ValueError("curvature_per_cmd 必须 > 0")
    if p.get("wheelbase_m", 0) <= 0:
        raise ValueError("wheelbase_m 必须 > 0")
    if p.get("steer_cmd_max", 0) <= 0:
        raise ValueError("steer_cmd_max 必须 > 0")
    if "max_curvature" not in p or not p["max_curvature"]:
        p["max_curvature"] = p["curvature_per_cmd"] * p["steer_cmd_max"]
    return p


def rmin_from_delta(wheelbase_m, delta_deg):
    return float(wheelbase_m) / math.tan(math.radians(float(delta_deg)))


def k_from_delta(wheelbase_m, delta_deg, steer_cmd_max=1.47):
    """满舵角 δmax 对应的 K = tan(δmax) / (L · steer_cmd_max)。"""
    return math.tan(math.radians(float(delta_deg))) / (
        float(wheelbase_m) * float(steer_cmd_max))


def asymmetric_steer_limits(steer_cmd_max, neutral_servo_pwm=1500.0, driver_scale=280.0,
                            steer_sign=1, pwm_min=1100.0, pwm_max=1900.0,
                            rel_max_pwm=400.0):
    """根据 neutral_servo_pwm 与驱动增益计算非对称舵量上限 (s_pos, s_neg)。

    保护物理机械边界 [pwm_min, pwm_max] 与相对中位行程 rel_max_pwm，
    同时按 steer_sign 映射回 angular.z 的正向/负向上限。
    """
    smax = abs(float(steer_cmd_max))
    u0 = float(neutral_servo_pwm)
    scale = float(driver_scale)
    if not (math.isfinite(u0) and math.isfinite(scale) and scale > 0):
        return smax, smax
    left_pwm = max(0.0, min(float(rel_max_pwm), float(pwm_max) - u0))
    right_pwm = max(0.0, min(float(rel_max_pwm), u0 - float(pwm_min)))
    left_cmd = min(smax, left_pwm / scale)
    right_cmd = min(smax, right_pwm / scale)
    if float(steer_sign) >= 0:
        return left_cmd, right_cmd
    return right_cmd, left_cmd


def delta_from_kappa(wheelbase_m, kappa):
    return math.degrees(math.atan(float(wheelbase_m) * float(kappa)))


def load_route_csv(path):
    """读 x,y[,qz,qw] CSV，返回 [(x,y), ...]。忽略注释/空行。"""
    pts = []
    with open(path, "r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split(",")
            if len(parts) < 2:
                continue
            try:
                x, y = float(parts[0]), float(parts[1])
            except ValueError:
                continue
            if math.isfinite(x) and math.isfinite(y):
                pts.append((x, y))
    return pts


def route_rows(pts):
    """和 export_csv.rows_of 一致：yaw 指向下一个点，末点沿用上一段。"""
    out = []
    n = len(pts)
    for i, (x, y) in enumerate(pts):
        if n == 1:
            yaw = 0.0
        elif i == n - 1:
            px, py = pts[i - 1]
            yaw = math.atan2(y - py, x - px)
        else:
            nx, ny = pts[i + 1]
            yaw = math.atan2(ny - y, nx - x)
        out.append((x, y, math.sin(yaw / 2.0), math.cos(yaw / 2.0)))
    return out


def save_route_csv(path, pts):
    rows = route_rows(pts)
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="") as fh:
        for x, y, qz, qw in rows:
            fh.write("%.4f,%.4f,%.6f,%.6f\n" % (x, y, qz, qw))
    return path


class Route(object):
    """折线路线：累计里程、点查询、局部投影。"""

    def __init__(self, pts, min_seg=1e-6):
        clean = []
        for x, y in pts:
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            if clean and math.hypot(x - clean[-1][0], y - clean[-1][1]) < min_seg:
                continue
            clean.append((float(x), float(y)))
        if len(clean) < 2:
            raise ValueError("路线至少需要 2 个不重合点")
        self.pts = clean
        self.n = len(clean)
        self.nseg = self.n - 1
        self.seg_len = []
        self.prefix = [0.0]
        self.heading = []
        for i in range(self.nseg):
            ax, ay = clean[i]
            bx, by = clean[i + 1]
            L = math.hypot(bx - ax, by - ay)
            self.seg_len.append(L)
            self.prefix.append(self.prefix[-1] + L)
            self.heading.append(math.atan2(by - ay, bx - ax))
        self.total = self.prefix[-1]

    def point_at(self, s):
        s = clamp(float(s), 0.0, self.total)
        # 二分找段
        lo, hi = 0, self.nseg - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self.prefix[mid] <= s:
                lo = mid
            else:
                hi = mid - 1
        i = lo
        L = self.seg_len[i]
        t = 0.0 if L < 1e-12 else (s - self.prefix[i]) / L
        ax, ay = self.pts[i]
        bx, by = self.pts[i + 1]
        return (ax + (bx - ax) * t, ay + (by - ay) * t)

    def heading_at(self, s):
        s = clamp(float(s), 0.0, self.total)
        i = 0
        for k in range(self.nseg):
            if self.prefix[k] <= s <= self.prefix[k + 1]:
                i = k
                break
        return self.heading[i]

    def project(self, x, y, seg_hint=0, s_hint=None, window=4):
        """局部投影。返回 (s, seg, off)。

        window 只往前找几段，避免这条路线 wp3→4 / wp20→21 只差 2 cm
        时全局最近点跳到后半程。s_hint 给上一帧里程，轻微回退允许 10 cm。
        """
        seg_hint = int(clamp(int(seg_hint), 0, self.nseg - 1))
        lo = max(0, seg_hint - 1)
        hi = min(self.nseg - 1, seg_hint + int(window))
        cands = []
        for i in range(lo, hi + 1):
            ax, ay = self.pts[i]
            bx, by = self.pts[i + 1]
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy
            if L2 < 1e-12:
                continue
            t = clamp(((x - ax) * dx + (y - ay) * dy) / L2, 0.0, 1.0)
            px, py = ax + t * dx, ay + t * dy
            d = math.hypot(x - px, y - py)
            s = self.prefix[i] + t * self.seg_len[i]
            cands.append((s, i, d))
        if not cands:
            return 0.0, 0, float("inf")
        if s_hint is not None:
            fwd = [c for c in cands if c[0] >= float(s_hint) - 0.10]
            pool = fwd if fwd else cands
        else:
            pool = cands
        s, i, d = min(pool, key=lambda c: c[2])
        return s, i, d

    def nearest(self, x, y):
        """全局最近距离，只给离线指标用；控制不要用这个。"""
        best = (1e18, 0, 0.0)
        for i in range(self.nseg):
            ax, ay = self.pts[i]
            bx, by = self.pts[i + 1]
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy
            if L2 < 1e-12:
                continue
            t = clamp(((x - ax) * dx + (y - ay) * dy) / L2, 0.0, 1.0)
            px, py = ax + t * dx, ay + t * dy
            d = math.hypot(x - px, y - py)
            if d < best[0]:
                best = (d, i, self.prefix[i] + t * self.seg_len[i])
        return best

    def xte(self, x, y):
        return self.nearest(x, y)[0]


def lookahead_for_speed(params, v_actual):
    lo = float(params["lookahead_min_m"])
    hi = float(params["lookahead_max_m"])
    k = float(params["lookahead_k_s"])
    # 起步时 v_actual=0，给一点基准速度，避免前视太短、舵角过猛
    v_ref = max(float(v_actual), 0.5 * float(params["v_cruise"]))
    return clamp(lo + k * v_ref, lo, hi)


def follow_step(route, x, y, yaw, s_hint=0.0, seg_hint=0, params=None,
                v_cruise=None, v_max=None, v_min=None, kappa_max=None,
                look=None, goal_tol=None, prev_steer=0.0, v_actual=0.0,
                dt=0.05, stop_margin=0.10):
    """一步纯追踪，返回 dict（节点和离线仿真共用）。

    输出字段：
      v       m/s，给 /car_cmd_vel.linear.x
      steer   归一化转向，给 /car_cmd_vel.angular.z
      kappa   实际请求曲率 K·steer，1/m
      done    是否到终点
    """
    p = params or load_params()
    K = float(p["curvature_per_cmd"])
    steer_max = float(p["steer_cmd_max"])
    steer_sign = 1.0 if float(p.get("steer_sign", 1)) >= 0 else -1.0
    K_eff = K * steer_sign
    if kappa_max is None:
        kappa_max = float(p.get("max_curvature") or (K * steer_max))
    kappa_max = abs(float(kappa_max))
    v_cruise = float(p["v_cruise"] if v_cruise is None else v_cruise)
    v_max = float(p["v_max"] if v_max is None else v_max)
    v_min = float(p["v_min"] if v_min is None else v_min)
    v_cruise = min(v_cruise, v_max)
    v_min = min(v_min, v_cruise)
    goal_tol = float(p["goal_tol_m"] if goal_tol is None else goal_tol)

    s, seg, off = route.project(x, y, seg_hint=seg_hint,
                                s_hint=s_hint, window=4)
    out = {"done": False, "s": s, "seg": seg, "off": off, "v": 0.0,
           "steer": 0.0, "kappa": 0.0, "alpha": 0.0, "Ld": 0.0,
           "carrot": (x, y), "remain": max(0.0, route.total - s),
           "reason": ""}

    if route.total - s <= goal_tol or math.hypot(
            x - route.pts[-1][0], y - route.pts[-1][1]) <= goal_tol * 0.8:
        out.update({"done": True, "reason": "goal"})
        return out

    if look is None:
        look = lookahead_for_speed(p, v_actual)
    look = clamp(float(look), 0.10, max(0.10, route.total))
    cs = min(s + look, route.total)
    cx, cy = route.point_at(cs)
    dx, dy = cx - x, cy - y
    Ld = math.hypot(dx, dy)
    out["carrot"] = (cx, cy)
    out["Ld"] = Ld
    if Ld < 1e-6:
        return out

    alpha = wrap(math.atan2(dy, dx) - yaw)
    out["alpha"] = alpha
    # 目标在正后方：这车不能原地转。控制层只在短时间内允许，节点会把它当异常停车。
    if abs(alpha) > 2.00:
        out["reason"] = "carrot_behind"
        return out

    kappa_des = 2.0 * math.sin(alpha) / max(Ld, 0.10)
    # 直线上小幅航向差不要来回修：车有 0.3–0.4 s 的横摆滞后，
    # 小误差过度修正会变成左右摆。横向偏差大时仍然修。
    dead = math.radians(abs(float(p.get("alpha_deadband_deg", 0.0))))
    if dead > 0.0 and abs(alpha) < dead and off < 0.15:
        kappa_des = 0.0
    kappa_des = clamp(kappa_des, -kappa_max, kappa_max)
    gain = float(p.get("steer_gain", 1.0))
    s_pos = abs(float(p.get("steer_cmd_max_pos", steer_max)))
    s_neg = abs(float(p.get("steer_cmd_max_neg", steer_max)))
    steer_target = clamp(kappa_des * gain / K_eff, -s_neg, s_pos)

    # 转向速率限幅（保护舵机，也避免仿真里瞬间满舵）
    max_d = abs(float(p["steer_rate_max"])) * max(float(dt), 1e-6)
    steer = clamp(steer_target, prev_steer - max_d, prev_steer + max_d)
    steer = clamp(steer, -s_neg, s_pos)
    kappa = clamp(K_eff * steer, -kappa_max, kappa_max)

    remain = max(0.0, route.total - s)
    v_curve = v_max if abs(kappa) < 1e-6 else math.sqrt(
        abs(float(p["max_lateral_accel"])) / abs(kappa))
    v_end = math.sqrt(2.0 * abs(float(p["max_decel"])) *
                      max(0.0, remain - float(stop_margin)))
    v_alpha = v_cruise * max(0.45, math.cos(min(abs(alpha), 1.25)))
    v_target = min(v_cruise, v_max, v_curve, v_end, v_alpha)
    if v_target < v_min:
        v = v_min          # 低速下限：避免车停在原地“干打舵”
    else:
        v = v_target
    v = clamp(v, 0.0, v_max)

    out.update({"v": v, "steer": steer, "kappa": kappa})
    return out
