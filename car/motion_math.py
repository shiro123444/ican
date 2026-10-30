#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""共享运动数学（纯标准库，不 import ROS）。

`racecar_web.py`（网页手动遥控）和 `replayd.py`（常驻回放）共用同一套：

  * 雷达扇区角度 / 最近回波 / 净距统计；
  * 前方（或后方）避障判定；
  * PWM / 舵机角度的安全夹紧。

这样两边的避障不会慢慢分叉：网页上看到的“前方 0.62m 拦下”和
回放服务里真正用的判据是同一个函数算出来的。

坐标约定和 racecar_web 保持一致：
  * 车体角度 0°=车头，逆时针为正，90°=左侧；
  * 雷达角度 = 车体角度 + `yaw_offset`；
  * “净距” = 原始距离 - 该侧安装偏置（不会小于 0）。
"""

import math

# 遥控语义：linear.x 是电机 PWM（1500=停），angular.z 是舵机角度（90=回正）
NEUTRAL_LIN = 1500.0
NEUTRAL_ANG = 90.0

# 出厂驱动限幅
PWM_MIN = 1330.0
PWM_MAX = 1680.0

# 舵机机械量程 PWM 1089..1911 → 角度约 127..53°，留 1° 余量
ANG_MIN = 54.0
ANG_MAX = 126.0

SCAN_MAX_RANGE = 6.0


def finite_float(value, default=0.0):
    """转成有限 float；NaN/inf/字符串都回退到 default。"""
    try:
        out = float(value)
    except (TypeError, ValueError):
        return float(default)
    if not math.isfinite(out):
        return float(default)
    return out


def wrap180(deg):
    """把角度折到 (-180, 180]。"""
    return (float(deg) + 180.0) % 360.0 - 180.0


def scan_angles(n, angle_increment, angle_min):
    """雷达索引 → 归一化到 (-180,180] 的雷达角度（度）。"""
    inc = float(angle_increment)
    a0 = float(angle_min)
    out = []
    for i in range(int(n)):
        out.append(wrap180(math.degrees(a0 + i * inc)))
    return out


def _ranges(scan):
    if not scan:
        return None
    rng = scan.get("ranges")
    if rng is None:
        return None
    return rng


def _angles_for(scan, angles=None):
    if angles is not None:
        return angles
    rng = _ranges(scan)
    if rng is None:
        return None
    return scan_angles(len(rng), scan.get("angle_increment", 0.0),
                       scan.get("angle_min", 0.0))


def sector_stats(scan, center_deg, half_deg, dist=None, offset=0.0,
                 angles=None, max_range=SCAN_MAX_RANGE):
    """统计一个扇区。

    返回 dict：
      count       净距 < dist 的有效回波点数（dist=None 时为 0）
      nearest     最近净距（米）
      nearest_raw 最近原始距离（米）
      angle       最近点对应的雷达角度（度）
    """
    empty = {"count": 0, "nearest": None, "nearest_raw": None, "angle": None}
    rng = _ranges(scan)
    if rng is None:
        return empty
    angs = _angles_for(scan, angles)
    if angs is None or len(angs) < len(rng):
        return empty
    try:
        rmin = float(scan.get("range_min", 0.0))
        rmax = min(float(scan.get("range_max", max_range)), float(max_range))
    except (TypeError, ValueError):
        return empty
    center = float(center_deg)
    half = abs(float(half_deg))
    off = max(0.0, finite_float(offset, 0.0))
    limit = None if dist is None else float(dist)
    cnt = 0
    nearest = None
    nearest_raw = None
    nearest_ang = None
    for i, raw in enumerate(rng):
        try:
            r = float(raw)
        except (TypeError, ValueError):
            continue
        if not (rmin <= r <= rmax):
            continue
        d = abs(wrap180(angs[i] - center))
        if d > half:
            continue
        net = r - off
        if net < 0.0:
            net = 0.0
        if nearest_raw is None or r < nearest_raw:
            nearest_raw = r
            nearest_ang = angs[i]
        if nearest is None or net < nearest:
            nearest = net
        if limit is not None and net < limit:
            cnt += 1
    return {"count": cnt, "nearest": nearest,
            "nearest_raw": nearest_raw, "angle": nearest_ang}


def sector_min(scan, center_deg, half_deg, angles=None,
               max_range=SCAN_MAX_RANGE):
    """扇区内最近原始回波：(距离, 角度)，没有就 None。"""
    st = sector_stats(scan, center_deg, half_deg, None, 0.0,
                      angles=angles, max_range=max_range)
    if st["nearest_raw"] is None:
        return None
    return (st["nearest_raw"], st["angle"])


def sector_net(scan, center_deg, half_deg, dist, offset=0.0, angles=None,
               max_range=SCAN_MAX_RANGE):
    """扇区内按净距统计：(净距<dist 的点数, 最近净距)。"""
    st = sector_stats(scan, center_deg, half_deg, dist, offset,
                      angles=angles, max_range=max_range)
    return st["count"], st["nearest"]


def nearest_return(scan, angles=None, max_range=SCAN_MAX_RANGE):
    """全车最近的一个有效回波：dict(dist, radar_deg, car_deg 由调用方算)。"""
    rng = _ranges(scan)
    if rng is None:
        return None
    angs = _angles_for(scan, angles)
    if angs is None or len(angs) < len(rng):
        return None
    try:
        rmin = float(scan.get("range_min", 0.0))
        rmax = min(float(scan.get("range_max", max_range)), float(max_range))
    except (TypeError, ValueError):
        return None
    best = None
    for i, raw in enumerate(rng):
        try:
            r = float(raw)
        except (TypeError, ValueError):
            continue
        if not (rmin <= r <= rmax):
            continue
        if best is None or r < best[0]:
            best = (r, angs[i])
    if best is None:
        return None
    return {"dist": best[0], "radar_deg": best[1]}


def side_of(car_deg):
    """车体角度 → 属于哪一侧（front/rear/left/right）。"""
    a = float(car_deg) % 360.0
    if a <= 45.0 or a >= 315.0:
        return "front"
    if a < 135.0:
        return "left"
    if a < 225.0:
        return "rear"
    return "right"


def net_distance(raw, car_deg, offsets):
    """原始距离 → 净距（按车体角度所在侧的安装偏置）。"""
    if raw is None:
        return None
    side = side_of(car_deg)
    try:
        off = float((offsets or {}).get(side, 0.0))
    except (TypeError, ValueError):
        off = 0.0
    return max(0.0, float(raw) - max(0.0, off))


def blocked_reason(scan, fwd=True, *, guard_angle=35.0, guard_dist=0.8,
                   offsets=None, yaw_offset=0.0, hard_dist=0.4,
                   min_points=2, angles=None):
    """前方/后方是否被雷达拦下。返回 None 或一个可直接给 UI 的 dict。"""
    center = (0.0 if fwd else 180.0) + float(yaw_offset)
    offset = float((offsets or {}).get(side_of(0.0 if fwd else 180.0), 0.0))
    st = sector_stats(scan, center, guard_angle, guard_dist, offset,
                      angles=angles)
    cnt, near = st["count"], st["nearest"]
    hard_hit = bool(hard_dist) and near is not None and near <= float(hard_dist)
    if cnt >= int(min_points) or hard_hit:
        if hard_hit and cnt < int(min_points):
            why = ("最近净距 %.2fm 进了 %.2fm 硬停圈"
                   "（雷达只回了 %d 个点）" % (near, float(hard_dist), cnt))
        else:
            why = "%.2fm 阈值内 %d 个回波点（净距）" % (float(guard_dist), cnt)
        return {"dir": "前" if fwd else "后",
                "dist": round(near, 2) if near is not None else None,
                "points": cnt, "angle": float(guard_angle),
                "net": True, "why": why}
    return None


def clamp_lin_ang(lin, ang, ang_lo=ANG_MIN, ang_hi=ANG_MAX):
    """把遥控原始值夹到底盘/舵机安全范围。"""
    lin = finite_float(lin, NEUTRAL_LIN)
    ang = finite_float(ang, NEUTRAL_ANG)
    return (max(PWM_MIN, min(PWM_MAX, lin)),
            max(float(ang_lo), min(float(ang_hi), ang)))


def clamp_command(lin, ang, trim=0.0, ang_lo=ANG_MIN, ang_hi=ANG_MAX):
    """发布前最后一道夹紧：先叠 trim，再夹到当前左右舵上限。"""
    lin = finite_float(lin, NEUTRAL_LIN)
    ang = finite_float(ang, NEUTRAL_ANG) + finite_float(trim, 0.0)
    return (max(PWM_MIN, min(PWM_MAX, lin)),
            max(float(ang_lo), min(float(ang_hi), ang)))
