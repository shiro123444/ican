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

import json
import math
import os
import time

# 遥控语义：linear.x 是电机 PWM（1500=停），angular.z 是舵机角度（90=回正）
NEUTRAL_LIN = 1500.0
NEUTRAL_ANG = 90.0

# 出厂驱动限幅
PWM_MIN = 1330.0
PWM_MAX = 1680.0

# 舵机机械量程 PWM 1089..1911 → 角度约 127..53°，留 1° 余量
ANG_MIN = 54.0
ANG_MAX = 126.0

# 统一中位补偿常数（整数 neutral_servo_pwm 为唯一权威值）
NEUTRAL_SERVO_PWM = 1500
SERVO_PWM_MIN = 1100.0
SERVO_PWM_MAX = 1900.0
SERVO_REL_MAX_DEG = 36.0
SERVO_REL_MAX_PWM = 400.0
TRIM_MAX_PWM = 166          # 166 * 0.09 = 14.94°，严格落在旧 ±15° 内
TRIM_WARN_PWM = 50          # 4.50°
TRIM_SYMMETRIC_PWM = 111    # 9.99°（left=right=26° 下保持双侧对称的上限）
TRIM_MAX_DEG = 15.0
VALID_PWM_TYPES = ("integer", "double", "unknown")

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


def _parse_strict_int(val, name):
    if isinstance(val, bool) or val is None:
        raise ValueError("%s 必须是整数" % name)
    if isinstance(val, int):
        return int(val)
    if isinstance(val, float):
        if not math.isfinite(val) or not val.is_integer():
            raise ValueError("%s 必须是整数" % name)
        return int(val)
    if isinstance(val, str):
        s = val.strip()
        if not s:
            raise ValueError("%s 不能为空" % name)
        try:
            return int(s, 10)
        except ValueError as exc:
            raise ValueError("%s 必须是整数：%s" % (name, val)) from exc
    raise ValueError("%s 必须是整数" % name)


def _parse_strict_float(val, name):
    if isinstance(val, bool) or val is None:
        raise ValueError("%s 必须是有限数字" % name)
    try:
        out = float(val)
    except (TypeError, ValueError) as exc:
        raise ValueError("%s 不是数字：%s" % (name, val)) from exc
    if not math.isfinite(out):
        raise ValueError("%s 不是有限数字" % name)
    return out


def pwm_to_trim_deg(neutral_pwm):
    """整数 neutral_servo_pwm -> 遥控角度补偿 trim_deg（正=修偏左，负=修偏右）。"""
    u0 = _parse_strict_int(neutral_pwm, "neutral_servo_pwm")
    return round((NEUTRAL_SERVO_PWM - u0) * 0.09, 3)


def trim_deg_to_pwm(deg):
    """遥控角度补偿 trim_deg -> 最近整数 neutral_servo_pwm。"""
    dval = _parse_strict_float(deg, "deg")
    return int(round(NEUTRAL_SERVO_PWM - dval * 2000.0 / 180.0))


def trim_tier(offset_pwm):
    """补偿分级：normal(<=50) / warn(51..111) / extended(112..166)。"""
    off = abs(int(offset_pwm))
    if off <= TRIM_WARN_PWM:
        return "normal"
    if off <= TRIM_SYMMETRIC_PWM:
        return "warn"
    return "extended"


def _canonical_steer_center(u0, ptype="unknown", updated_at=""):
    off = int(u0) - NEUTRAL_SERVO_PWM
    return {
        "version": 2,
        "neutral_servo_pwm": int(u0),
        "offset_pwm": off,
        "deg": pwm_to_trim_deg(u0),
        "neutral_servo_pwm_type": ptype,
        "tier": trim_tier(off),
        "updated_at": str(updated_at or ""),
    }


def normalize_steer_center(raw):
    """规范化 steer_trim.json 内容（兼容旧版 {"deg": ...}，拒绝矛盾/越界值）。"""
    if not isinstance(raw, dict):
        raise ValueError("配置必须是 JSON 对象")

    ptype_raw = raw.get("neutral_servo_pwm_type")
    if ptype_raw is None or str(ptype_raw).strip() == "":
        ptype = "unknown"
    else:
        ptype = str(ptype_raw).strip().lower()
        if ptype not in VALID_PWM_TYPES:
            raise ValueError("neutral_servo_pwm_type 无效：%s" % ptype_raw)

    lo_pwm = NEUTRAL_SERVO_PWM - TRIM_MAX_PWM
    hi_pwm = NEUTRAL_SERVO_PWM + TRIM_MAX_PWM
    has_u0 = raw.get("neutral_servo_pwm") is not None
    has_off = raw.get("offset_pwm") is not None
    has_deg = raw.get("deg") is not None

    if has_u0:
        u0 = _parse_strict_int(raw["neutral_servo_pwm"], "neutral_servo_pwm")
        if not (lo_pwm <= u0 <= hi_pwm):
            raise ValueError("neutral_servo_pwm 超出 %d..%d（当前 %d）" % (lo_pwm, hi_pwm, u0))
        if has_off:
            off = _parse_strict_int(raw["offset_pwm"], "offset_pwm")
            if off != u0 - NEUTRAL_SERVO_PWM:
                raise ValueError("offset_pwm (%d) 与 neutral_servo_pwm (%d) 矛盾" % (off, u0))
        if has_deg:
            dval = _parse_strict_float(raw["deg"], "deg")
            if abs(dval - pwm_to_trim_deg(u0)) > 0.15:
                raise ValueError("deg (%.3f) 与 neutral_servo_pwm (%d) 矛盾" % (dval, u0))
    elif has_off:
        off = _parse_strict_int(raw["offset_pwm"], "offset_pwm")
        if abs(off) > TRIM_MAX_PWM:
            raise ValueError("offset_pwm 超出 ±%d（当前 %d）" % (TRIM_MAX_PWM, off))
        u0 = NEUTRAL_SERVO_PWM + off
        if has_deg:
            dval = _parse_strict_float(raw["deg"], "deg")
            if abs(dval - pwm_to_trim_deg(u0)) > 0.15:
                raise ValueError("deg (%.3f) 与 offset_pwm (%d) 矛盾" % (dval, off))
    elif has_deg:
        dval = _parse_strict_float(raw["deg"], "deg")
        if abs(dval) > TRIM_MAX_DEG:
            raise ValueError("deg 超出 ±%g°（当前 %g）" % (TRIM_MAX_DEG, dval))
        u0 = max(lo_pwm, min(hi_pwm, trim_deg_to_pwm(dval)))
    else:
        raise ValueError("缺少 neutral_servo_pwm 或 deg")

    return _canonical_steer_center(u0, ptype=ptype, updated_at=raw.get("updated_at") or "")


def parse_steer_center_update(pwm=None, offset_pwm=None, deg=None, pwm_type=None, cur=None):
    """解析并严格校验单源更新（pwm / offset_pwm / deg 至多传其一）。"""
    vals = [v for v in (pwm, offset_pwm, deg) if v is not None]
    if len(vals) > 1:
        raise ValueError("pwm、offset_pwm、deg 只能传一个，不能同时传多个")
    if not vals and pwm_type is None:
        raise ValueError("缺少参数：请传 pwm、offset_pwm、deg 或 pwm_type")

    cur_cfg = None
    if isinstance(cur, dict):
        try:
            cur_cfg = normalize_steer_center(cur)
        except ValueError:
            cur_cfg = None
    if cur_cfg is None:
        cur_cfg = _canonical_steer_center(NEUTRAL_SERVO_PWM, ptype="unknown")

    ptype = cur_cfg["neutral_servo_pwm_type"]
    if pwm_type is not None:
        if isinstance(pwm_type, bool):
            raise ValueError("neutral_servo_pwm_type 无效")
        pt = str(pwm_type).strip().lower()
        if pt not in VALID_PWM_TYPES:
            raise ValueError("neutral_servo_pwm_type 必须是 integer / double / unknown")
        ptype = pt

    lo_pwm = NEUTRAL_SERVO_PWM - TRIM_MAX_PWM
    hi_pwm = NEUTRAL_SERVO_PWM + TRIM_MAX_PWM
    if pwm is not None:
        u0 = _parse_strict_int(pwm, "pwm")
        if not (lo_pwm <= u0 <= hi_pwm):
            raise ValueError("pwm 超出安全补偿范围 %d..%d（当前 %d）" % (lo_pwm, hi_pwm, u0))
    elif offset_pwm is not None:
        off = _parse_strict_int(offset_pwm, "offset_pwm")
        if abs(off) > TRIM_MAX_PWM:
            raise ValueError("offset_pwm 超出安全补偿范围 ±%d µs（当前 %d）" % (TRIM_MAX_PWM, off))
        u0 = NEUTRAL_SERVO_PWM + off
    elif deg is not None:
        dval = _parse_strict_float(deg, "deg")
        if abs(dval) > TRIM_MAX_DEG:
            raise ValueError("deg 超出安全补偿范围 ±%g°（当前 %g°）" % (TRIM_MAX_DEG, dval))
        u0 = max(lo_pwm, min(hi_pwm, trim_deg_to_pwm(dval)))
    else:
        u0 = cur_cfg["neutral_servo_pwm"]

    return _canonical_steer_center(u0, ptype=ptype, updated_at=cur_cfg.get("updated_at") or "")


def load_steer_center(path):
    """读取 steer_trim.json，返回 (cfg, error)。文件缺失返回默认 1500/0/0.0。"""
    default = _canonical_steer_center(NEUTRAL_SERVO_PWM, ptype="unknown")
    try:
        with open(path, "r", encoding="utf-8") as fh:
            raw = json.load(fh)
    except FileNotFoundError:
        return default, None
    except Exception as exc:  # noqa: BLE001
        return default, "读取失败：%s" % exc
    try:
        return normalize_steer_center(raw), None
    except Exception as exc:  # noqa: BLE001
        return default, "配置无效：%s" % exc


def save_steer_center(path, cfg):
    """校验并原子写入 steer_trim.json（tmp + os.replace）。"""
    out = normalize_steer_center(cfg)
    out["updated_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(out, fh, ensure_ascii=False, indent=2)
        fh.write("\n")
    os.replace(tmp, path)
    return out


def steering_bounds(trim_deg, left, right, *, abs_min=ANG_MIN, abs_max=ANG_MAX,
                    rel_max=SERVO_REL_MAX_DEG):
    """居中双层舵角包络：以 90+trim 为中心展开左右限位，同时受绝对硬件墙 [54,126] 与相对 <=36° 保护。"""
    lval = max(5.0, min(float(rel_max), finite_float(left, 26.0)))
    rval = max(5.0, min(float(rel_max), finite_float(right, 26.0)))
    center = NEUTRAL_ANG + finite_float(trim_deg, 0.0)
    lo = max(float(abs_min), center - lval)
    hi = min(float(abs_max), center + rval)
    if lo > hi:
        c = max(float(abs_min), min(float(abs_max), center))
        return c, c
    return lo, hi


def servo_pwm_caps(neutral_pwm, left_max_pwm=SERVO_REL_MAX_PWM,
                   right_max_pwm=SERVO_REL_MAX_PWM):
    """围绕 neutral_pwm 的双侧安全 PWM 行程上限 (left_cap, right_cap)，确保绝对 1100..1900 且相对 <=400。"""
    u0 = finite_float(neutral_pwm, float(NEUTRAL_SERVO_PWM))
    l_req = max(0.0, finite_float(left_max_pwm, SERVO_REL_MAX_PWM))
    r_req = max(0.0, finite_float(right_max_pwm, SERVO_REL_MAX_PWM))
    l_cap = max(0.0, min(l_req, SERVO_REL_MAX_PWM, SERVO_PWM_MAX - u0))
    r_cap = max(0.0, min(r_req, SERVO_REL_MAX_PWM, u0 - SERVO_PWM_MIN))
    return l_cap, r_cap


# ---------------------------------------------------------------------------
# 转向回正消回差补偿（steer_return.json：一次性反向短脉冲，解决转弯后斜着走）
# ---------------------------------------------------------------------------
RETURN_KICK_MAX_PWM = 35
DEFAULT_STEER_RETURN = {
    "version": 1,
    "reverse_servo_pwm": NEUTRAL_SERVO_PWM,  # 每台车单独标定。缺省不改变倒车转向
    "enabled": True,
    "kick_pwm": 11,         # 实测 11 µs (≈0.99°) 把 ±30/±44 回中残差从 ~3.5° 压到 <0.3°
    "move_sec": 0.35,       # 行驶中反向脉冲时长（实测 0.14~0.32s 已到位，短脉冲防行驶过拐）
    "stop_sec": 0.45,       # 静止回正反向脉冲时长
    "min_turn_deg": 2.0,    # 至少打舵 >=2.0° (≈22 µs) 才触发回正补偿，微调不误触发
    "updated_at": "",
}


def _parse_bool_flag(val, default=True):
    if val is None:
        return bool(default)
    if isinstance(val, bool):
        return val
    if isinstance(val, (int, float)):
        if not math.isfinite(float(val)):
            raise ValueError("enabled 不是有效布尔值")
        return bool(val)
    if isinstance(val, str):
        s = val.strip().lower()
        if s in ("1", "true", "on", "yes", "y"):
            return True
        if s in ("0", "false", "off", "no", "n"):
            return False
    raise ValueError("enabled 无效：%r" % (val,))


def normalize_steer_return(raw):
    """校验并规范化 steer_return.json 配置。"""
    if not isinstance(raw, dict):
        raise ValueError("回正补偿配置必须是 JSON 对象")
    enabled = _parse_bool_flag(raw.get("enabled"), DEFAULT_STEER_RETURN["enabled"])
    kick_raw = raw.get("kick_pwm", DEFAULT_STEER_RETURN["kick_pwm"])
    kick_pwm = _parse_strict_int(kick_raw, "kick_pwm")
    if not (0 <= kick_pwm <= RETURN_KICK_MAX_PWM):
        raise ValueError("kick_pwm 超出安全范围 0..%d（当前 %d）"
                         % (RETURN_KICK_MAX_PWM, kick_pwm))
    reverse_pwm = _parse_strict_int(raw.get("reverse_servo_pwm", NEUTRAL_SERVO_PWM),
                                   "reverse_servo_pwm")
    if abs(reverse_pwm - NEUTRAL_SERVO_PWM) > 35:
        raise ValueError("倒车舵机 PWM 必须在 1465..1535 以内")
    move_sec = _parse_strict_float(
        raw.get("move_sec", DEFAULT_STEER_RETURN["move_sec"]), "move_sec")
    if not (0.05 <= move_sec <= 1.20):
        raise ValueError("move_sec 超出 0.05..1.20 秒（当前 %g）" % move_sec)
    stop_sec = _parse_strict_float(
        raw.get("stop_sec", DEFAULT_STEER_RETURN["stop_sec"]), "stop_sec")
    if not (0.05 <= stop_sec <= 1.20):
        raise ValueError("stop_sec 超出 0.05..1.20 秒（当前 %g）" % stop_sec)
    min_turn_deg = _parse_strict_float(
        raw.get("min_turn_deg", DEFAULT_STEER_RETURN["min_turn_deg"]), "min_turn_deg")
    if not (0.5 <= min_turn_deg <= 20.0):
        raise ValueError("min_turn_deg 超出 0.5..20°（当前 %g）" % min_turn_deg)
    return {
        "version": 1,
        "enabled": bool(enabled),
        "kick_pwm": int(kick_pwm),
        "reverse_servo_pwm": reverse_pwm,
        "move_sec": round(float(move_sec), 3),
        "stop_sec": round(float(stop_sec), 3),
        "min_turn_deg": round(float(min_turn_deg), 2),
        "updated_at": str(raw.get("updated_at") or ""),
    }


def load_steer_return(path):
    """读取 steer_return.json，返回 (cfg, err)；缺失或损坏时回退安全默认值。"""
    default = dict(DEFAULT_STEER_RETURN)
    try:
        with open(path, "r", encoding="utf-8") as fh:
            raw = json.load(fh)
    except FileNotFoundError:
        return default, None
    except Exception as exc:  # noqa: BLE001
        return default, "读取失败：%s" % exc
    try:
        return normalize_steer_return(raw), None
    except Exception as exc:  # noqa: BLE001
        return default, "配置无效：%s" % exc


def save_steer_return(path, cfg):
    """校验并原子写入 steer_return.json。"""
    out = normalize_steer_return(cfg)
    out["updated_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(out, fh, ensure_ascii=False, indent=2)
        fh.write("\n")
    os.replace(tmp, path)
    return out


class ReturnCompensator:
    """转向回中一次性反向短脉冲状态机（输入未叠 trim 的遥控角 90=中位）。

    方向约定（与实车 teleopCallback `2500 - ang*2000/180` 一致）：
      * 左转：`ang < 90`（舵机 PWM > 中位），记 `side = -1`；
        回中时输出 `90 + kick_deg`（短暂往右拉回 `kick_pwm` µs），到期归 `90`。
      * 右转：`ang > 90`（舵机 PWM < 中位），记 `side = +1`；
        回中时输出 `90 - kick_deg`（短暂往左拉回 `kick_pwm` µs），到期归 `90`。
      * 任何新转向、主动取消或断流（>0.75s）立即抢占并清零，绝不滞留旧脉冲。
    """

    CENTER_EPS_DEG = 0.5
    STALE_GAP_SEC = 0.75

    def __init__(self, cfg=None):
        self.enabled = True
        self.kick_pwm = 11
        self.move_sec = 0.35
        self.stop_sec = 0.45
        self.min_turn_deg = 2.0
        self.side = 0
        self.until = 0.0
        self.last_tick = None
        if cfg is not None:
            self.update_config(cfg)

    def update_config(self, cfg):
        norm = normalize_steer_return(cfg if isinstance(cfg, dict) else {})
        self.enabled = bool(norm["enabled"])
        self.kick_pwm = int(norm["kick_pwm"])
        self.move_sec = float(norm["move_sec"])
        self.stop_sec = float(norm["stop_sec"])
        self.min_turn_deg = float(norm["min_turn_deg"])
        if not self.enabled or self.kick_pwm <= 0:
            self.reset()
        return norm

    def config_dict(self):
        return {
            "enabled": bool(self.enabled),
            "kick_pwm": int(self.kick_pwm),
            "kick_deg": round(self.kick_pwm * 0.09, 3),
            "move_sec": round(self.move_sec, 3),
            "stop_sec": round(self.stop_sec, 3),
            "min_turn_deg": round(self.min_turn_deg, 2),
        }

    def reset(self):
        self.side = 0
        self.until = 0.0
        self.last_tick = None

    def is_active(self, now):
        return self.until > 0.0 and float(now) < self.until

    def step(self, ang, now, *, moving=False, cancel=False):
        ang_f = finite_float(ang, NEUTRAL_ANG)
        now_f = float(now)
        if cancel or not self.enabled or self.kick_pwm <= 0:
            self.reset()
            return ang_f
        if self.last_tick is not None and (now_f - self.last_tick) > self.STALE_GAP_SEC:
            self.reset()
        self.last_tick = now_f

        delta = ang_f - NEUTRAL_ANG
        if abs(delta) >= self.min_turn_deg:
            self.side = 1 if delta > 0.0 else -1
            self.until = 0.0
            return ang_f
        if abs(delta) > self.CENTER_EPS_DEG:
            # 用户给了小角度微打舵：不发反向脉冲抢方向，同时清掉旧武装
            self.side = 0
            self.until = 0.0
            return ang_f
        if self.side == 0:
            return ang_f
        if self.until <= 0.0:
            dur = self.move_sec if moving else self.stop_sec
            self.until = now_f + dur
        if now_f >= self.until:
            self.side = 0
            self.until = 0.0
            return ang_f
        offset_deg = round(self.kick_pwm * 0.09, 4)
        return round(NEUTRAL_ANG - self.side * offset_deg, 4)
