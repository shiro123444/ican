#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""遥控动作录制 / 回放核心（纯标准库，不 import ROS）。

设计约定（和 racecar_web.py 的遥控链路一致）：

  * 遥控语义：`/teleop_cmd_vel.linear.x` 是电机 PWM（1500=停），
    `angular.z` 是舵机角度（90=回正）。
  * 本模块统一用「偏移」表示：
        speed = lin - 1500      + 前进 / - 后退 / 0 只转向或停
        steer = ang - 90        + 右转 / - 左转
  * 舵机机械可用量程实测 PWM 1089..1911，对应角度 53..127°，
    所以 steer 夹到 ±36°，再留一点余量。
  * 只录「人下的命令」，不录避障/刹车/起步补偿/trim 改过的输出；
    回放时这些安全层会重新生效。

录制文件结构：

    {
      "version": 1,
      "name": "...",
      "created_at": "...",
      "duration": 12.34,
      "raw": [[dt, speed, steer], ...],       # RLE，原始证据
      "blocks": [                             # 回放只吃这个
        {"id":1, "gap":0.0, "speed":60, "steer":0, "dur":0.8}
      ],
      "seg": {"keep_short": false, ...},      # 抖动/短停顿的剔除状态
      "events": [{"t":1.2, "ev":"guard"}],
      "warnings": ["..."],
      "meta": {...}
    }

`gap` 是「本动作之前的停顿」。局部运行时默认跳过第一段的 gap。
"""

import math
import re
import threading
import time

# ---------------------------------------------------------------------------
# 常量
# ---------------------------------------------------------------------------
NEUTRAL_LIN = 1500.0
NEUTRAL_ANG = 90.0

# 驱动限幅（出厂）：前进上限 1680、后退下限 1330
PWM_MIN = 1330.0
PWM_MAX = 1680.0
SPEED_MIN = int(PWM_MIN - NEUTRAL_LIN)      # -170
SPEED_MAX = int(PWM_MAX - NEUTRAL_LIN)      # +180

# 舵机机械量程 1089..1911 → 角度 127..53°；留 1° 余量
ANG_MIN = 54.0
ANG_MAX = 126.0
STEER_LIMIT = 36.0

SAMPLE_HZ = 20.0
MIN_BLOCK_SEC = 0.05
MAX_BLOCK_SEC = 30.0
MAX_GAP_SEC = 30.0
MAX_BLOCKS = 500

# 自动分段时默认剔掉多短的碎片；设为 0 就完全保留（网页上可一键恢复/取消恢复）
MIN_ACTION_SEC = 0.12
MIN_PAUSE_SEC = 0.20

# 实测：PWM 偏移 < 44 基本推不动；1547≈0.31 m/s；1560≈0.40 m/s
DEADZONE_PWM = 44
RELIABLE_PWM = 55

SAMPLE_MIN_SEC = 1.0 / SAMPLE_HZ


# ---------------------------------------------------------------------------
# 小工具
# ---------------------------------------------------------------------------
def _finite(v):
    try:
        return math.isfinite(float(v))
    except (TypeError, ValueError):
        return False


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def clamp_speed(v):
    if not _finite(v):
        return 0
    return int(round(clamp(float(v), SPEED_MIN, SPEED_MAX)))


def clamp_steer(v):
    if not _finite(v):
        return 0.0
    return round(clamp(float(v), -STEER_LIMIT, STEER_LIMIT), 1)


def clamp_lin_ang(lin, ang):
    """把遥控原始值夹到安全范围（服务端 set_command / 发布前都过一遍）。"""
    if not _finite(lin):
        lin = NEUTRAL_LIN
    if not _finite(ang):
        ang = NEUTRAL_ANG
    return (clamp(float(lin), PWM_MIN, PWM_MAX),
            clamp(float(ang), ANG_MIN, ANG_MAX))


def is_neutral(speed, steer, eps=1.0):
    return abs(float(speed)) <= eps and abs(float(steer)) <= eps


def speed_hint(speed):
    """给界面看的粗略参考；不假装是精确 m/s 标定。"""
    s = abs(int(speed))
    if s == 0:
        return "不走，只转向"
    if s < DEADZONE_PWM:
        return "死区，可能不动"
    if s < RELIABLE_PWM:
        return "勉强（≈0.1–0.3 m/s）"
    if s <= 70:
        return "可靠（≈0.3–0.4 m/s）"
    return "未标定（较快）"


def fmt_sec(x):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return "—"
    if x < 60:
        return "%.1fs" % x
    return "%d:%04.1f" % (int(x // 60), x % 60)


# ---------------------------------------------------------------------------
# RLE / 自动分段
# ---------------------------------------------------------------------------
def rle_samples(samples):
    """samples: [(t, speed, steer), ...]（按 t 递增）。

    返回 [[dt, speed, steer], ...]。dt 区间内使用「前一个采样」的值，
    所以调用方应该在停止时补一个终点采样，最后一段才有时间。
    """
    if not samples:
        return []
    runs = []
    prev_t, prev_s, prev_st = samples[0]
    for t, s, st in samples[1:]:
        dt = float(t) - float(prev_t)
        if dt <= 0:
            continue
        # 区间 [prev_t, t) 内使用的是「前一个采样」的命令
        ps = clamp_speed(prev_s)
        pst = clamp_steer(prev_st)
        if runs and runs[-1][1] == ps and runs[-1][2] == pst:
            runs[-1][0] += dt
        else:
            runs.append([dt, ps, pst])
        prev_t, prev_s, prev_st = t, s, st
    return runs


def _quant_state(speed, steer):
    """量化到 5 PWM / 2°，并保证「非中值」不会被量化成 0。"""
    s = clamp_speed(speed)
    t = clamp_steer(steer)
    if is_neutral(s, t, eps=1.0):
        return 0, 0.0
    if s != 0:
        q = int(round(abs(s) / 5.0)) * 5
        q = max(5, q)
        s = q if s > 0 else -q
        s = clamp_speed(s)
    if t != 0:
        q = int(round(abs(t) / 2.0)) * 2
        q = max(2, q)
        t = q if t > 0 else -q
        t = clamp_steer(t)
    return s, t


def _merge_same(groups):
    """groups: [(speed, steer, dur), ...] 合并相邻同状态。"""
    out = []
    for g in groups:
        if out and out[-1][0] == g[0] and out[-1][1] == g[1]:
            out[-1] = (g[0], g[1], out[-1][2] + g[2])
        else:
            out.append(g)
    return out


def segment(runs, max_block=MAX_BLOCK_SEC, max_gap=MAX_GAP_SEC,
            min_action=MIN_ACTION_SEC, min_pause=MIN_PAUSE_SEC):
    """把 RLE runs 自动切成动作块。

    min_action / min_pause 是抖动和短停顿的剔除阈值，设成 0 就完全保留。
    返回 (blocks, warnings)。blocks 里每项含 id/gap/speed/steer/dur；
    warnings 是计数器 dict，键：glitch / short_pause / split / gap_cap。
    """
    warnings = {"glitch": 0, "short_pause": 0, "split": 0, "gap_cap": 0}
    groups = []
    for item in runs or []:
        try:
            dt, s, st = item[0], item[1], item[2]
        except (TypeError, IndexError):
            continue
        if not _finite(dt) or not _finite(s) or not _finite(st):
            continue
        dt = float(dt)
        if dt <= 0:
            continue
        qs, qt = _quant_state(s, st)
        groups.append((qs, qt, dt))
    groups = _merge_same(groups)

    # 反复剔除太短的抖动 / 停顿，直到稳定；阈值 <=0 时全部保留
    min_action = max(0.0, float(min_action or 0.0))
    min_pause = max(0.0, float(min_pause or 0.0))
    for _ in range(1000):
        groups = _merge_same(groups)
        if len(groups) <= 1:
            break
        changed = False
        for i, (qs, qt, dt) in enumerate(groups):
            neutral = (qs == 0 and qt == 0)
            limit = min_pause if neutral else min_action
            if dt >= limit:
                continue
            if neutral:
                # 夹在两个同状态动作之间：并进去；否则直接丢掉（不留停顿）
                if (0 < i < len(groups) - 1
                        and groups[i - 1][0] == groups[i + 1][0]
                        and groups[i - 1][1] == groups[i + 1][1]):
                    prev = groups[i - 1]
                    nxt = groups[i + 1]
                    groups[i - 1] = (prev[0], prev[1], prev[2] + dt + nxt[2])
                    del groups[i:i + 2]
                else:
                    warnings["short_pause"] += 1
                    del groups[i]
            else:
                warnings["glitch"] += 1
                del groups[i]
            changed = True
            break
        if not changed:
            break

    # 走一遍：动作之间的中性段变 gap。
    # groups 已经合并过同状态，正常不会出现相邻同状态动作；这里再兜一层。
    blocks = []
    pending_gap = 0.0
    for qs, qt, dt in groups:
        if qs == 0 and qt == 0:
            if blocks:
                pending_gap += dt
        else:
            # 只有「没有真正停顿」时才能并进上一段；有 gap 就必须留成两段，
            # 否则编辑器的「前停顿」会被吃掉。
            if (blocks and blocks[-1]["speed"] == qs
                    and blocks[-1]["steer"] == qt and pending_gap <= 0.001):
                blocks[-1]["dur"] += dt
            else:
                blocks.append({"speed": qs, "steer": qt, "dur": dt,
                               "gap": pending_gap})
            pending_gap = 0.0

    # 停顿截短 + 长动作拆分
    out = []
    for b in blocks:
        gap = float(b["gap"])
        if gap > max_gap:
            gap = float(max_gap)
            warnings["gap_cap"] += 1
        dur = float(b["dur"])
        first = True
        while dur > max_block + 1e-9:
            out.append({"speed": b["speed"], "steer": b["steer"],
                        "dur": float(max_block),
                        "gap": gap if first else 0.0})
            first = False
            dur -= max_block
            warnings["split"] += 1
        out.append({"speed": b["speed"], "steer": b["steer"],
                    "dur": dur, "gap": gap if first else 0.0})

    # 收尾：夹紧、取两位小数、编号
    final = []
    for i, b in enumerate(out, 1):
        final.append({
            "id": i,
            "gap": round(max(0.0, b["gap"]), 2),
            "speed": clamp_speed(b["speed"]),
            "steer": clamp_steer(b["steer"]),
            "dur": round(max(MIN_BLOCK_SEC, b["dur"]), 2),
        })
    return final, warnings


def segment_warnings(seg_warn, keep_short=False,
                     min_action=MIN_ACTION_SEC, min_pause=MIN_PAUSE_SEC):
    """把 segment() 的计数器变成给人看的提示。

    keep_short=True 表示当前动作表保留了被剔除的碎片；此时仍然用
    glitch / short_pause 记录「如果重新剔除，会去掉多少个」。
    """
    out = []
    glitch = int(seg_warn.get("glitch") or 0)
    short_pause = int(seg_warn.get("short_pause") or 0)
    if keep_short:
        bits = []
        if glitch:
            bits.append("%d 个 <%.2fs 动作" % (glitch, min_action))
        if short_pause:
            bits.append("%d 个 <%.2fs 停顿" % (short_pause, min_pause))
        if bits:
            out.append("已恢复被剔除的抖动/停顿：保留 " + "、".join(bits)
                       + "（回放更贴近原始操作，但可能多出碎动作）")
    else:
        if glitch:
            out.append("已忽略 %d 个 <%.2fs 的抖动动作" % (glitch, min_action))
        if short_pause:
            out.append("已忽略 %d 个 <%.2fs 的短暂停顿"
                       % (short_pause, min_pause))
    if seg_warn.get("split"):
        out.append("已把 %d 段超过 %.0fs 的动作拆开"
                   % (seg_warn["split"], MAX_BLOCK_SEC))
    if seg_warn.get("gap_cap"):
        out.append("已把 %d 个超过 %.0fs 的停顿截短"
                   % (seg_warn["gap_cap"], MAX_GAP_SEC))
    return out


def event_warnings(events):
    """录制期间发生的事件（限时/避障/刹车/卡顿）对应的提示。"""
    counts = {}
    for e in events or []:
        if not isinstance(e, dict):
            continue
        ev = str(e.get("ev") or "")
        if ev:
            counts[ev] = counts.get(ev, 0) + 1
    out = []
    if counts.get("capped"):
        out.append("录制期间安全限时截断 %d 次（长动作请先关安全锁）"
                   % counts["capped"])
    if counts.get("guard"):
        out.append("录制期间避障拦停 %d 次（回放时障碍还在会再次拦下）"
                   % counts["guard"])
    if counts.get("brake"):
        out.append("录制期间主动刹车 %d 次（已按停顿记录）" % counts["brake"])
    if counts.get("lag"):
        out.append("录制期间定时器卡顿 %d 次（>0.3s），时长可能不准"
                   % counts["lag"])
    return out


def block_warnings(blocks):
    """动作表本身的提示（死区、空表）。"""
    out = []
    deadzone = sum(1 for b in blocks
                   if b["speed"] and abs(b["speed"]) < DEADZONE_PWM)
    if deadzone:
        out.append("%d 段速度低于死区（<%d），回放时可能不动"
                   % (deadzone, DEADZONE_PWM))
    if not blocks:
        out.append("没有录到有效动作（全在中位）")
    return out


def seg_meta(seg_warn, keep_short=False):
    """写进录制 JSON 的分段状态，网页据此显示「恢复/取消恢复」按钮。"""
    return {
        "keep_short": bool(keep_short),
        "min_action": round(MIN_ACTION_SEC, 3),
        "min_pause": round(MIN_PAUSE_SEC, 3),
        "glitch": int(seg_warn.get("glitch") or 0),
        "short_pause": int(seg_warn.get("short_pause") or 0),
        "split": int(seg_warn.get("split") or 0),
        "gap_cap": int(seg_warn.get("gap_cap") or 0),
    }


def is_stale_warning(text):
    """这条提示是否由分段/事件/动作表重新计算就能覆盖。"""
    s = str(text or "")
    if s.startswith(("已忽略 ", "已把 ", "已恢复", "已取消恢复", "已修正 ",
                     "没有录到有效动作", "录制期间")):
        return True
    return "段速度低于死区" in s


# ---------------------------------------------------------------------------
# 动作块校验 / 时间线
# ---------------------------------------------------------------------------
def _append_block(out, speed, steer, dur, gap):
    """把一段动作放进 out；同状态且无停顿就合并，超过 30s 自动拆。"""
    dur = float(dur)
    gap = float(gap)
    while dur > 1e-9:
        if (out and out[-1]["speed"] == speed and out[-1]["steer"] == steer
                and gap <= 0.001):
            room = MAX_BLOCK_SEC - out[-1]["dur"]
            if room > 1e-6:
                take = min(room, dur)
                out[-1]["dur"] = round(out[-1]["dur"] + take, 2)
                dur -= take
                gap = 0.0
                continue
        take = min(MAX_BLOCK_SEC, dur)
        out.append({"speed": speed, "steer": steer,
                    "dur": round(take, 2), "gap": round(max(0.0, gap), 2)})
        dur -= take
        gap = 0.0


def validate_blocks(blocks, max_blocks=MAX_BLOCKS):
    """校验并清洗前端提交的动作表。

    返回 (cleaned, warnings, error)。error 不为 None 表示整份数据不能用；
    能夹紧的越界值会夹紧并记一条 warning。
    """
    warnings = []
    if not isinstance(blocks, list):
        return [], warnings, "blocks 不是数组"
    if len(blocks) > max_blocks * 4:
        return [], warnings, "动作太多（%d），先分段" % len(blocks)
    cleaned = []
    pending_gap = 0.0
    fixed = 0
    for i, b in enumerate(blocks, 1):
        if not isinstance(b, dict):
            return [], warnings, "第 %d 段不是对象" % i
        try:
            speed = float(b.get("speed", 0))
            steer = float(b.get("steer", 0))
            dur = float(b.get("dur", 0))
            gap = float(b.get("gap", 0))
        except (TypeError, ValueError):
            return [], warnings, "第 %d 段有非数字" % i
        if not all(_finite(v) for v in (speed, steer, dur, gap)):
            return [], warnings, "第 %d 段有 NaN/Inf" % i
        cs = clamp_speed(speed)
        ct = clamp_steer(steer)
        cd = clamp(round(dur, 2), MIN_BLOCK_SEC, MAX_BLOCK_SEC)
        cg = clamp(round(gap, 2), 0.0, MAX_GAP_SEC)
        if cs != int(round(speed)) or ct != round(steer, 1) \
                or abs(cd - round(dur, 2)) > 1e-6 \
                or abs(cg - round(gap, 2)) > 1e-6:
            fixed += 1
        if cs == 0 and abs(ct) < 0.05:
            # 纯中性动作 → 变成下一段之前的停顿
            pending_gap += cg + cd
            continue
        cg += pending_gap
        pending_gap = 0.0
        if cg > MAX_GAP_SEC:
            cg = MAX_GAP_SEC
            fixed += 1
        _append_block(cleaned, cs, ct, cd, cg)
    if not cleaned:
        return [], warnings, "没有有效动作（全是中性段）"
    if len(cleaned) > max_blocks:
        return [], warnings, "动作太多（%d > %d），先拆分录制" % (len(cleaned), max_blocks)
    for i, b in enumerate(cleaned, 1):
        b["id"] = i
        b["dur"] = round(b["dur"], 2)
        b["gap"] = round(b["gap"], 2)
    if fixed:
        warnings.append("已修正 %d 处越界参数（速度/转向/时长/停顿）" % fixed)
    return cleaned, warnings, None


def filter_jitter(blocks, min_action=MIN_ACTION_SEC,
                  min_pause=MIN_PAUSE_SEC):
    """回放时的「剔除抖动」：不删块，只给要跳过的块打 `_skip`。

    保留块下标，这样「从第 A 段到第 B 段」在剔除前后含义一致；
    build_timeline 会整段跳过 `_skip` 块（连同它的前停顿）。
    动作表本身不动，所以随时可以关掉开关再跑同一份数据。
    """
    min_action = max(0.0, float(min_action or 0.0))
    min_pause = max(0.0, float(min_pause or 0.0))
    out = []
    for b in blocks or []:
        nb = dict(b)
        try:
            dur = float(nb.get("dur", 0) or 0)
        except (TypeError, ValueError):
            dur = 0.0
        if dur < min_action:
            nb["_skip"] = True
        try:
            gap = float(nb.get("gap", 0) or 0)
        except (TypeError, ValueError):
            gap = 0.0
        if gap < min_pause:
            nb["gap"] = 0.0
        out.append(nb)
    return out


def blocks_total(blocks, include_first_gap=True):
    if not blocks:
        return 0.0
    total = 0.0
    first = True
    for b in blocks:
        if b.get("_skip"):
            continue
        gap = float(b.get("gap", 0) or 0)
        if first and not include_first_gap:
            gap = 0.0
        first = False
        total += max(0.0, gap) + max(MIN_BLOCK_SEC, float(b.get("dur", 0) or 0))
    return round(total, 2)


def build_timeline(blocks, from_i=1, to_i=None, time_scale=1.0,
                   include_first_gap=False):
    """生成回放时间线。

    返回 (steps, total, move_total, gap_total, from_i, to_i, scale)。
    steps 里 kind=gap 表示中位等待，kind=move 表示动作。
    """
    n = len(blocks)
    if n == 0:
        raise ValueError("没有动作")
    try:
        fi = int(from_i)
    except (TypeError, ValueError):
        fi = 1
    try:
        ti = int(to_i) if to_i is not None else n
    except (TypeError, ValueError):
        ti = n
    fi = max(1, min(n, fi))
    ti = max(1, min(n, ti))
    if fi > ti:
        raise ValueError("起点在终点之后")
    try:
        scale = float(time_scale)
    except (TypeError, ValueError):
        scale = 1.0
    if not math.isfinite(scale):
        scale = 1.0
    scale = clamp(scale, 0.25, 2.0)

    steps = []
    total = move_total = gap_total = 0.0
    first = True
    for idx in range(fi, ti + 1):
        b = blocks[idx - 1]
        if b.get("_skip"):
            # 回放时选择「剔除抖动」：这一段整段不执行（含前停顿）。
            continue
        gap = max(0.0, float(b.get("gap", 0) or 0))
        if first and not include_first_gap:
            gap = 0.0
        first = False
        if gap > 0:
            d = round(gap * scale, 3)
            if d > 0:
                steps.append({"kind": "gap", "dur": d, "block": idx})
                total += d
                gap_total += d
        dur = max(MIN_BLOCK_SEC, float(b.get("dur", 0) or 0))
        d = round(dur * scale, 3)
        steps.append({"kind": "move", "dur": d, "block": idx,
                      "speed": clamp_speed(b.get("speed", 0)),
                      "steer": clamp_steer(b.get("steer", 0))})
        total += d
        move_total += d
    return steps, round(total, 3), round(move_total, 3), round(gap_total, 3), fi, ti, scale


def timeline_summary(blocks, from_i=1, to_i=None, time_scale=1.0,
                     include_first_gap=False):
    """预检/试算用的摘要（不含硬件检查）。"""
    steps, total, move_total, gap_total, fi, ti, scale = build_timeline(
        blocks, from_i, to_i, time_scale, include_first_gap)
    selected = []
    for j, b in enumerate(blocks[fi - 1:ti]):
        if b.get("_skip"):
            continue
        selected.append((j + fi, b))
    idxs = [i for i, _ in selected]
    sblocks = [b for _, b in selected]
    speeds = [int(b.get("speed", 0)) for b in sblocks]
    steers = [float(b.get("steer", 0)) for b in sblocks]
    nz = [abs(s) for s in speeds if s]
    deadzone = [idxs[j] for j, s in enumerate(speeds)
                if s and abs(s) < DEADZONE_PWM]
    pure_steer = [idxs[j] for j, s in enumerate(speeds)
                  if s == 0 and abs(steers[j]) >= 0.5]
    short = [idxs[j] for j, b in enumerate(sblocks)
             if float(b.get("dur", 0) or 0) < 0.10]
    warnings = []
    if not selected:
        warnings.append("剔除抖动后没有可执行动作：把「剔除抖动」关掉，"
                        "或检查动作表")
    if short:
        warnings.append("第 %s 段时长 <0.10s，舵机/起步补偿可能来不及"
                        % (",".join(str(x) for x in short[:8])
                           + ("…" if len(short) > 8 else "")))
    if deadzone:
        warnings.append("第 %s 段速度低于死区（<%d），回放时可能不动"
                        % (",".join(str(x) for x in deadzone[:8])
                           + ("…" if len(deadzone) > 8 else ""),
                           DEADZONE_PWM))
    if pure_steer:
        warnings.append("含 %d 段只转向（车不走）" % len(pure_steer))
    if max(speeds, default=0) > 70 or min(speeds, default=0) < -70:
        warnings.append("有速度超过 ±70 PWM，实际速度未标定，先低速验证")
    return {
        "from": fi,
        "to": ti,
        "blocks": len(sblocks),
        "scale": round(scale, 2),
        "include_first_gap": bool(include_first_gap),
        "total": round(total, 2),
        "move_total": round(move_total, 2),
        "gap_total": round(gap_total, 2),
        "max_speed": max(speeds, default=0),
        "min_speed": min(speeds, default=0),
        "max_steer": round(max((abs(x) for x in steers), default=0.0), 1),
        "min_abs_speed": (min(nz) if nz else 0),
        "deadzone_blocks": len(deadzone),
        "pure_steer_blocks": len(pure_steer),
        "warnings": warnings,
        "steps": steps,
    }


# ---------------------------------------------------------------------------
# 录制
# ---------------------------------------------------------------------------
class TeleopRecorder:
    """在 racecar_web._tick 里按 20Hz 采样「人下的命令」。

    只记录 `self._lin / self._ang`（用户命令），不记录避障/刹车/trim 的
    修改结果。安全限时和看门狗会把命令回中，那些停车会如实录成停顿。
    """

    def __init__(self, max_sec=300.0):
        self.lock = threading.Lock()
        self.max_sec = float(max_sec)
        self.running = False
        self.auto_stopped = False
        self.saved = False
        self.last_saved = ""
        self.last_error = ""
        self.name = ""
        self.created_at = ""
        self.t0 = 0.0
        self.samples = []
        self.events = []
        self._last_flags = {}
        self._meta = {}
        self._doc = None

    # ---- 生命周期 ----
    def start(self, name, now, meta=None):
        with self.lock:
            if self.running:
                raise RuntimeError("已经在录制")
            self.name = str(name)
            self.created_at = time.strftime("%Y-%m-%dT%H:%M:%S%z")
            self.t0 = float(now)
            self.samples = [(float(now), 0.0, 0.0)]
            self.events = []
            self._last_flags = {}
            self._meta = dict(meta or {})
            self._doc = None
            self.running = True
            self.auto_stopped = False
            self.saved = False
            self.last_saved = ""
            self.last_error = ""
        return self.name

    def sample(self, now, speed, steer, flags=None):
        """主循环每 20Hz 调一次；超过上限会自己停（由后台线程落盘）。"""
        with self.lock:
            if not self.running:
                return
            if float(now) - self.t0 > self.max_sec:
                self.running = False
                self.auto_stopped = True
                self.saved = False
                return
            s = clamp_speed(speed)
            st = clamp_steer(steer)
            # 采样间隔突然变大 = 板子卡顿；时长会不准，留个证据给界面提示
            if self.samples and (float(now) - self.samples[-1][0]) > 0.30:
                self.events.append({"t": round(float(now) - self.t0, 2),
                                    "ev": "lag",
                                    "gap": round(float(now) - self.samples[-1][0], 2)})
            # 上限 2 倍采样率，防止定时器异常时无限涨
            if len(self.samples) < int(self.max_sec * SAMPLE_HZ * 2) + 100:
                self.samples.append((float(now), s, st))
            flags = flags or {}
            for key, label in (("guard", "guard"), ("brake", "brake"),
                               ("capped", "capped")):
                val = bool(flags.get(key))
                if bool(self._last_flags.get(key, False)) != val:
                    self._last_flags[key] = val
                    if val:
                        self.events.append({"t": round(float(now) - self.t0, 2),
                                            "ev": label})

    def stop(self, now):
        """停止并生成 doc；没在跑时返回上一次生成的 doc。

        注意：到上限自动停时 running 已经是 False，但 doc 还没生成，
        所以这里不能只在 running=True 时 build。
        """
        with self.lock:
            self.running = False
            if self._doc is None and self.samples:
                self._doc = self._build_doc_locked(now)
            return self._doc

    def need_autosave(self):
        with self.lock:
            return bool(self.auto_stopped and not self.saved and not self.running)

    def take_auto_doc(self, now):
        """只给「到上限自动停」的录制生成 doc；新录制已开始时返回 None。

        自动保存线程和「用户马上又点开始录制」可能并发，不能无条件 stop()
        否则会把刚开始的新录制掐掉。
        """
        with self.lock:
            if not self.auto_stopped or self.running:
                return None
            if self._doc is None and self.samples:
                self._doc = self._build_doc_locked(now)
            return self._doc

    def mark_saved(self, ok=True, err="", name=None):
        with self.lock:
            if name is not None and self.name != str(name):
                # 保存期间已经开始了另一段录制：不要把状态写到新录制上
                return False
            self.saved = bool(ok)
            self.auto_stopped = False
            if ok and self._doc:
                self.last_saved = self._doc.get("name", "")
            if not ok:
                self.last_error = str(err)
            return True

    def status(self):
        with self.lock:
            return {
                "running": bool(self.running),
                "name": self.name,
                "elapsed": (round(time.monotonic() - self.t0, 1)
                            if self.running else 0.0),
                "samples": len(self.samples),
                "max_sec": round(self.max_sec, 1),
                "auto_stopped": bool(self.auto_stopped),
                "saved": bool(self.saved),
                "last_saved": self.last_saved,
                "last_error": self.last_error,
            }

    # ---- 内部 ----
    def _build_doc_locked(self, now):
        if not self.samples:
            return None
        last_t, last_s, last_st = self.samples[-1]
        end_t = max(float(now), float(last_t) + 0.001)
        # 到上限自动停时，后台线程可能晚 1s 才来落盘；不要把多出来的时间算进去
        end_t = min(end_t, self.t0 + self.max_sec)
        samples = list(self.samples)
        samples.append((end_t, last_s, last_st))
        runs = rle_samples(samples)
        # 原始抖动也留在动作表里：回放时由「剔除抖动」开关决定跳不跳，
        # 不再在录制阶段丢数据。段数太多时才退回过滤版。
        blocks, seg_warn = segment(runs, min_action=0.0, min_pause=0.0)
        blocks_mode = "full"
        if len(blocks) > MAX_BLOCKS:
            filtered, filt_warn = segment(runs)
            if filtered:
                blocks, seg_warn = filtered, filt_warn
                blocks_mode = "filtered"
        warnings = (segment_warnings(seg_warn)
                    + event_warnings(self.events)
                    + block_warnings(blocks))
        if blocks_mode == "filtered":
            warnings.append(
                "原始碎片超过 %d 段，动作表已剔除抖动（原始采样仍完整保留）"
                % MAX_BLOCKS)
        seg = seg_meta(seg_warn, keep_short=(blocks_mode == "full"))
        seg["blocks_mode"] = blocks_mode
        return {
            "version": 1,
            "name": self.name,
            "created_at": self.created_at,
            "duration": round(sum(float(r[0]) for r in runs), 2),
            "raw": [[round(float(r[0]), 3), int(r[1]), round(float(r[2]), 1)]
                    for r in runs],
            "blocks": blocks,
            "drop_jitter": True,
            "seg": seg,
            "events": list(self.events),
            "warnings": warnings,
            "meta": dict(self._meta),
            "source": "racecar_web",
        }


# ---------------------------------------------------------------------------
# 回放
# ---------------------------------------------------------------------------
class ReplayPlayer:
    """服务端回放线程。

    bridge 需要提供：
      begin_script() / script_command(token, lin, ang) / end_script(token)
      stop_command() / invalidate_script() / brake_now()
      path_blocked(fwd) / subscribers() / available / _scan_time
      lookup_2d(parent, child)
    （racecar_web.RosBridge 已实现；测试里用 FakeBridge。）
    """

    def __init__(self, bridge, max_sec=120.0, pause_max_sec=60.0):
        self.bridge = bridge
        self.max_sec = float(max_sec)
        self.pause_max_sec = float(pause_max_sec)
        self.lock = threading.Lock()
        self.thread = None
        self.token = 0
        self.stop_ev = threading.Event()
        self.resume_ev = threading.Event()
        self.user_pause = False
        self.takeover = False
        self.state = "idle"
        self.reason = ""
        self._steps = []
        self._total = 0.0
        self._from = 1
        self._to = 1
        self._block_total = 0
        self._scale = 1.0
        self._include_gap = False
        self.on_block = "pause"
        self.beat_timeout = 3.0
        self.last_beat = 0.0
        self.started_at = 0.0
        self._finished = False
        self._aborted = False
        self._start_pose = None
        self._end_pose = None
        self._log = []
        self._status = {}

    # ---- 对外 ----
    def _running_locked(self):
        t = self.thread
        return bool(t is not None and t.is_alive()
                    and self.state in ("playing", "paused_user",
                                       "paused_obstacle", "stopping",
                                       "aborting"))

    def running(self):
        with self.lock:
            return self._running_locked()

    def start(self, blocks, from_i=1, to_i=None, time_scale=1.0,
              on_block="pause", beat_timeout=3.0, include_first_gap=False,
              name="", forced=False, drop_jitter=None):
        # drop_jitter 是给 daemon 代理用的：它自己会读文件并剔除抖动。
        # 进程内回放由调用方先 filter_jitter 过，这里收到也不重复处理。
        steps, total, move_total, gap_total, fi, ti, scale = build_timeline(
            blocks, from_i, to_i, time_scale, include_first_gap)
        if total > self.max_sec + 1e-6:
            raise ValueError("总时长 %.1fs 超过上限 %.0fs，请用局部运行"
                             % (total, self.max_sec))
        if on_block not in ("pause", "abort", "auto"):
            on_block = "pause"
        try:
            beat = float(beat_timeout)
        except (TypeError, ValueError):
            beat = 3.0
        beat = clamp(beat, 0.0, 60.0)
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                raise RuntimeError("已经在回放")
            self._steps = steps
            self._total = total
            self._from = fi
            self._to = ti
            # 段号沿用完整动作表的下标，剔除抖动不会让「第 5/12 段」错位。
            self._block_total = ti - fi + 1
            self._scale = scale
            self._include_gap = bool(include_first_gap)
            self.on_block = on_block
            self.beat_timeout = beat
            self.last_beat = time.monotonic()
            self.user_pause = False
            self.takeover = False
            self.stop_ev.clear()
            self.resume_ev.clear()
            self._finished = False
            self._aborted = False
            self._log = []
            self._start_pose = self._pose()
            self._end_pose = None
            self.state = "playing"
            self.reason = ""
            self.started_at = time.monotonic()
            self._status = {
                "running": True,
                "state": "playing",
                "reason": "",
                "name": str(name or ""),
                "from": fi,
                "to": ti,
                "block": fi,
                "block_total": self._block_total,
                "phase": "gap",
                "elapsed": 0.0,
                "total": round(total, 2),
                "progress": 0.0,
                "on_block": on_block,
                "beat_timeout": round(beat, 1),
                "forced": bool(forced),
            }
            self._log_msg("开始：第 %d–%d 段，共 %.1fs，遇障=%s，断线=%s%s"
                          % (fi, ti, total, on_block,
                             ("关闭" if beat <= 0 else "%.0fs" % beat),
                             "（已跳过预检）" if forced else ""))
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()
        return {"name": str(name or ""),
                "from": fi, "to": ti, "blocks": self._block_total,
                "total": round(total, 2),
                "move_total": round(move_total, 2),
                "gap_total": round(gap_total, 2),
                "scale": round(scale, 2),
                "on_block": on_block,
                "beat_timeout": round(beat, 1)}

    def stop(self, reason="用户停止"):
        with self.lock:
            t = self.thread
            was = self._running_locked()
            self.reason = str(reason)
            if was and self.state not in ("aborted",):
                self.state = "stopping"
                self._status["state"] = "stopping"
                self._status["reason"] = self.reason
            self.stop_ev.set()
            self._log_msg("停止：%s" % reason)
        if t is not None and t.is_alive():
            t.join(timeout=2.2)
        if t is not None and t.is_alive():
            self.force_stop(reason, brake=True)
        return True

    def abort(self, reason="手动接管", takeover=True):
        """立即交出控制权；takeover=True 时不做最后的点刹/回中。"""
        with self.lock:
            self.takeover = bool(takeover)
            self._aborted = True
            self.reason = str(reason)
            self.state = "aborting"
            self._status["state"] = "aborting"
            self._status["reason"] = self.reason
            self.stop_ev.set()
            self._log_msg("中止：%s" % reason)
        try:
            self.bridge.invalidate_script()
            if not takeover:
                self.bridge.stop_command()
        except Exception:  # noqa: BLE001
            pass

    def force_stop(self, reason="强制停止", brake=True):
        """给 _tick 的脚本看门狗用：只发信号，不阻塞。"""
        with self.lock:
            if self.takeover:
                # 人已经接管了，别把 takeover 清掉再补一脚刹车/中位
                return
            self._aborted = True
            self.reason = str(reason)
            self.state = "aborting"
            self._status["state"] = "aborting"
            self._status["reason"] = self.reason
            self.stop_ev.set()
            self._log_msg("强制停止：%s" % reason)
        try:
            self.bridge.invalidate_script()
            if brake:
                self.bridge.brake_now()
                self.bridge.stop_command()
        except Exception:  # noqa: BLE001
            pass

    def pause(self):
        with self.lock:
            if self.state != "playing":
                return False, "当前不在回放中"
            self.user_pause = True
            self.state = "paused_user"
            self.reason = "手动暂停"
            self._status["state"] = "paused_user"
            self._status["reason"] = self.reason
            self._log_msg("手动暂停")
        return True, ""

    def resume(self):
        with self.lock:
            st = self.state
        if st == "paused_user":
            with self.lock:
                self.user_pause = False
                self.state = "playing"
                self.reason = ""
                self._status["state"] = "playing"
                self._status["reason"] = ""
                self.resume_ev.set()
            self._log_msg("继续")
            return True, ""
        if st == "paused_obstacle":
            try:
                blocked = self.bridge.path_blocked(self._current_fwd())
            except Exception:  # noqa: BLE001
                blocked = None
            if blocked:
                return False, "前方还有障碍，不能继续"
            with self.lock:
                self.state = "playing"
                self.reason = ""
                self._status["state"] = "playing"
                self._status["reason"] = ""
                self.resume_ev.set()
            self._log_msg("障碍已清，继续")
            return True, ""
        return False, "当前不在暂停状态"

    def beat(self):
        with self.lock:
            if not self._running_locked():
                return False
            self.last_beat = time.monotonic()
            return True

    def status(self, light=False):
        with self.lock:
            st = dict(self._status)
            st.update({
                "state": self.state,
                "reason": self.reason,
                "running": self._running_locked(),
                "on_block": self.on_block,
                "beat_timeout": round(self.beat_timeout, 1),
                "last_beat_age": (round(time.monotonic() - self.last_beat, 2)
                                  if (self.beat_timeout > 0 and self.last_beat
                                      and self._running_locked())
                                  else None),
                "log": list(self._log[-30:]),
            })
            if self._start_pose:
                st["start_pose"] = self._pose_dict(self._start_pose)
            if self._end_pose:
                st["end_pose"] = self._pose_dict(self._end_pose)
                if (self._start_pose and self._end_pose
                        and self._start_pose[0] == self._end_pose[0]):
                    dx = self._end_pose[1] - self._start_pose[1]
                    dy = self._end_pose[2] - self._start_pose[2]
                    dyaw = math.degrees(self._end_pose[3] - self._start_pose[3])
                    dyaw = (dyaw + 180.0) % 360.0 - 180.0
                    st["travel"] = round(math.hypot(dx, dy), 3)
                    st["dyaw"] = round(dyaw, 1)
        if light:
            keys = ("running", "state", "reason", "name", "from", "to",
                    "block", "block_total", "elapsed", "total", "progress",
                    "on_block", "beat_timeout", "last_beat_age", "phase",
                    "speed", "steer", "forced")
            return {k: st.get(k) for k in keys}
        return st

    # ---- 线程 ----
    def _run(self):
        bridge = self.bridge
        token = 0
        final_brake = True
        try:
            token = bridge.begin_script()
            with self.lock:
                self.token = token
            consumed = 0.0
            last_health = 0.0
            zero_subs = 0
            for step in self._steps:
                if self.stop_ev.is_set():
                    break
                idx = int(step["block"])
                phase = step["kind"]
                self._set_status(block=idx, phase=phase,
                                 speed=step.get("speed", 0) if phase == "move" else 0,
                                 steer=step.get("steer", 0) if phase == "move" else 0)
                deadline = time.monotonic() + float(step["dur"])
                while True:
                    now = time.monotonic()
                    if self.stop_ev.is_set():
                        break
                    # 断线心跳
                    if (self.beat_timeout > 0
                            and now - self.last_beat > self.beat_timeout):
                        self._abort_in_thread("网页断线", brake=True)
                        final_brake = not self.takeover
                        break
                    # 硬件健康：每 0.5s 查一次
                    if now - last_health > 0.5:
                        last_health = now
                        if not getattr(bridge, "available", True):
                            self._abort_in_thread("ROS 不可用", brake=True)
                            final_brake = True
                            break
                        try:
                            if bridge.subscribers() <= 0:
                                # DDS 偶尔会抖一下；连续两次 0（约 1s）才算真掉
                                zero_subs += 1
                                if zero_subs >= 2:
                                    self._abort_in_thread("底盘驱动掉了", brake=True)
                                    final_brake = True
                                    break
                            else:
                                zero_subs = 0
                        except Exception:  # noqa: BLE001
                            pass
                        ts = getattr(bridge, "_scan_time", 0) or 0
                        if ts and time.time() - ts > 0.8:
                            self._abort_in_thread("激光停发", brake=True)
                            final_brake = True
                            break
                    # 暂停 / 避障
                    paused_reason = None
                    if self.user_pause:
                        paused_reason = "手动暂停"
                    elif phase == "move" and abs(int(step.get("speed", 0))) > 1:
                        try:
                            blocked = bridge.path_blocked(int(step["speed"]) > 0)
                        except Exception:  # noqa: BLE001
                            blocked = None
                        if blocked:
                            why = blocked.get("why") or "前方障碍"
                            if self.on_block == "abort":
                                self._abort_in_thread("避障拦停：" + str(why),
                                                      brake=True)
                                final_brake = True
                                break
                            paused_reason = "避障暂停：" + str(why)
                            self._set_status(guard=blocked)
                    if paused_reason:
                        if self.state != "paused_obstacle" or self.user_pause:
                            st = ("paused_user" if self.user_pause
                                  else "paused_obstacle")
                            self._set_state(st, paused_reason)
                        self._cmd(1500.0, 90.0, token)
                        pause_t0 = time.monotonic()
                        resumed = self._wait_pause(step, token, pause_t0)
                        deadline += time.monotonic() - pause_t0
                        if not resumed:
                            if self.takeover:
                                final_brake = False
                            break
                        self._set_state("playing", "")
                        continue
                    remain = deadline - now
                    if remain <= 0:
                        break
                    if phase == "gap":
                        ok = self._cmd(1500.0, 90.0, token)
                    else:
                        ok = self._cmd(1500.0 + int(step["speed"]),
                                       90.0 + float(step["steer"]), token)
                    if not ok:
                        # token 被作废：可能是手动接管，也可能是 _tick 的脚本看门狗。
                        # 看门狗已经设了 stop_ev，不要把它误记成「手动接管」。
                        if self.stop_ev.is_set():
                            break
                        self._takeover_in_thread("手动接管")
                        final_brake = False
                        break
                    consumed += min(SAMPLE_MIN_SEC, remain)
                    self._set_status(elapsed=round(now - self.started_at, 2),
                                     progress=(round(min(1.0, consumed / self._total), 3)
                                               if self._total > 0 else 1.0))
                    time.sleep(min(SAMPLE_MIN_SEC, remain))
                if self.stop_ev.is_set():
                    break
            else:
                self._finished = True
        except Exception as exc:  # noqa: BLE001
            self._abort_in_thread("回放出错：%s" % exc, brake=True)
            final_brake = True
        finally:
            if final_brake and not self.takeover:
                self._brake_and_neutral(token)
            try:
                self.bridge.end_script(token)
            except Exception:  # noqa: BLE001
                pass
            end_pose = self._pose()
            with self.lock:
                self._end_pose = end_pose
                if self._aborted or self.stop_ev.is_set():
                    if self.state not in ("aborted",):
                        self.state = "aborted"
                    if not self.reason:
                        self.reason = "已停止"
                else:
                    self.state = "done"
                    self.reason = "完成"
                self._status["state"] = self.state
                self._status["reason"] = self.reason
                self._status["running"] = False
                if self.state == "done" and self._total > 0:
                    self._status["progress"] = 1.0
                self._log_msg("结束：%s" % self.reason)

    def _wait_pause(self, step, token, pause_t0):
        """返回 True=继续，False=停止/接管/超时。"""
        auto_clear_since = None
        was_blocked = False
        hits = []
        fwd = int(step.get("speed", 0)) > 0
        while not self.stop_ev.is_set():
            now = time.monotonic()
            # 暂停期间也必须持续喂脚本看门狗，否则 0.4s 后会被当成线程卡死
            self._cmd(1500.0, 90.0, token)
            # 暂停时车虽然停着，但「自动继续」会自己起步；网页断了就不能恢复。
            if (self.beat_timeout > 0 and self.last_beat
                    and now - self.last_beat > self.beat_timeout):
                self._abort_in_thread("网页断线（暂停等待中）", brake=True)
                return False
            if self.user_pause:
                if self.resume_ev.wait(0.1):
                    self.resume_ev.clear()
                    if self.user_pause:
                        continue
                    return True
            else:
                try:
                    blocked = self.bridge.path_blocked(fwd)
                except Exception:  # noqa: BLE001
                    blocked = None
                if blocked is None:
                    was_blocked = False
                    if self.on_block == "auto":
                        if auto_clear_since is None:
                            auto_clear_since = now
                        elif now - auto_clear_since >= 1.0:
                            return True
                    else:
                        if self.resume_ev.wait(0.1):
                            self.resume_ev.clear()
                            return True
                else:
                    auto_clear_since = None
                    if self.on_block == "auto" and not was_blocked:
                        hits.append(now)
                        hits = [t for t in hits if now - t <= 10.0]
                        if len(hits) >= 3:
                            self._abort_in_thread("避障反复拦停（10s 内 3 次）",
                                                  brake=True)
                            return False
                    was_blocked = True
                    self.resume_ev.wait(0.1)
            if now - pause_t0 > self.pause_max_sec:
                self._abort_in_thread("暂停超过 %.0fs" % self.pause_max_sec,
                                      brake=True)
                return False
        return False

    def _cmd(self, lin, ang, token):
        try:
            return bool(self.bridge.script_command(token, lin, ang))
        except Exception:  # noqa: BLE001
            return False

    def _brake_and_neutral(self, token):
        try:
            # 收尾期间如果人接管了，不能再发中位/stop_command 把人的指令盖掉
            if self.takeover:
                return
            self.bridge.script_command(token, 1500.0, 90.0)
            if self.takeover:
                return
            self.bridge.brake_now()
            # 用网页「主动刹车」里配的时长，再留 0.25s 让反向脉冲发完
            wait = float(getattr(self.bridge, "brake_sec", 0.3) or 0.3) + 0.25
            t0 = time.monotonic()
            while time.monotonic() - t0 < wait:
                if self.takeover:
                    return
                self.bridge.script_command(token, 1500.0, 90.0)
                time.sleep(0.05)
            if self.takeover:
                return
            self.bridge.script_command(token, 1500.0, 90.0)
        except Exception:  # noqa: BLE001
            pass
        finally:
            if not self.takeover:
                try:
                    self.bridge.stop_command()
                except Exception:  # noqa: BLE001
                    pass

    # ---- 状态 ----
    def _set_status(self, **kw):
        with self.lock:
            self._status.update(kw)

    def _set_state(self, state, reason=""):
        with self.lock:
            self.state = state
            self.reason = reason
            self._status["state"] = state
            self._status["reason"] = reason
            if state == "playing":
                self._status["running"] = True

    def _abort_in_thread(self, reason, brake=True):
        with self.lock:
            self._aborted = True
            self.reason = str(reason)
            self.state = "aborting"
            self._status["state"] = "aborting"
            self._status["reason"] = self.reason
            self.stop_ev.set()
            self._log_msg("中止：%s" % reason)
        if not brake:
            self.takeover = True

    def _takeover_in_thread(self, reason):
        with self.lock:
            self._aborted = True
            self.takeover = True
            self.reason = str(reason)
            self.state = "aborted"
            self._status["state"] = "aborted"
            self._status["reason"] = self.reason
            self.stop_ev.set()
            self._log_msg("中止：%s" % reason)

    def _current_fwd(self):
        # _steps 在 start() 之后就不再变，读取不需要锁
        for step in self._steps:
            if step.get("kind") == "move" and abs(int(step.get("speed", 0))) > 1:
                return int(step["speed"]) > 0
        return True

    def _pose(self):
        for parent in ("odom", "map"):
            try:
                p = self.bridge.lookup_2d(parent, "base_footprint")
            except Exception:  # noqa: BLE001
                p = None
            if p:
                return (parent, float(p[0]), float(p[1]), float(p[2]))
        return None

    @staticmethod
    def _pose_dict(p):
        return {"frame": p[0], "x": round(p[1], 3), "y": round(p[2], 3),
                "yaw": round(math.degrees(p[3]), 1)}

    def _log_msg(self, msg):
        line = "[%s] %s" % (time.strftime("%H:%M:%S"), msg)
        self._log.append(line)
        if len(self._log) > 80:
            del self._log[:-80]
        print("[replay] %s" % msg, flush=True)


# ---------------------------------------------------------------------------
# 文件名
# ---------------------------------------------------------------------------
def sanitize_name(name):
    name = str(name or "").strip()
    if name.lower().endswith(".json"):
        name = name[:-5]
    name = name.replace("..", "_")
    name = re.sub(r"[^\w\u4e00-\u9fff .\-]+", "_", name, flags=re.UNICODE)
    name = name.strip(" ._-")
    if not name:
        name = "rec_" + time.strftime("%Y%m%d_%H%M%S")
    return name[:48]
