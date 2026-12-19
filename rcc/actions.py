"""动作库本地工具：校验/分段/时间线，以及录制文档的导入导出转换。

算法与 car/teleop_record.py 保持一致，但不依赖车端文件或网络。
支持的输入：现代录制文档（blocks + raw）、纯 blocks 数组、旧版仅 raw
（RLE [[dt, speed, steer], ...]）或 samples（[[t, speed, steer], ...]）。
"""

import copy
import json
import math
import os
import re

SPEED_MIN, SPEED_MAX = -170, 180
STEER_LIMIT = 36.0
MIN_BLOCK_SEC = 0.05
MAX_BLOCK_SEC = 30.0
MAX_GAP_SEC = 30.0
MAX_BLOCKS = 500
MIN_ACTION_SEC = 0.12
MIN_PAUSE_SEC = 0.20
SCALE_MIN, SCALE_MAX = 0.25, 2.0
DEADZONE_PWM = 44


def _finite(value):
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def _clamp(value, low, high):
    return max(low, min(high, value))


def clamp_speed(value):
    if not _finite(value):
        return 0
    return int(round(_clamp(float(value), SPEED_MIN, SPEED_MAX)))


def clamp_steer(value):
    if not _finite(value):
        return 0.0
    return round(_clamp(float(value), -STEER_LIMIT, STEER_LIMIT), 1)


def sanitize_name(name, default="recording"):
    name = str(name or "").strip()
    if name.lower().endswith(".json"):
        name = name[:-5]
    name = name.replace("..", "_")
    name = re.sub(r"[^\w\u4e00-\u9fff .\-]+", "_", name, flags=re.UNICODE)
    name = name.strip(" ._-")
    return name[:48] or default


def _append_block(out, speed, steer, dur, gap):
    dur = float(dur)
    gap = float(gap)
    while dur > 1e-9:
        if out and out[-1]["speed"] == speed and out[-1]["steer"] == steer and gap <= 0.001:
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
    """清洗动作表，返回 (blocks, warnings, error)。"""
    warnings = []
    if not isinstance(blocks, list):
        return [], warnings, "blocks 不是数组"
    if len(blocks) > max_blocks * 4:
        return [], warnings, "动作太多（%d），先分段" % len(blocks)
    cleaned = []
    pending_gap = 0.0
    fixed = 0
    for i, raw in enumerate(blocks, 1):
        if not isinstance(raw, dict):
            return [], warnings, "第 %d 段不是对象" % i
        b = _block_aliases(raw)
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
        cd = _clamp(round(dur, 2), MIN_BLOCK_SEC, MAX_BLOCK_SEC)
        cg = _clamp(round(gap, 2), 0.0, MAX_GAP_SEC)
        if cs != int(round(speed)) or ct != round(steer, 1) \
                or abs(cd - round(dur, 2)) > 1e-6 or abs(cg - round(gap, 2)) > 1e-6:
            fixed += 1
        if cs == 0 and abs(ct) < 0.05:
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


def _block_aliases(raw):
    """兼容旧动作表字段名（lin/ang 为原始 PWM/舵角，duration/t 为时长）。"""
    if not isinstance(raw, dict):
        return {}
    b = dict(raw)
    if "speed" not in b:
        if "lin" in b:
            b["speed"] = float(b["lin"]) - 1500.0
        elif "pwm" in b:
            b["speed"] = float(b["pwm"]) - 1500.0
    if "steer" not in b and "ang" in b:
        b["steer"] = float(b["ang"]) - 90.0
    if "steer" not in b and "angle" in b:
        b["steer"] = b["angle"]
    if "dur" not in b:
        for key in ("duration", "sec", "t"):
            if key in b:
                b["dur"] = b[key]
                break
    if "gap" not in b:
        for key in ("pause", "delay", "wait"):
            if key in b:
                b["gap"] = b[key]
                break
    return b


def filter_jitter(blocks, min_action=MIN_ACTION_SEC, min_pause=MIN_PAUSE_SEC):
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
    total = 0.0
    first = True
    for b in blocks or []:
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
    n = len(blocks)
    if n == 0:
        raise ValueError("没有动作")
    try:
        fi = int(from_i)
        ti = int(to_i) if to_i is not None else n
        scale = float(time_scale)
    except (TypeError, ValueError) as exc:
        raise ValueError("from/to/scale 参数无效") from exc
    if not math.isfinite(scale):
        raise ValueError("时间倍率必须是有限数字")
    fi = max(1, min(n, fi))
    ti = max(1, min(n, ti))
    if fi > ti:
        raise ValueError("起点在终点之后")
    scale = _clamp(scale, SCALE_MIN, SCALE_MAX)
    steps = []
    total = move_total = gap_total = 0.0
    first = True
    for idx in range(fi, ti + 1):
        b = blocks[idx - 1]
        if b.get("_skip"):
            continue
        gap = max(0.0, float(b.get("gap", 0) or 0))
        if first and not include_first_gap:
            gap = 0.0
        first = False
        if gap > 0:
            dur = round(gap * scale, 3)
            if dur > 0:
                steps.append({"kind": "gap", "dur": dur, "block": idx})
                total += dur
                gap_total += dur
        dur = max(MIN_BLOCK_SEC, float(b.get("dur", 0) or 0))
        dur = round(dur * scale, 3)
        steps.append({"kind": "move", "dur": dur, "block": idx,
                      "speed": clamp_speed(b.get("speed", 0)),
                      "steer": clamp_steer(b.get("steer", 0))})
        total += dur
        move_total += dur
    return steps, round(total, 3), round(move_total, 3), round(gap_total, 3), fi, ti, scale


def timeline_summary(blocks, from_i=1, to_i=None, time_scale=1.0,
                     include_first_gap=False):
    steps, total, move_total, gap_total, fi, ti, scale = build_timeline(
        blocks, from_i, to_i, time_scale, include_first_gap)
    selected = []
    for j, b in enumerate(blocks[fi - 1:ti]):
        if not b.get("_skip"):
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
        warnings.append("剔除抖动后没有可执行动作：关闭剔除抖动或检查动作表")
    if short:
        warnings.append("第 %s 段时长 <0.10s，舵机/起步补偿可能来不及"
                        % ",".join(map(str, short[:8])))
    if deadzone:
        warnings.append("第 %s 段速度低于死区（<%d），回放时可能不动"
                        % (",".join(map(str, deadzone[:8])), DEADZONE_PWM))
    if pure_steer:
        warnings.append("含 %d 段只转向（车不走）" % len(pure_steer))
    if max(speeds, default=0) > 70 or min(speeds, default=0) < -70:
        warnings.append("有速度超过 ±70 PWM，先低速验证")
    return {
        "from": fi, "to": ti, "blocks": len(sblocks),
        "scale": round(scale, 2), "include_first_gap": bool(include_first_gap),
        "total": round(total, 2), "move_total": round(move_total, 2),
        "gap_total": round(gap_total, 2),
        "max_speed": max(speeds, default=0),
        "min_speed": min(speeds, default=0),
        "max_steer": round(max((abs(x) for x in steers), default=0.0), 1),
        "min_abs_speed": min(nz) if nz else 0,
        "deadzone_blocks": len(deadzone),
        "pure_steer_blocks": len(pure_steer),
        "warnings": warnings, "steps": steps,
    }


# ---- 旧格式：RLE / 采样重建 -------------------------------------------------

def _quant_state(speed, steer):
    s = clamp_speed(speed)
    t = clamp_steer(steer)
    if abs(s) <= 1.0 and abs(t) <= 1.0:
        return 0, 0.0
    if s != 0:
        q = max(5, int(round(abs(s) / 5.0)) * 5)
        s = clamp_speed(q if s > 0 else -q)
    if t != 0:
        q = max(2, int(round(abs(t) / 2.0)) * 2)
        t = clamp_steer(q if t > 0 else -q)
    return s, t


def _merge_same(groups):
    out = []
    for g in groups:
        if out and out[-1][0] == g[0] and out[-1][1] == g[1]:
            out[-1] = (g[0], g[1], out[-1][2] + g[2])
        else:
            out.append(g)
    return out


def segment(runs, max_block=MAX_BLOCK_SEC, max_gap=MAX_GAP_SEC,
            min_action=MIN_ACTION_SEC, min_pause=MIN_PAUSE_SEC):
    groups = []
    for item in runs or []:
        try:
            dt, s, st = item[0], item[1], item[2]
        except (TypeError, IndexError):
            continue
        if not all(_finite(v) for v in (dt, s, st)):
            continue
        dt = float(dt)
        if dt <= 0:
            continue
        qs, qt = _quant_state(s, st)
        groups.append((qs, qt, dt))
    groups = _merge_same(groups)
    min_action = max(0.0, float(min_action or 0.0))
    min_pause = max(0.0, float(min_pause or 0.0))
    for _ in range(1000):
        groups = _merge_same(groups)
        if len(groups) <= 1:
            break
        changed = False
        for i, (qs, qt, dt) in enumerate(groups):
            neutral = qs == 0 and qt == 0
            limit = min_pause if neutral else min_action
            if dt >= limit:
                continue
            if neutral:
                if (0 < i < len(groups) - 1
                        and groups[i - 1][0] == groups[i + 1][0]
                        and groups[i - 1][1] == groups[i + 1][1]):
                    prev, nxt = groups[i - 1], groups[i + 1]
                    groups[i - 1] = (prev[0], prev[1], prev[2] + dt + nxt[2])
                    del groups[i:i + 2]
                else:
                    del groups[i]
            else:
                del groups[i]
            changed = True
            break
        if not changed:
            break
    blocks = []
    pending_gap = 0.0
    for qs, qt, dt in groups:
        if qs == 0 and qt == 0:
            if blocks:
                pending_gap += dt
        else:
            if (blocks and blocks[-1]["speed"] == qs
                    and blocks[-1]["steer"] == qt and pending_gap <= 0.001):
                blocks[-1]["dur"] += dt
            else:
                blocks.append({"speed": qs, "steer": qt, "dur": dt, "gap": pending_gap})
            pending_gap = 0.0
    out = []
    for b in blocks:
        gap = min(float(b["gap"]), max_gap)
        dur = float(b["dur"])
        first = True
        while dur > max_block + 1e-9:
            out.append({"speed": b["speed"], "steer": b["steer"],
                        "dur": float(max_block), "gap": gap if first else 0.0})
            first = False
            dur -= max_block
        out.append({"speed": b["speed"], "steer": b["steer"],
                    "dur": dur, "gap": gap if first else 0.0})
    return [{"id": i, "gap": round(max(0.0, b["gap"]), 2),
             "speed": clamp_speed(b["speed"]), "steer": clamp_steer(b["steer"]),
             "dur": round(max(MIN_BLOCK_SEC, b["dur"]), 2)}
            for i, b in enumerate(out, 1)]


def _raw_entry(entry):
    """读取一条旧采样/run，返回 (t_or_dt, speed, steer) 或 None。"""
    if isinstance(entry, dict):
        t = entry.get("dt", entry.get("dur", entry.get("duration",
                    entry.get("t", entry.get("time")))))
        if "speed" in entry:
            speed = entry["speed"]
        elif "lin" in entry:
            speed = entry["lin"]
        elif "linear" in entry:
            speed = entry["linear"]
        else:
            speed = 0
        if "steer" in entry:
            steer = entry["steer"]
        elif "ang" in entry:
            steer = entry["ang"]
        elif "angle" in entry:
            steer = entry["angle"]
        else:
            steer = 0
    elif isinstance(entry, (list, tuple)) and len(entry) >= 3:
        t, speed, steer = entry[0], entry[1], entry[2]
    else:
        return None
    if not all(_finite(v) for v in (t, speed, steer)):
        return None
    return float(t), float(speed), float(steer)


def _normalize_runs(items, samples=False):
    parsed = [p for p in (_raw_entry(x) for x in (items or [])) if p is not None]
    if not parsed:
        return []
    # 旧文件可能直接存原始 PWM/舵角（lin~1500, ang~90），统一转成偏移。
    raw_values = any(abs(s) > 250 or abs(st) > 50 for _, s, st in parsed)
    if raw_values:
        parsed = [(t, clamp_speed(s - 1500.0), clamp_steer(st - 90.0))
                  for t, s, st in parsed]
    if samples:
        runs = []
        for i in range(len(parsed) - 1):
            t0, s, st = parsed[i]
            t1 = parsed[i + 1][0]
            dt = t1 - t0
            if dt > 0:
                runs.append([dt, clamp_speed(s), clamp_steer(st)])
        return runs
    return [[max(0.0, t), clamp_speed(s), clamp_steer(st)]
            for t, s, st in parsed if t > 0]


def parse_document(data, name=None, notes=None):
    """把任意受支持的录制 JSON 规范化为现代 v1 文档；失败抛 ValueError。"""
    if isinstance(data, list):
        doc = {"blocks": data}
    elif isinstance(data, dict):
        doc = copy.deepcopy(data)
    else:
        raise ValueError("录制文件应为 JSON 对象或动作数组")
    warnings = []
    blocks_src = doc.get("blocks")
    if blocks_src is None:
        blocks_src = doc.get("actions")
    legacy = False
    if not isinstance(blocks_src, list) or not blocks_src:
        raw = doc.get("raw")
        samples = doc.get("samples")
        if isinstance(raw, list) and raw:
            runs = _normalize_runs(raw, samples=False)
            blocks_src = segment(runs, min_action=0.0, min_pause=0.0)
            legacy = True
            warnings.append("已从旧格式 raw 重建动作表")
        elif isinstance(samples, list) and samples:
            runs = _normalize_runs(samples, samples=True)
            blocks_src = segment(runs, min_action=0.0, min_pause=0.0)
            legacy = True
            warnings.append("已从旧格式 samples 重建动作表")
        else:
            blocks_src = []
    blocks, vwarn, err = validate_blocks(blocks_src)
    if err:
        raise ValueError(err)
    warnings.extend(w for w in vwarn if w not in warnings)
    doc["version"] = 1
    doc["blocks"] = blocks
    if name is not None:
        doc["name"] = sanitize_name(name)
    elif doc.get("name"):
        doc["name"] = sanitize_name(doc["name"])
    if notes is not None:
        doc["notes"] = str(notes)[:2000]
    old_warnings = doc.get("warnings")
    merged = list(old_warnings) if isinstance(old_warnings, list) else []
    for w in warnings:
        if w not in merged:
            merged.append(w)
    doc["warnings"] = merged
    if legacy:
        doc["legacy_converted"] = True
    if not isinstance(doc.get("drop_jitter"), bool):
        doc["drop_jitter"] = True
    return doc


def describe_document(doc):
    blocks = doc.get("blocks") if isinstance(doc, dict) else None
    if not isinstance(blocks, list):
        blocks = []
    return {
        "blocks": len(blocks),
        "duration": blocks_total(blocks, include_first_gap=False),
        "move_total": blocks_total([b for b in blocks if isinstance(b, dict)],
                                   include_first_gap=False),
        "drop_jitter": bool(doc.get("drop_jitter", True)) if isinstance(doc, dict) else True,
        "has_raw": bool(isinstance(doc, dict) and doc.get("raw")),
        "edited": bool(doc.get("edited")) if isinstance(doc, dict) else False,
    }


def load_json_file(path):
    expanded = os.path.expanduser(str(path))
    try:
        with open(expanded, "r", encoding="utf-8-sig") as fh:
            data = json.load(fh)
    except OSError as exc:
        raise RuntimeError("读不到文件 %s：%s" % (path, exc)) from exc
    except ValueError as exc:
        raise ValueError("文件不是有效 JSON：%s" % (path,)) from exc
    return data


def write_json_file(path, doc):
    expanded = os.path.expanduser(str(path))
    parent = os.path.dirname(os.path.abspath(expanded))
    try:
        if parent:
            os.makedirs(parent, exist_ok=True)
        tmp = expanded + ".tmp"
        with open(tmp, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(doc, fh, ensure_ascii=False, indent=2, allow_nan=False)
            fh.write("\n")
        os.replace(tmp, expanded)
    except OSError as exc:
        raise RuntimeError("写不到文件 %s：%s" % (path, exc)) from exc
    return expanded
