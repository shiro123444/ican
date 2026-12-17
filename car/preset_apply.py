#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""参数预设管理（车端，纯标准库 + PyYAML）。

一个“预设”= 三样东西，必须一起切，否则就是假预设：
  1. src/racecar/config/nav_ThetaStar.yaml   （Nav2/AMCL/代价地图参数）
  2. src/racecar/config/tuning.json          （驱动舵机增益、scan_delay）
  3. presets/<id>.yaml                       （本文件就是第 1 项的完整副本）

为什么不做运行时热切换：
  * 驱动 navigation_steering_scale 只在节点构造时读一次；
  * AMCL 的 scan_topic / transform_tolerance、costmap 的 inflation_radius 都是启动期参数；
  * 只热改一半会出现“速度是新值、增益还是旧值”的危险中间态。
所以 apply 只写文件并标记 pending，重启 nav 后才真正生效。

目录（车端 ~/racecar）：
  presets/
    index.json          预设索引（运行时数据，部署不会覆盖）
    state.json          当前生效档 / 待重启状态
    factory_nav.yaml    内置出厂档（只读）
    tuned_nav.yaml      自定义档（可以有很多个 <id>.yaml）
    backups/<时间戳>/   每次 apply 前的 nav yaml + tuning.json 备份
  preset_apply.py       本文件
  src/racecar/config/nav_ThetaStar.yaml
  src/racecar/config/tuning.json
  src/racecar/launch/Run_car.launch.py   （需要读 tuning.json，见 --fix-launch）

用法（在车上）：
  python3 preset_apply.py list
  python3 preset_apply.py diff tuned
  python3 preset_apply.py apply tuned
  python3 preset_apply.py create --label "慢速对照" --from factory
  python3 preset_apply.py update tuned
  python3 preset_apply.py rename tuned --label "新名字" --note "备注"
  python3 preset_apply.py delete tuned
  python3 preset_apply.py rollback
  python3 preset_apply.py verify tuned
  python3 preset_apply.py fix-launch [--dry]

web 端（racecar_web.py）直接 import 本文件调用这些函数，行为与 CLI 完全一致。
"""
import argparse
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time

try:
    import motion_math as MM
except Exception:  # noqa: BLE001
    MM = None

try:
    import yaml
except Exception:  # pragma: no cover - ROS 环境一定有
    yaml = None

HERE = os.path.dirname(os.path.abspath(__file__))

DEFAULT_STEERING_SCALE = 1300.0
DEFAULT_SCAN_DELAY = 0.15
MAX_PRESETS = 20
MAX_LABEL = 20
KEEP_BACKUPS = 10

# 预设之间允许不同的键（dotted path -> 中文说明）。用于 diff / 校验。
KNOB_PATHS = [
    ("controller_server.ros__parameters.FollowPath.desired_linear_vel", "线速度 m/s"),
    ("controller_server.ros__parameters.FollowPath.lookahead_dist", "前视 m"),
    ("controller_server.ros__parameters.FollowPath.min_lookahead_dist", "最小前视 m"),
    ("controller_server.ros__parameters.FollowPath.max_lookahead_dist", "最大前视 m"),
    ("controller_server.ros__parameters.FollowPath.transform_tolerance", "控制器 TF 容差 s"),
    ("controller_server.ros__parameters.FollowPath.min_approach_linear_velocity", "到点最低速度 m/s"),
    ("controller_server.ros__parameters.FollowPath.use_collision_detection", "碰撞预测"),
    ("controller_server.ros__parameters.FollowPath.max_allowed_time_to_collision_up_to_carrot",
     "碰撞预测时长 s"),
    ("controller_server.ros__parameters.FollowPath.regulated_linear_scaling_min_speed",
     "弯道最低速度 m/s"),
    ("local_costmap.local_costmap.ros__parameters.inflation_layer.inflation_radius",
     "局部膨胀 m"),
    ("global_costmap.global_costmap.ros__parameters.inflation_layer.inflation_radius",
     "全局膨胀 m"),
    ("velocity_smoother.ros__parameters.max_velocity", "速度上限 [vx,vy,wz]"),
    ("velocity_smoother.ros__parameters.min_velocity", "速度下限 [vx,vy,wz]"),
    ("velocity_smoother.ros__parameters.max_accel", "加速度上限"),
    ("velocity_smoother.ros__parameters.max_decel", "减速度下限"),
]
KNOB_LABELS = dict(KNOB_PATHS)


class PresetError(Exception):
    """带 HTTP 语义的错误：400=参数错，409=状态冲突，404=不存在。"""

    def __init__(self, msg, code=400):
        super().__init__(msg)
        self.msg = msg
        self.code = code


# ---------------------------------------------------------------------------
# 路径 / 基础工具
# ---------------------------------------------------------------------------
def resolve_workspace(explicit=None):
    cands = []
    if explicit:
        cands.append(explicit)
    cands += [os.environ.get("RACECAR_WS"), HERE, os.path.dirname(HERE)]
    for c in cands:
        if not c:
            continue
        if os.path.isdir(os.path.join(c, "src", "racecar", "config")):
            return os.path.abspath(c)
    return os.path.abspath(explicit or HERE)


def paths(ws):
    cfg = os.path.join(ws, "src", "racecar", "config")
    return {
        "ws": ws,
        "config": cfg,
        "nav": os.path.join(cfg, "nav_ThetaStar.yaml"),
        "tuning": os.path.join(cfg, "tuning.json"),
        "trim": os.path.join(ws, "steer_trim.json"),
        "driver_cpp": os.path.join(
            ws, "src", "racecar_driver", "src", "racecar_driver_node.cpp"),
        "launch": os.path.join(ws, "src", "racecar", "launch", "Run_car.launch.py"),
        "presets": os.path.join(ws, "presets"),
        "index": os.path.join(ws, "presets", "index.json"),
        "index_default": os.path.join(ws, "presets", "index.default.json"),
        "state": os.path.join(ws, "presets", "state.json"),
        "backups": os.path.join(ws, "presets", "backups"),
    }


def read_text(p):
    with open(p, "r", encoding="utf-8", newline="") as fh:
        return fh.read().replace("\r\n", "\n")


def write_text_atomic(p, text):
    """同目录临时文件 + os.replace；LF 换行。"""
    d = os.path.dirname(p) or "."
    os.makedirs(d, exist_ok=True)
    tmp = os.path.join(d, ".tmp_%s_%d" % (os.path.basename(p), os.getpid()))
    try:
        with open(tmp, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
            fh.flush()
            try:
                os.fsync(fh.fileno())
            except OSError:
                pass
        os.replace(tmp, p)
    finally:
        if os.path.exists(tmp):
            try:
                os.unlink(tmp)
            except OSError:
                pass


def write_json_atomic(p, obj):
    write_text_atomic(p, json.dumps(obj, ensure_ascii=False, indent=2) + "\n")


def md5_text(text):
    return hashlib.md5(text.encode("utf-8")).hexdigest()


def md5_file(p):
    try:
        return md5_text(read_text(p))
    except OSError:
        return None


def iso_now():
    return time.strftime("%Y-%m-%dT%H:%M:%S")


def stamp_now():
    return time.strftime("%Y%m%d_%H%M%S")


def rel(ws, p):
    try:
        return os.path.relpath(p, ws).replace("\\", "/")
    except ValueError:
        return p


# ---------------------------------------------------------------------------
# YAML：带重复键检测（出厂文件里 sigma_hit 就重复过）
# ---------------------------------------------------------------------------
def yaml_load(text):
    if yaml is None:
        raise PresetError("需要 PyYAML（ros humble 环境自带）")

    class _Loader(yaml.SafeLoader):
        pass

    def _cm(loader, node, deep=False):
        mapping = {}
        for k, v in node.value:
            key = loader.construct_object(k, deep=deep)
            if key in mapping:
                raise PresetError("YAML 重复键 %r（第 %d 行）" % (key, k.start_mark.line + 1))
            mapping[key] = loader.construct_object(v, deep=deep)
        return mapping

    _Loader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _cm)
    try:
        return yaml.load(text, Loader=_Loader)
    except PresetError:
        raise
    except Exception as exc:  # noqa: BLE001
        raise PresetError("YAML 解析失败：%s" % exc)


def flatten(obj, prefix=""):
    out = {}
    if isinstance(obj, dict):
        for k, v in obj.items():
            out.update(flatten(v, "%s.%s" % (prefix, k) if prefix else str(k)))
    else:
        out[prefix] = obj
    return out


def deep_get(d, dotted, default=None):
    cur = d
    for part in dotted.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return default
        cur = cur[part]
    return cur


# ---------------------------------------------------------------------------
# 索引 / 状态
# ---------------------------------------------------------------------------
def _default_index():
    now = iso_now()
    return {
        "version": 1,
        "updated": now,
        "presets": [
            {
                "id": "factory",
                "label": "出厂预设",
                "file": "factory_nav.yaml",
                "builtin": True,
                "steering_scale": 1300.0,
                "scan_delay": 0.15,
                "note": "出厂参数档，仅用于对照；速度 0.48 在底盘死区附近。",
                "created": now,
            },
            {
                "id": "tuned",
                "label": "自定义预设",
                "file": "tuned_nav.yaml",
                "builtin": False,
                "steering_scale": 280.0,
                "scan_delay": 0.15,
                "note": "0.60 m/s + 膨胀 0.35 + 碰撞预测；驱动增益 280。",
                "created": now,
            },
        ],
    }


def load_index(p, create=True):
    os.makedirs(p["presets"], exist_ok=True)
    if not os.path.exists(p["index"]):
        if os.path.exists(p["index_default"]):
            write_json_atomic(p["index"], json.loads(read_text(p["index_default"])))
        elif create:
            write_json_atomic(p["index"], _default_index())
        else:
            raise PresetError("没有预设索引：%s" % p["index"], 404)
    try:
        idx = json.loads(read_text(p["index"]))
    except Exception as exc:  # noqa: BLE001
        raise PresetError("index.json 损坏：%s" % exc, 500)
    idx.setdefault("version", 1)
    idx.setdefault("presets", [])
    return idx


def save_index(p, idx):
    idx["updated"] = iso_now()
    write_json_atomic(p["index"], idx)


def load_state(p):
    if not os.path.exists(p["state"]):
        return {"active": None, "applied_at": 0.0, "applied_at_iso": None,
                "applied_md5": None, "pending": True, "backup": None}
    try:
        st = json.loads(read_text(p["state"]))
    except Exception:  # noqa: BLE001
        return {"active": None, "applied_at": 0.0, "applied_at_iso": None,
                "applied_md5": None, "pending": True, "backup": None}
    st.setdefault("active", None)
    st.setdefault("applied_at", 0.0)
    st.setdefault("pending", True)
    return st


def save_state(p, st):
    write_json_atomic(p["state"], st)


def find_entry(idx, pid):
    for e in idx["presets"]:
        if e.get("id") == pid:
            return e
    raise PresetError("没有这个预设：%s" % pid, 404)


def preset_file(p, entry):
    return os.path.join(p["presets"], entry.get("file") or ("%s.yaml" % entry["id"]))


def preset_summary(fp):
    """给 web 列表用的几个关键值；解析失败就返回空。"""
    try:
        d = yaml_load(read_text(fp))
    except Exception:  # noqa: BLE001
        return {}
    return {
        "v": deep_get(d, "controller_server.ros__parameters.FollowPath.desired_linear_vel"),
        "look": deep_get(d, "controller_server.ros__parameters.FollowPath.lookahead_dist"),
        "inflation": deep_get(
            d, "global_costmap.global_costmap.ros__parameters.inflation_layer.inflation_radius"),
        "collision": deep_get(
            d, "controller_server.ros__parameters.FollowPath.use_collision_detection"),
    }


def slug_id(idx, label):
    base = "p_%s" % time.strftime("%Y%m%d_%H%M%S")
    used = {e.get("id") for e in idx["presets"]}
    cand = base
    n = 2
    while cand in used:
        cand = "%s_%d" % (base, n)
        n += 1
    return cand


# ---------------------------------------------------------------------------
# 校验
# ---------------------------------------------------------------------------
def validate_text(text, entry=None):
    """返回 {"errors": [...], "warnings": [...]}；errors 非空时不允许 apply。"""
    errors, warns = [], []
    entry = entry or {}
    try:
        d = yaml_load(text)
    except PresetError as exc:
        return {"errors": [str(exc.msg)], "warnings": []}
    if not isinstance(d, dict):
        return {"errors": ["YAML 顶层不是映射"], "warnings": []}

    def need(path):
        v = deep_get(d, path)
        if v is None:
            errors.append("缺少参数：%s" % path)
        return v

    defs = {
        "v": need("controller_server.ros__parameters.FollowPath.desired_linear_vel"),
        "look": need("controller_server.ros__parameters.FollowPath.lookahead_dist"),
        "min_look": need("controller_server.ros__parameters.FollowPath.min_lookahead_dist"),
        "max_look": need("controller_server.ros__parameters.FollowPath.max_lookahead_dist"),
        "min_app": need("controller_server.ros__parameters.FollowPath.min_approach_linear_velocity"),
        "scale_min": need("controller_server.ros__parameters.FollowPath."
                          "regulated_linear_scaling_min_speed"),
        "lc_inf": need("local_costmap.local_costmap.ros__parameters.inflation_layer.inflation_radius"),
        "gc_inf": need("global_costmap.global_costmap.ros__parameters.inflation_layer.inflation_radius"),
        "max_vel": need("velocity_smoother.ros__parameters.max_velocity"),
        "min_vel": need("velocity_smoother.ros__parameters.min_velocity"),
        "amcl_sigma": need("amcl.ros__parameters.sigma_hit"),
    }
    amcl_scan = need("amcl.ros__parameters.scan_topic")
    if errors:
        return {"errors": errors, "warnings": warns}

    try:
        nums = {k: (float(v) if k not in ("max_vel", "min_vel") else [float(x) for x in v])
                for k, v in defs.items()}
    except (TypeError, ValueError) as exc:
        return {"errors": ["参数类型不对：%s" % exc], "warnings": []}
    defs = nums

    if defs["v"] < 0.60:
        warns.append("线速度 %.2f m/s 低于底盘死区（PWM %d），车可能推不动"
                     % (defs["v"], int(1500 + defs["v"] * 100)))
    if defs["min_app"] < 0.60:
        warns.append("到点最低速度 %.2f m/s 在死区里，接近目标时可能停住" % defs["min_app"])
    if defs["scale_min"] < 0.60:
        warns.append("弯道最低速度 %.2f m/s 在死区里" % defs["scale_min"])
    if defs["lc_inf"] < 0.34 or defs["gc_inf"] < 0.34:
        warns.append("膨胀半径 %.2f/%.2f < 0.34，路径可能贴墙" % (defs["lc_inf"], defs["gc_inf"]))
    if len(defs["max_vel"]) != 3:
        errors.append("max_velocity 必须是 3 个数")
    if len(defs["min_vel"]) != 3:
        errors.append("min_velocity 必须是 3 个数")

    scale = float(entry.get("steering_scale", DEFAULT_STEERING_SCALE) or DEFAULT_STEERING_SCALE)
    delay = float(entry.get("scan_delay", DEFAULT_SCAN_DELAY) or 0.0)
    if not (100.0 <= scale <= 2000.0):
        errors.append("舵机增益 %.0f 超出合理范围 [100, 2000]" % scale)
    elif not (200.0 <= scale <= 400.0):
        warns.append("舵机增益 %.0f 不是本轮实测值（≈260，建议 280）；大增益会过冲" % scale)
    if not (0.0 <= delay <= 0.6):
        errors.append("scan_delay %.3f 超出 [0, 0.6]" % delay)
    if defs["max_vel"] and abs(defs["max_vel"][2]) * scale > 1900.0:
        errors.append("角速度上限 %.2f × 增益 %.0f = %.0f PWM，会顶死舵机（机械量程 1089-1911）"
                      % (defs["max_vel"][2], scale, abs(defs["max_vel"][2]) * scale))
    if delay > 0 and str(amcl_scan).strip() != "/scan_delayed":
        warns.append("scan_delay=%.2f 但 AMCL 的 scan_topic 是 %s（应为 /scan_delayed）"
                     % (delay, amcl_scan))
    if delay <= 0 and str(amcl_scan).strip() == "/scan_delayed":
        warns.append("scan_delay=0 但没有 scan_delay 节点，AMCL 会听不到 /scan_delayed")
    if abs(float(defs["amcl_sigma"]) - 0.2) > 1e-9:
        warns.append("sigma_hit=%.3f（出厂 0.2；太小球容易锁错）" % float(defs["amcl_sigma"]))
    return {"errors": errors, "warnings": warns}


def verify_preset(p, entry):
    fp = preset_file(p, entry)
    if not os.path.exists(fp):
        raise PresetError("预设文件不存在：%s" % rel(p["ws"], fp), 404)
    res = validate_text(read_text(fp), entry)
    res["ok"] = not res["errors"]
    res["file"] = rel(p["ws"], fp)
    res["md5"] = md5_file(fp)
    return res


# ---------------------------------------------------------------------------
# 状态 / 差异
# ---------------------------------------------------------------------------
def _proc_start(pid):
    """Linux: /proc/<pid>/stat 第 22 列是开机后的 clock ticks。"""
    try:
        with open("/proc/%d/stat" % pid, "r", encoding="utf-8", errors="replace") as fh:
            data = fh.read()
        rest = data[data.rindex(")") + 2:].split()
        ticks = int(rest[19])
        with open("/proc/uptime", "r", encoding="utf-8") as fh:
            up = float(fh.read().split()[0])
        hz = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100
        return time.time() - up + ticks / float(hz)
    except Exception:  # noqa: BLE001
        return None


def nav_started_at():
    """找当前在跑的 Nav2 进程的启动时刻（epoch）；找不到返回 None。"""
    if not os.path.isdir("/proc"):
        return None
    pats = ("Run_nav_amcl_standalone.launch.py", "Run_nav.launch.py",
            "navigation_launch_nobond.py", "navigation_no_smoother.launch.py")
    best = None
    for name in os.listdir("/proc"):
        if not name.isdigit():
            continue
        try:
            with open("/proc/%s/cmdline" % name, "rb") as fh:
                cmd = fh.read().replace(b"\x00", b" ").decode("utf-8", "replace")
        except OSError:
            continue
        if not any(x in cmd for x in pats):
            continue
        st = _proc_start(int(name))
        if st and (best is None or st > best):
            best = st
    return best


def _launch_reads_tuning(p):
    """是否已接当前版本的补丁（能从 src 找到 tuning.json）。"""
    try:
        txt = read_text(p["launch"])
        return "# ==== presets:tuning start" in txt and (
            "_driver_params" in txt or "_steering_scale" in txt)
    except OSError:
        return None


def _launch_reads_trim(p):
    """是否已接中位补偿注入（steer_trim.json -> _driver_params）。"""
    try:
        txt = read_text(p["launch"])
        return ("# ==== presets:tuning start" in txt
                and "_trim_candidates" in txt
                and "_driver_params" in txt)
    except OSError:
        return None


def status(ws=None, include_backups=True):
    p = paths(resolve_workspace(ws))
    idx = load_index(p)
    st = load_state(p)
    live_exists = os.path.exists(p["nav"])
    live_md5 = md5_file(p["nav"]) if live_exists else None
    active = st.get("active")
    active_entry = next((e for e in idx["presets"] if e.get("id") == active), None)
    active_md5 = md5_file(preset_file(p, active_entry)) if active_entry else None
    dirty = bool(active_entry and live_exists and active_md5 and live_md5 != active_md5)
    started = nav_started_at()
    applied_at = float(st.get("applied_at") or 0.0)
    # 只在 nav2 正在跑、而且是“应用之前启动的”时才叫待重启；
    # nav 没跑时谈不上重启，UI 会显示“启动后生效”。
    pending = bool(active and started is not None and started < applied_at
                   and not st.get("matched_live"))

    presets = []
    for e in idx["presets"]:
        fp = preset_file(p, e)
        item = dict(e)
        item["md5"] = md5_file(fp)
        item["exists"] = os.path.exists(fp)
        item["active"] = (e.get("id") == active)
        item["summary"] = preset_summary(fp) if item["exists"] else {}
        presets.append(item)

    backups = []
    if include_backups and os.path.isdir(p["backups"]):
        for name in sorted(os.listdir(p["backups"]), reverse=True)[:KEEP_BACKUPS]:
            d = os.path.join(p["backups"], name)
            if not os.path.isdir(d):
                continue
            meta = {}
            try:
                meta = json.loads(read_text(os.path.join(d, "meta.json")))
            except Exception:  # noqa: BLE001
                pass
            backups.append({"name": name, "meta": meta,
                            "has_tuning": os.path.exists(os.path.join(d, "tuning.json"))})

    tuning = {}
    try:
        tuning = json.loads(read_text(p["tuning"]))
    except Exception:  # noqa: BLE001
        pass

    return {
        "ok": True,
        "workspace": p["ws"],
        "nav_yaml": rel(p["ws"], p["nav"]),
        "nav_exists": live_exists,
        "nav_md5": live_md5,
        "active": active,
        "active_label": active_entry.get("label") if active_entry else None,
        "active_md5": active_md5,
        "dirty": dirty,
        "pending": pending,
        "applied_at": st.get("applied_at_iso"),
        "applied_age": round(time.time() - applied_at, 1) if applied_at else None,
        "backup": st.get("backup"),
        "nav_started_at": started,
        "nav_running": started is not None,
        "presets": presets,
        "backups": backups,
        "tuning": tuning,
        "launch_reads_tuning": _launch_reads_tuning(p),
        "launch_reads_trim": _launch_reads_trim(p),
        "limits": {"max_presets": MAX_PRESETS, "max_label": MAX_LABEL,
                   "keep_backups": KEEP_BACKUPS},
    }


def diff_preset(ws=None, pid=None):
    p = paths(resolve_workspace(ws))
    idx = load_index(p)
    entry = find_entry(idx, pid)
    fp = preset_file(p, entry)
    if not os.path.exists(fp):
        raise PresetError("预设文件不存在：%s" % rel(p["ws"], fp), 404)
    target = yaml_load(read_text(fp))
    cur = yaml_load(read_text(p["nav"])) if os.path.exists(p["nav"]) else {}
    a, b = flatten(cur), flatten(target)
    rows = []
    known = set()
    for path, label in KNOB_PATHS:
        known.add(path)
        rows.append({"key": path.split("FollowPath.")[-1].split("inflation_layer.")[-1]
                              .split("ros__parameters.")[-1],
                     "path": path, "label": label,
                     "current": a.get(path), "target": b.get(path),
                     "changed": a.get(path) != b.get(path), "knob": True})
    other = []
    for path in sorted(set(a) | set(b)):
        if path in known:
            continue
        if a.get(path) != b.get(path):
            other.append({"path": path, "current": a.get(path), "target": b.get(path),
                          "changed": True, "knob": False})
    return {
        "ok": True,
        "id": pid,
        "label": entry.get("label"),
        "steering_scale": {"current": _live_scale(p), "target": entry.get("steering_scale")},
        "scan_delay": {"current": _live_delay(p), "target": entry.get("scan_delay")},
        "rows": rows,
        "other": other,
        "changed": sum(1 for r in rows if r["changed"]) + len(other),
        "verify": validate_text(read_text(fp), entry),
    }


def _live_scale(p):
    try:
        return float(json.loads(read_text(p["tuning"])).get(
            "navigation_steering_scale", DEFAULT_STEERING_SCALE))
    except Exception:  # noqa: BLE001
        return None


def _live_delay(p):
    try:
        return float(json.loads(read_text(p["tuning"])).get("scan_delay", DEFAULT_SCAN_DELAY))
    except Exception:  # noqa: BLE001
        return None


# ---------------------------------------------------------------------------
# 备份
# ---------------------------------------------------------------------------
def _make_backup(p, active_before, reason):
    tag = stamp_now() + "_%03d" % (int(time.time() * 1000) % 1000)
    d = os.path.join(p["backups"], tag + "_" + re.sub(r"[^A-Za-z0-9]+", "", reason)[:12])
    os.makedirs(d, exist_ok=True)
    files = []
    if os.path.exists(p["nav"]):
        shutil.copyfile(p["nav"], os.path.join(d, "nav_ThetaStar.yaml"))
        files.append("nav_ThetaStar.yaml")
    if os.path.exists(p["tuning"]):
        shutil.copyfile(p["tuning"], os.path.join(d, "tuning.json"))
        files.append("tuning.json")
    meta = {"at": iso_now(), "reason": reason, "active_before": active_before,
            "files": files, "nav_md5_before": md5_file(p["nav"])}
    write_json_atomic(os.path.join(d, "meta.json"), meta)
    _prune_backups(p)
    return rel(p["ws"], d)


def _prune_backups(p):
    if not os.path.isdir(p["backups"]):
        return
    dirs = sorted([d for d in os.listdir(p["backups"])
                   if os.path.isdir(os.path.join(p["backups"], d))], reverse=True)
    for d in dirs[KEEP_BACKUPS:]:
        shutil.rmtree(os.path.join(p["backups"], d), ignore_errors=True)


# ---------------------------------------------------------------------------
# 应用 / 新建 / 更新 / 改名 / 删除 / 回滚
# ---------------------------------------------------------------------------
def apply_preset(ws=None, pid=None, dry=False):
    p = paths(resolve_workspace(ws))
    idx = load_index(p)
    entry = find_entry(idx, pid)
    fp = preset_file(p, entry)
    if not os.path.exists(fp):
        raise PresetError("预设文件不存在：%s" % rel(p["ws"], fp), 404)
    text = read_text(fp)
    res = validate_text(text, entry)
    if res["errors"]:
        raise PresetError("预设校验失败：%s" % "；".join(res["errors"]), 400)

    before_md5 = md5_file(p["nav"]) if os.path.exists(p["nav"]) else None
    d = diff_preset(ws, pid)
    summary = {
        "ok": True, "dry": bool(dry), "id": pid, "label": entry.get("label"),
        "changed": d["changed"], "rows": [r for r in d["rows"] if r["changed"]],
        "other": d["other"], "warnings": res["warnings"],
        "steering_scale": entry.get("steering_scale"),
        "scan_delay": entry.get("scan_delay"),
        "before_md5": before_md5,
    }
    if dry:
        return summary

    st = load_state(p)
    backup = _make_backup(p, st.get("active"), "apply_" + str(pid))
    write_text_atomic(p["nav"], text)
    tuning = {
        "navigation_steering_scale": float(entry.get("steering_scale", DEFAULT_STEERING_SCALE)),
        "scan_delay": float(entry.get("scan_delay", DEFAULT_SCAN_DELAY)),
        "preset": pid,
        "preset_label": entry.get("label"),
        "applied_at": iso_now(),
    }
    write_json_atomic(p["tuning"], tuning)
    st.update({"active": pid, "applied_at": time.time(), "applied_at_iso": iso_now(),
               "applied_md5": md5_text(text), "pending": True, "backup": backup,
               "matched_live": False})
    save_state(p, st)

    summary.update({
        "backup": backup,
        "nav_md5": md5_text(text),
        "tuning": tuning,
        "pending": True,
        "msg": "已写入，重启 nav2 后生效",
    })
    if _launch_reads_tuning(p) is False:
        summary["warnings"] = summary["warnings"] + [
            "Run_car.launch.py 还没有读取 tuning.json，驱动增益不会跟着预设变。"
            "执行 python3 preset_apply.py fix-launch 修复。"]
    return summary


def create_preset(ws=None, label=None, source="current"):
    p = paths(resolve_workspace(ws))
    idx = load_index(p)
    if len(idx["presets"]) >= MAX_PRESETS:
        raise PresetError("预设上限 %d 个" % MAX_PRESETS, 409)
    label = (label or "").strip()
    if not label:
        raise PresetError("名字不能为空")
    if len(label) > MAX_LABEL:
        raise PresetError("名字最多 %d 个字" % MAX_LABEL)

    src = (source or "current").strip()
    if src == "current":
        if not os.path.exists(p["nav"]):
            raise PresetError("车上还没有 nav_ThetaStar.yaml", 404)
        text = read_text(p["nav"])
        scale = _live_scale(p)
        delay = _live_delay(p)
        scale = DEFAULT_STEERING_SCALE if scale is None else scale
        delay = DEFAULT_SCAN_DELAY if delay is None else delay
        note = "从车上当前参数保存。"
    elif src == "factory":
        fe = find_entry(idx, "factory")
        text = read_text(preset_file(p, fe))
        scale = float(fe.get("steering_scale", DEFAULT_STEERING_SCALE))
        delay = float(fe.get("scan_delay", DEFAULT_SCAN_DELAY))
        note = "从出厂预设复制。"
    else:
        fe = find_entry(idx, src)
        text = read_text(preset_file(p, fe))
        scale = float(fe.get("steering_scale", DEFAULT_STEERING_SCALE))
        delay = float(fe.get("scan_delay", DEFAULT_SCAN_DELAY))
        note = "从「%s」复制。" % fe.get("label")

    tmp_entry = {"steering_scale": scale, "scan_delay": delay}
    res = validate_text(text, tmp_entry)
    if res["errors"]:
        raise PresetError("校验失败：%s" % "；".join(res["errors"]), 400)

    pid = slug_id(idx, label)
    fname = pid + ".yaml"
    write_text_atomic(os.path.join(p["presets"], fname), text)
    entry = {"id": pid, "label": label, "file": fname, "builtin": False,
             "steering_scale": scale, "scan_delay": delay,
             "note": note, "created": iso_now()}
    idx["presets"].append(entry)
    save_index(p, idx)
    return {"ok": True, "preset": entry, "warnings": res["warnings"]}


def update_preset(ws=None, pid=None, source="current"):
    p = paths(resolve_workspace(ws))
    idx = load_index(p)
    entry = find_entry(idx, pid)
    if entry.get("builtin"):
        raise PresetError("内置预设不能覆盖", 409)
    if not os.path.exists(p["nav"]):
        raise PresetError("车上还没有 nav_ThetaStar.yaml", 404)
    text = read_text(p["nav"])
    scale = _live_scale(p)
    delay = _live_delay(p)
    tmp = {"steering_scale": entry.get("steering_scale") if scale is None else scale,
           "scan_delay": entry.get("scan_delay") if delay is None else delay}
    res = validate_text(text, tmp)
    if res["errors"]:
        raise PresetError("校验失败：%s" % "；".join(res["errors"]), 400)
    write_text_atomic(preset_file(p, entry), text)
    entry["steering_scale"] = tmp["steering_scale"]
    entry["scan_delay"] = tmp["scan_delay"]
    entry["updated"] = iso_now()
    save_index(p, idx)
    st = load_state(p)
    if st.get("active") == pid:
        st["applied_md5"] = md5_text(text)
        st["pending"] = False
        st["matched_live"] = True
        save_state(p, st)
    return {"ok": True, "preset": entry, "warnings": res["warnings"]}


def rename_preset(ws=None, pid=None, label=None, note=None):
    p = paths(resolve_workspace(ws))
    idx = load_index(p)
    entry = find_entry(idx, pid)
    if entry.get("builtin"):
        raise PresetError("内置预设不能改名", 409)
    if label is not None:
        label = label.strip()
        if not label:
            raise PresetError("名字不能为空")
        if len(label) > MAX_LABEL:
            raise PresetError("名字最多 %d 个字" % MAX_LABEL)
        entry["label"] = label
    if note is not None:
        entry["note"] = note.strip()[:120]
    entry["updated"] = iso_now()
    save_index(p, idx)
    return {"ok": True, "preset": entry}


def delete_preset(ws=None, pid=None):
    p = paths(resolve_workspace(ws))
    idx = load_index(p)
    entry = find_entry(idx, pid)
    if entry.get("builtin"):
        raise PresetError("内置预设不能删除", 409)
    if load_state(p).get("active") == pid:
        raise PresetError("这是当前生效的预设，先切到别的档再删", 409)
    fp = preset_file(p, entry)
    if os.path.exists(fp):
        os.unlink(fp)
    idx["presets"] = [e for e in idx["presets"] if e.get("id") != pid]
    save_index(p, idx)
    return {"ok": True, "id": pid}


def rollback(ws=None):
    p = paths(resolve_workspace(ws))
    if not os.path.isdir(p["backups"]):
        raise PresetError("没有可回滚的备份", 404)
    dirs = sorted([d for d in os.listdir(p["backups"])
                   if os.path.isdir(os.path.join(p["backups"], d))], reverse=True)
    if not dirs:
        raise PresetError("没有可回滚的备份", 404)
    d = os.path.join(p["backups"], dirs[0])
    meta = {}
    try:
        meta = json.loads(read_text(os.path.join(d, "meta.json")))
    except Exception:  # noqa: BLE001
        pass
    src_nav = os.path.join(d, "nav_ThetaStar.yaml")
    src_tun = os.path.join(d, "tuning.json")
    if not os.path.exists(src_nav):
        raise PresetError("最新备份里没有 nav yaml：%s" % dirs[0], 500)
    # 回滚本身也要留一份现场，免得连点两次把好参数也弄丢
    _make_backup(p, load_state(p).get("active"), "before_rollback")
    write_text_atomic(p["nav"], read_text(src_nav))
    if os.path.exists(src_tun):
        write_text_atomic(p["tuning"], read_text(src_tun))
    st = load_state(p)
    st.update({"active": None, "applied_at": time.time(), "applied_at_iso": iso_now(),
               "applied_md5": md5_file(p["nav"]), "pending": True,
               "backup": dirs[0], "rolled_back_from": meta.get("active_before"),
               "matched_live": False})
    save_state(p, st)
    return {"ok": True, "restored": dirs[0], "meta": meta,
            "msg": "已回滚；当前不匹配任何预设，重启 nav2 后生效"}


# ---------------------------------------------------------------------------
# 一次性：让 Run_car.launch.py 从 tuning.json 读增益，并从 steer_trim.json 读中位
# ---------------------------------------------------------------------------
# src/config/tuning.json 是实时写入目录，install/share 是构建快照，必须优先读 src，
# 再回落到 install/share，避免 relay/web 用 280 而驱动还在用旧快照 1300。
_TUNING_BLOCK = '''    # ==== presets:tuning start（自动生成，改预设请用 preset_apply.py）====
    # src/racecar/config/tuning.json 优先（实时写这里），install/share 作回落。
    _tuning_candidates = [
        os.path.normpath(os.path.join(racecar_dir, "..", "..", "..", "..",
                                      "src", "racecar", "config", "tuning.json")),
        os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)),
                                      "..", "config", "tuning.json")),
        os.path.join(racecar_dir, "config", "tuning.json"),
    ]
    _tuning_path = next((_c for _c in _tuning_candidates if os.path.exists(_c)),
                        _tuning_candidates[0])
    try:
        with open(_tuning_path, "r", encoding="utf-8") as _tf:
            _steering_scale = float(json.load(_tf).get("navigation_steering_scale", 1300.0))
    except Exception as _exc:
        _steering_scale = 1300.0
        print("[Run_car] ⚠ 读不到 %s（%s），navigation_steering_scale 退回 1300"
              % (_tuning_path, _exc))
    _driver_params = {"navigation_steering_scale": _steering_scale}
    _trim_candidates = [
        os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)),
                                      "..", "..", "..", "steer_trim.json")),
        os.path.normpath(os.path.join(racecar_dir, "..", "..", "..", "..", "steer_trim.json")),
    ]
    _trim_path = next((_c for _c in _trim_candidates if os.path.exists(_c)), None)
    _neutral_servo_pwm = 1500
    _neutral_servo_type = "unknown"
    if _trim_path:
        try:
            import math as _math
            with open(_trim_path, "r", encoding="utf-8") as _sf:
                _sd = json.load(_sf)
            if isinstance(_sd, dict):
                _ru0 = _sd.get("neutral_servo_pwm")
                if _ru0 is not None and not isinstance(_ru0, bool):
                    _u0f = float(_ru0)
                    if _math.isfinite(_u0f):
                        _neutral_servo_pwm = max(1334, min(1666, int(round(_u0f))))
                elif _sd.get("deg") is not None and not isinstance(_sd.get("deg"), bool):
                    _df = float(_sd.get("deg"))
                    if _math.isfinite(_df) and abs(_df) <= 15.0:
                        _neutral_servo_pwm = max(1334, min(1666, int(round(1500.0 - _df * 2000.0 / 180.0))))
                _pt = str(_sd.get("neutral_servo_pwm_type") or "unknown").strip().lower()
                if _pt in ("integer", "double"):
                    _neutral_servo_type = _pt
        except Exception as _exc:
            print("[Run_car] ⚠ 读不到 %s（%s），neutral_servo_pwm 保持 1500"
                  % (_trim_path, _exc))
    if _neutral_servo_pwm != 1500:
        if _neutral_servo_type == "unknown":
            import re as _re
            _cpp_cands = []
            if _trim_path:
                _cpp_cands.append(os.path.join(
                    os.path.dirname(_trim_path), "src", "racecar_driver", "src", "racecar_driver_node.cpp"))
            _cpp_cands.append(os.path.normpath(os.path.join(
                os.path.dirname(os.path.realpath(__file__)),
                "..", "..", "racecar_driver", "src", "racecar_driver_node.cpp")))
            for _cp in _cpp_cands:
                if not os.path.exists(_cp):
                    continue
                try:
                    with open(_cp, "r", encoding="utf-8", errors="ignore") as _cf:
                        _ctxt = _cf.read()
                    _int_m = (_re.search(r'declare_parameter<\s*(?:int|int64_t|std::int64_t|long(?:\s+long)?)\s*>\(\s*"neutral_servo_pwm"', _ctxt)
                              or _re.search(r'declare_parameter\(\s*"neutral_servo_pwm"\s*,\s*\d+\s*\)', _ctxt))
                    _dbl_m = (_re.search(r'declare_parameter<\s*(?:double|float)\s*>\(\s*"neutral_servo_pwm"', _ctxt)
                              or _re.search(r'declare_parameter\(\s*"neutral_servo_pwm"\s*,\s*\d+\.\d*[fF]?\s*\)', _ctxt))
                    if _int_m and not _dbl_m:
                        _neutral_servo_type = "integer"
                        break
                    if _dbl_m and not _int_m:
                        _neutral_servo_type = "double"
                        break
                except Exception:
                    pass
        if _neutral_servo_type == "integer":
            _driver_params["neutral_servo_pwm"] = int(_neutral_servo_pwm)
        elif _neutral_servo_type == "double":
            _driver_params["neutral_servo_pwm"] = float(_neutral_servo_pwm)
        else:
            print("[Run_car] ⚠ neutral_servo_pwm=%d 参数类型未确认（unknown），暂不注入以避免驱动报错；"
                  "请先运行 python3 ~/racecar/preset_apply.py probe-driver" % _neutral_servo_pwm)
    # ==== presets:tuning end ====
'''

# 当前版本的自动补丁块
_TUNING_BLOCK_RE = re.compile(
    r"^[ \t]*# ==== presets:tuning start.*?^[ \t]*# ==== presets:tuning end ====\n",
    re.S | re.M)
# 早期补丁块（只认 share 目录）——要能升级掉，不能看到 _steering_scale 就返回
_TUNING_BLOCK_LEGACY_RE = re.compile(
    r"^[ \t]*# ---- 驱动增益由 presets 维护.*?^[ \t]*_steering_scale = 1300\.0\n",
    re.S | re.M)


def detect_cpp_neutral_type(cpp_path):
    """只读检查 racecar_driver_node.cpp 中 neutral_servo_pwm 的声明类型。"""
    if not cpp_path or not os.path.exists(cpp_path):
        return "unknown"
    try:
        txt = read_text(cpp_path)
    except OSError:
        return "unknown"
    int_m = (re.search(r'declare_parameter<\s*(?:int|int64_t|std::int64_t|long(?:\s+long)?)\s*>\(\s*"neutral_servo_pwm"', txt)
             or re.search(r'declare_parameter\(\s*"neutral_servo_pwm"\s*,\s*\d+\s*\)', txt))
    dbl_m = (re.search(r'declare_parameter<\s*(?:double|float)\s*>\(\s*"neutral_servo_pwm"', txt)
             or re.search(r'declare_parameter\(\s*"neutral_servo_pwm"\s*,\s*\d+\.\d*[fF]?\s*\)', txt))
    if int_m and not dbl_m:
        return "integer"
    if dbl_m and not int_m:
        return "double"
    return "unknown"


def _run_ros2_cmd(args, ws=None, timeout=8.0):
    env = os.environ.copy()
    cmd = ["ros2"] + list(args)
    if shutil.which("ros2") is None and os.path.exists("/opt/ros/humble/setup.bash"):
        ws_dir = ws or ""
        setup_ws = ('. "%s/install/setup.bash" 2>/dev/null; ' % ws_dir) if ws_dir else ""
        joined = " ".join(subprocess.list2cmdline([x]) for x in cmd)
        cmd = ["bash", "-lc", ". /opt/ros/humble/setup.bash 2>/dev/null; %s%s" % (setup_ws, joined)]
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=env)


def probe_driver_params(ws=None, save=True):
    """只读探查 /racecar_driver 的 neutral_servo_pwm 类型与实时值。"""
    p = paths(resolve_workspace(ws))
    out = {
        "ok": False,
        "type": "unknown",
        "source": "none",
        "neutral_servo_pwm": None,
        "navigation_steering_scale": None,
        "msg": "",
    }
    try:
        r_desc = _run_ros2_cmd(["param", "describe", "/racecar_driver", "neutral_servo_pwm"], p["ws"])
        if r_desc.returncode == 0 and r_desc.stdout:
            m = re.search(r"Type:\s*([A-Za-z_]+)", r_desc.stdout)
            if m:
                t = m.group(1).strip().lower()
                if t in ("integer", "int", "int64"):
                    out["type"] = "integer"
                    out["source"] = "ros2_describe"
                elif t in ("double", "float"):
                    out["type"] = "double"
                    out["source"] = "ros2_describe"
        r_get = _run_ros2_cmd(["param", "get", "/racecar_driver", "neutral_servo_pwm"], p["ws"])
        if r_get.returncode == 0 and r_get.stdout:
            mi = re.search(r"Integer value is:\s*(-?\d+)", r_get.stdout)
            md = re.search(r"Double value is:\s*([+-]?\d+(?:\.\d+)?)", r_get.stdout)
            if mi:
                out["neutral_servo_pwm"] = int(mi.group(1))
                if out["type"] == "unknown":
                    out["type"] = "integer"
                    out["source"] = "ros2_get"
            elif md:
                out["neutral_servo_pwm"] = float(md.group(1))
                if out["type"] == "unknown":
                    out["type"] = "double"
                    out["source"] = "ros2_get"
        r_sc = _run_ros2_cmd(["param", "get", "/racecar_driver", "navigation_steering_scale"], p["ws"])
        if r_sc.returncode == 0 and r_sc.stdout:
            ms = re.search(r"(?:Double|Integer) value is:\s*([+-]?\d+(?:\.\d+)?)", r_sc.stdout)
            if ms:
                out["navigation_steering_scale"] = float(ms.group(1))
    except Exception as exc:  # noqa: BLE001
        out["msg"] = "ros2 param 查询失败：%s" % exc

    if out["type"] == "unknown":
        cpp_type = detect_cpp_neutral_type(p["driver_cpp"])
        if cpp_type != "unknown":
            out["type"] = cpp_type
            out["source"] = "driver_cpp"

    if out["type"] in ("integer", "double"):
        out["ok"] = True
        out["msg"] = "已确认 neutral_servo_pwm 类型=%s（来源 %s）" % (out["type"], out["source"])
        if save:
            if MM is not None:
                cur, _ = MM.load_steer_center(p["trim"])
                upd = MM.parse_steer_center_update(pwm_type=out["type"], cur=cur)
                MM.save_steer_center(p["trim"], upd)
            else:
                try:
                    cur = json.loads(read_text(p["trim"])) if os.path.exists(p["trim"]) else {}
                except Exception:  # noqa: BLE001
                    cur = {}
                if not isinstance(cur, dict):
                    cur = {}
                cur["neutral_servo_pwm_type"] = out["type"]
                write_json_atomic(p["trim"], cur)
    elif not out["msg"]:
        out["msg"] = "未能确认驱动 neutral_servo_pwm 参数类型（请先启动底盘再探查）"
    return out


def fix_launch(ws=None, dry=False):
    p = paths(resolve_workspace(ws))
    if not os.path.exists(p["launch"]):
        raise PresetError("找不到 %s" % p["launch"], 404)
    src = read_text(p["launch"])
    out = src
    if not re.search(r"^import json\s*$", out, re.M):
        if re.search(r"^import os\s*$", out, re.M):
            out = re.sub(r"^import os\s*$", "import json\nimport os", out, count=1, flags=re.M)
        else:
            out = "import json\n" + out
    if "racecar_dir = get_package_share_directory" not in out:
        raise PresetError("Run_car.launch.py 结构不认识，没法自动补丁", 500)
    # 先清掉任何旧版本补丁，再统一插入当前版本 -> 幂等，也能把读不到 tuning 的旧补丁升级
    out = _TUNING_BLOCK_RE.sub("", out, count=1)
    out = _TUNING_BLOCK_LEGACY_RE.sub("", out, count=1)
    m = re.search(r"^(\s*)return LaunchDescription\(", out, re.M)
    if not m:
        raise PresetError("找不到 return LaunchDescription，没法自动补丁", 500)
    out = out[:m.start()] + _TUNING_BLOCK + out[m.start():]
    # 驱动节点：把单/多行 parameters=[{...navigation_steering_scale...}] 或旧变量统一换成 _driver_params
    already = "parameters=[_driver_params]"
    param_re = re.compile(
        r'''parameters=\[\s*\{[^]]*?["']navigation_steering_scale["']\s*:[^]]*?\}\s*\]''',
        re.S)
    if already in out:
        pass
    elif param_re.search(out):
        out = param_re.sub(already, out, count=1)
    else:
        anchor = re.search(r'(name="racecar_driver",\s*\n)', out)
        if not anchor:
            raise PresetError("找不到驱动节点定义，没法自动补丁", 500)
        indent = " " * 16
        out = (out[:anchor.end()] +
               indent + already + ",\n" +
               out[anchor.end():])
    try:
        compile(out, p["launch"], "exec")
    except SyntaxError as exc:
        raise PresetError("补丁后 launch 语法错误：%s" % exc, 500) from exc
    changed = out != src
    if changed and not dry:
        bak = p["launch"] + ".bak_tuning_" + stamp_now()
        shutil.copyfile(p["launch"], bak)
        write_text_atomic(p["launch"], out)
    return {"ok": True, "changed": changed, "dry": bool(dry),
            "msg": "已改为读取 tuning.json 与 steer_trim.json" if changed else "无需修改"}


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def _print_human(obj, as_json):
    if as_json:
        print(json.dumps(obj, ensure_ascii=False, indent=2))
        return
    if "presets" in obj:
        mark = {
            "active": lambda e: "→" if e.get("active") else " ",
        }
        print("当前：%s%s%s" % (obj.get("active_label") or "（未匹配）",
                             "（已手动改过）" if obj.get("dirty") else "",
                             "（待重启）" if obj.get("pending") else ""))
        print("文件：%s" % obj.get("nav_yaml"))
        print()
        for e in obj["presets"]:
            flags = []
            if e.get("active"):
                flags.append("当前")
            if e.get("builtin"):
                flags.append("内置")
            if not e.get("exists"):
                flags.append("文件缺失")
            print("  %s %-8s %-14s %5.0f  %.2fs  %s" % (
                mark["active"](e), e["id"], e.get("label", ""),
                float(e.get("steering_scale", 0)), float(e.get("scan_delay", 0)),
                "、".join(flags)))
        if obj.get("backups"):
            print("\n备份：")
            for b in obj["backups"]:
                print("  %s  %s" % (b["name"], b.get("meta", {}).get("reason", "")))
        if obj.get("launch_reads_tuning") is False:
            print("\n⚠ Run_car.launch.py 还没读 tuning.json，切换预设不会改驱动增益"
                  "（跑 preset_apply.py fix-launch）")
        return
    if "rows" in obj:
        print("预设 %s（%s），共 %d 处差异" % (obj["id"], obj.get("label"), obj["changed"]))
        for r in obj["rows"]:
            if not r["changed"]:
                continue
            print("  %-36s %s -> %s" % (r["label"], r["current"], r["target"]))
        for r in obj.get("other", []):
            print("  [其它] %-52s %s -> %s" % (r["path"], r["current"], r["target"]))
        for w in obj.get("verify", {}).get("warnings", []):
            print("  ⚠ " + w)
        for e in obj.get("verify", {}).get("errors", []):
            print("  ✘ " + e)
        return
    if "items" in obj:
        for it in obj["items"]:
            print("%-40s %s" % (it.get("file"), "OK" if it.get("ok") else "FAIL"))
            for w in it.get("warnings", []):
                print("  ⚠ " + w)
            for e in it.get("errors", []):
                print("  ✘ " + e)
        return
    if "msg" in obj:
        print(obj["msg"])
    if obj.get("warnings"):
        for w in obj["warnings"]:
            print("  ⚠ " + w)
    if "preset" in obj:
        print(json.dumps(obj["preset"], ensure_ascii=False, indent=2))


def main(argv=None):
    ap = argparse.ArgumentParser(description="参数预设（出厂 / 自定义多档）")
    ap.add_argument("--workspace", default=None, help="车端工作区（默认自动找 ~/racecar）")
    ap.add_argument("--json", action="store_true", help="机器可读输出")
    sub = ap.add_subparsers(dest="cmd")

    sub.add_parser("list", help="列出预设与当前状态")
    sub.add_parser("status", help="同 list（兼容 web）")
    d = sub.add_parser("diff", help="与当前文件比较")
    d.add_argument("id")
    a = sub.add_parser("apply", help="应用预设（写文件，重启后生效）")
    a.add_argument("id")
    a.add_argument("--dry", action="store_true")
    c = sub.add_parser("create", help="新建自定义预设")
    c.add_argument("--label", required=True)
    c.add_argument("--from", dest="source", default="current",
                   help="current / factory / <预设id>")
    u = sub.add_parser("update", help="用当前车上参数覆盖某档")
    u.add_argument("id")
    r = sub.add_parser("rename", help="改名 / 改备注")
    r.add_argument("id")
    r.add_argument("--label", default=None)
    r.add_argument("--note", default=None)
    dl = sub.add_parser("delete", help="删除自定义预设")
    dl.add_argument("id")
    sub.add_parser("rollback", help="回滚最近一次备份")
    v = sub.add_parser("verify", help="只校验不应用")
    v.add_argument("id", nargs="?")
    f = sub.add_parser("fix-launch", help="让 Run_car.launch.py 读 tuning.json 与 steer_trim.json")
    f.add_argument("--dry", action="store_true")
    pr = sub.add_parser("probe-driver", help="探查 /racecar_driver 的 neutral_servo_pwm 类型与实时值")
    pr.add_argument("--no-save", action="store_true", help="只探查，不写回 steer_trim.json")

    args = ap.parse_args(argv)
    ws = args.workspace
    try:
        p = paths(resolve_workspace(ws))
        if args.cmd in (None, "list", "status"):
            obj = status(ws)
        elif args.cmd == "diff":
            obj = diff_preset(ws, args.id)
        elif args.cmd == "apply":
            obj = apply_preset(ws, args.id, dry=args.dry)
        elif args.cmd == "create":
            obj = create_preset(ws, args.label, args.source)
        elif args.cmd == "update":
            obj = update_preset(ws, args.id)
        elif args.cmd == "rename":
            obj = rename_preset(ws, args.id, args.label, args.note)
        elif args.cmd == "delete":
            obj = delete_preset(ws, args.id)
        elif args.cmd == "rollback":
            obj = rollback(ws)
        elif args.cmd == "verify":
            idx = load_index(p)
            if args.id:
                obj = verify_preset(p, find_entry(idx, args.id))
            else:
                obj = {"ok": True, "items": [verify_preset(p, e) for e in idx["presets"]]}
        elif args.cmd == "fix-launch":
            obj = fix_launch(ws, dry=args.dry)
        elif args.cmd == "probe-driver":
            obj = probe_driver_params(ws, save=not args.no_save)
        else:
            ap.print_help()
            return 2
    except PresetError as exc:
        if args.json:
            print(json.dumps({"ok": False, "msg": exc.msg}, ensure_ascii=False))
        else:
            print("✘ " + exc.msg, file=sys.stderr)
        return 3 if exc.code == 400 else 2
    _print_human(obj, args.json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
