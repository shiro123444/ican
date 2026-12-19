#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
racecar_web.py —— 无人车车端 Web 控制台（零第三方依赖）

浏览器打开 http://<车IP>:8088 即可：
  * 一键启停 car.sh / nav.sh / nav_one.sh / gmapping.sh / cartographer.sh / explorer.sh
  * 地图建图 Web 可视化（订阅 /map + /scan + /plan，服务端渲染成图片）
  * 实时查看摄像头画面（MJPEG）
  * 网页方向盘 + 键盘遥控（发布 /teleop_cmd_vel）
  * 触发 save.sh 保存地图、ros go.py / go_one.py
  * 查看每个进程的实时日志
  * UDP 广播自身 IP，配合 racecar_find.py 在 PC 上自动发现设备
  * 供 PC 本地控制台（pc/local_console.py）跨源直连：CORS + /api/ping + /favicon.ico

UI 在 racecar_ui.html（与脚本同目录，可单独改，不用重启服务）。
除 OpenCV / rclpy / numpy 外不依赖任何第三方库；缺哪个就自动禁用对应功能。

用法（在车上）：
    source /opt/ros/humble/setup.bash
    source ~/racecar/install/setup.bash
    python3 racecar_web.py --workspace ~/racecar
"""

import argparse
import base64
import glob
import gzip
import hashlib
import json
import math
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from vehicle_manager import VehicleManager

try:
    # 共享雷达/夹紧数学（纯标准库）。replayd.py 也用这一份，避免避障判据分叉。
    import motion_math as MM
    MM_ERROR = None
except Exception as _mm_exc:  # noqa: BLE001
    MM = None
    MM_ERROR = str(_mm_exc)
    print(f"[motion] motion_math.py 不可用：{MM_ERROR}", flush=True)

try:
    # 录制/回放核心（纯标准库）。文件在 racecar_web.py 同目录，由 deploy.ps1 一起传。
    import teleop_record as TR
    TR_ERROR = None
except Exception as _tr_exc:  # noqa: BLE001
    TR = None
    TR_ERROR = str(_tr_exc)
    print(f"[rec] teleop_record.py 不可用，录制/回放关闭：{TR_ERROR}", flush=True)

try:
    # 参数预设（出厂 / 自定义多档）。文件在 racecar_web.py 同目录。
    import preset_apply as PRESETS
    PRESETS_ERROR = None
except Exception as _pe_exc:  # noqa: BLE001
    PRESETS = None
    PRESETS_ERROR = str(_pe_exc)
    print(f"[preset] preset_apply.py 不可用，参数预设关闭：{PRESETS_ERROR}", flush=True)

try:
    # Nav2 单边转向补偿（纯函数）。文件在 racecar_web.py 同目录。
    import nav_steer_comp as NSC
    NSC_ERROR = None
except Exception as _ns_exc:  # noqa: BLE001
    NSC = None
    NSC_ERROR = str(_ns_exc)
    print(f"[navcomp] nav_steer_comp.py 不可用，转向补偿关闭：{NSC_ERROR}", flush=True)

try:                     # POSIX only：车上是 Linux，PC 上只做语法检查
    import fcntl
    import pty
    import pwd
    import select
    import termios
    _PTY_OK = True
except ImportError:      # pragma: no cover - Windows 上跑不到
    fcntl = pty = pwd = select = termios = None  # type: ignore[assignment]
    _PTY_OK = False

# ---------------------------------------------------------------------------
# 全局配置（main 里填充）
# ---------------------------------------------------------------------------
UI_VERSION = 13         # 13=一键建图准备与遥控检查；12=按趟场测记录；10=正式比赛、控制权和统一停车

CONFIG = {
    "workspace": os.path.expanduser("~/racecar"),
    "camera_index": 20,
    "camera_width": 640,
    "camera_height": 480,
    "camera_enabled": True,
    "jpeg_quality": 70,
    "display_fps": 15.0,
    "display_scale": 0.6,
    "teleop_topic": "/teleop_cmd_vel",
    "discovery_port": 45678,
    "ssh_port": 22,
    "http_port": 8088,
    "map_max_px": 1000,
    "max_move_seconds": 1.5,
    # 看门狗：这么久没收到新指令就自动回中值。这个值就是"松手后车还会多走多久"，
    # 越小越跟手；但要比前端下发间隔（0.1s）大几倍，否则网络抖一下就会一顿一顿。
    "cmd_timeout": 0.3,
    "safety_idle_rearm": 300.0,   # 安全锁被关掉后，闲置超过这个秒数就自动重新锁上
    "guard_hard_dist": 0.4,       # 正前/正后方只要有 1 个回波点进到这么近，就直接拦（细目标兜底）
    # ---- 主动刹车（避障拦下前进时补一段反向点动，见 RosBridge 注释）----
    "brake_enable": True,         # 总开关（网页上也能关）
    "brake_pwm": 150.0,           # 反向力度：输出 1500-这个值
    "brake_seconds": 0.30,        # 点动时长
    "brake_min_cmd": 100.0,       # 指令速度门槛：没超过 1500+这个值就不刹（慢走不顿）
    "brake_cooldown": 0.8,        # 两次刹车之间的最小间隔
    "reverse_boost": 80.0,
    "reverse_boost_seconds": 0.3,
    "reverse_neutral_dwell": 0.32,  # 前进刚切倒车时自动补一小段 1500 中位，防电调把首次倒车当刹车锁死
    # 本车落地实测的倒车档。只给手动遥控的这一档做换向，其他速度和回放沿用原逻辑。
    "reverse_assist_pwm": 1395,
    "reverse_request_sec": 0.14,
    "reverse_release_sec": 0.24,
    "remote_cmd_timeout": 0.85,     # EasyTier (10.126.126.*) 高延迟链路自适应看门狗（显式松手 /stop 仍立即停）
    "ui_file": "",
    # ---- 录制 / 回放 ----
    "recordings_dir": "",          # 空 = <workspace>/recordings
    "record_max_sec": 300.0,       # 单次录制上限
    "replay_max_sec": 120.0,       # 单次回放总时长上限（局部运行可以只跑一段）
    "replay_pause_max_sec": 60.0,  # 遇障/手动暂停最长等待，超时中止
    # ---- 常驻服务 ----
    "replay_service": "auto",      # auto / daemon / local
    "replayd_url": "http://127.0.0.1:8791",
    "blackboxd_url": "http://127.0.0.1:8792",
    "blackbox_dir": "",            # 空 = <workspace>/blackbox
    "daemon_autostart": True,
    "started_at": time.time(),
}

# 录制器 / 回放器在 main() 里创建；_tick 会读它们
REC = None
REPLAY = None
BLACKBOX = None
BRIDGE = None      # main() 里填充；给不经过 HTTP handler 的开关恢复逻辑用

IS_POSIX = hasattr(os, "setsid")

# ---- 左 / 右舵单边上限（遥控与回放共用；Nav2 不走这里） ----
# 单位：偏离中位 90° 的角度。实测机械量程 PWM 1089..1911（约 ±36°），
# 2026-10-28 现场发现 36° 满舵会顶死/过中点、回不了正，所以默认收到 26°
# （PWM 1789/1211，留约 44 PWM 余量）。需要更大转角再手动加，但不建议超过 28。
STEER_LIMITS = {"left": 26.0, "right": 26.0, "saved": False,
                "lock": threading.Lock()}


def _steer_limits_file():
    return os.path.join(CONFIG.get("workspace", "."), "steer_limits.json")


def load_steer_limits():
    """启动时读 steer_limits.json；没有文件就保持默认 26/26。"""
    try:
        with open(_steer_limits_file(), "r", encoding="utf-8") as f:
            d = json.load(f)
        left = max(5.0, min(36.0, float(d.get("left", 26.0))))
        right = max(5.0, min(36.0, float(d.get("right", 26.0))))
    except Exception:  # noqa: BLE001
        return
    with STEER_LIMITS["lock"]:
        STEER_LIMITS["left"], STEER_LIMITS["right"] = left, right
        STEER_LIMITS["saved"] = True
    print(f"[steer] 左右上限已载入：左 {left:.1f}° / 右 {right:.1f}°", flush=True)


def steer_limits():
    with STEER_LIMITS["lock"]:
        return {"left": round(STEER_LIMITS["left"], 1),
                "right": round(STEER_LIMITS["right"], 1),
                "saved": bool(STEER_LIMITS["saved"])}


def set_steer_limits(left=None, right=None):
    """改左 / 右单边上限并落盘（相对上限最高 36°）。非法值保持原值。"""
    def pick(v, cur):
        try:
            fv = float(v)
            if isinstance(v, bool) or not math.isfinite(fv):
                return cur
            return max(5.0, min(36.0, fv))
        except (TypeError, ValueError):
            return cur

    with STEER_LIMITS["lock"]:
        if left is not None:
            STEER_LIMITS["left"] = pick(left, STEER_LIMITS["left"])
        if right is not None:
            STEER_LIMITS["right"] = pick(right, STEER_LIMITS["right"])
        out = {"left": round(STEER_LIMITS["left"], 1),
               "right": round(STEER_LIMITS["right"], 1)}
        STEER_LIMITS["saved"] = True
    try:
        with open(_steer_limits_file(), "w", encoding="utf-8") as f:
            json.dump(out, f)
    except Exception as e:  # noqa: BLE001
        print(f"[steer] 左右上限保存失败: {e}", flush=True)
    print(f"[steer] 左右上限 -> 左 {out['left']:.1f}° / 右 {out['right']:.1f}°", flush=True)
    return {**out, "saved": True}


def steer_ang_range(trim=0.0):
    """当前允许的舵机绝对角度（以 90+trim 为中心展开，受 54..126 与相对 <=36° 双重保护）。"""
    with STEER_LIMITS["lock"]:
        left = STEER_LIMITS["left"]
        right = STEER_LIMITS["right"]
    if MM is not None:
        return MM.steering_bounds(trim, left, right)
    try:
        t = float(trim)
        if not math.isfinite(t):
            t = 0.0
    except (TypeError, ValueError):
        t = 0.0
    lval = max(5.0, min(36.0, float(left)))
    rval = max(5.0, min(36.0, float(right)))
    center = 90.0 + t
    lo = max(54.0, center - lval)
    hi = min(126.0, center + rval)
    if lo > hi:
        c = max(54.0, min(126.0, center))
        return c, c
    return lo, hi


# ---------------------------------------------------------------------------
# 运行开关统一状态（2026-10-29）
#   安全锁 / 避障 / 主动刹车 / 远程动作 / 浏览器发布 / 终端 / 视觉近障 /
#   定位保持 / 摄像头 / 感知发布 / 赛事模式 / 桌面
#   统一落盘到 <workspace>/runtime_switches.json，整车重启后按剩余时间恢复。
#
#   约定：
#     · on == 默认值            -> 不记 TTL；meta（如避障距离）仍然保存
#     · lease > 0               -> until = 保存时刻 + lease，到点回默认值
#     · lease == 0 && until == 0 -> 直到手动切换（永久）
#     · 落盘用 time.time() 的绝对 epoch，运行时倒计时也按墙钟算；
#       RosBridge 内部的安全锁仍用 monotonic，启动时换算一次。
# ---------------------------------------------------------------------------
DEFAULT_SWITCH_LEASE = 300.0
SWITCH_DEFAULTS = {
    "safety": True,
    "guard": True,
    "brake": True,
    "near": False,
    "remote": False,
    "viz": False,
    "term": False,
    "loc_hold": False,
    "camera": True,
    "perc_pub": False,
    "race": False,
    "gui": True,
}
SWITCH_LABELS = {
    "safety": "安全锁",
    "guard": "前方避障",
    "brake": "主动刹车",
    "near": "视觉近障",
    "remote": "允许远程动作",
    "viz": "浏览器发布",
    "term": "浏览器终端",
    "loc_hold": "定位保持",
    "camera": "摄像头画面",
    "perc_pub": "发布 /road_perception",
    "race": "赛事模式",
    "gui": "桌面图形界面",
}
SWITCH_GROUPS = {
    "safety": "安全与授权",
    "guard": "安全与授权",
    "brake": "安全与授权",
    "near": "安全与授权",
    "remote": "安全与授权",
    "viz": "安全与授权",
    "term": "安全与授权",
    "loc_hold": "设备与运行",
    "camera": "设备与运行",
    "perc_pub": "设备与运行",
    "race": "设备与运行",
    "gui": "设备与运行",
}
SWITCH_ORDER = ("safety", "guard", "brake", "near", "remote", "viz", "term",
                "loc_hold", "camera", "perc_pub", "race", "gui")

SWITCHES = None
SWITCHES_STARTUP_RESTORED = []


def runtime_switches_file():
    return os.path.join(CONFIG.get("workspace", "."), "runtime_switches.json")


def _boot_id():
    try:
        with open("/proc/sys/kernel/random/boot_id", "r", encoding="utf-8") as fh:
            return fh.read().strip()
    except OSError:
        return ""


def _clock_sane(now=None):
    """墙上时钟是否已经同步到可用的年份（车上没有 RTC 时开机可能是 1970）。"""
    now = time.time() if now is None else float(now)
    return now >= 1600000000.0


def _as_bool(v, default=False):
    if isinstance(v, str):
        return v.strip().lower() not in ("0", "false", "off", "no", "")
    try:
        return bool(v)
    except Exception:  # noqa: BLE001
        return default


def fmt_left(sec):
    sec = max(0, int(round(float(sec or 0))))
    return "%d:%02d" % (sec // 60, sec % 60)


def switch_audit(text):
    """开关切换审计：只记开关名/状态/时长/来源，不记遥控指令。"""
    p = os.path.join(CONFIG.get("workspace", "."), "runtime_switches.log")
    try:
        try:
            if os.path.getsize(p) > 1024 * 1024:
                for i in (2, 1):
                    src = p + (".%d" % i if i else "")
                    dst = p + ".%d" % (i + 1)
                    if os.path.exists(src):
                        os.replace(src, dst)
                os.replace(p, p + ".1")
        except OSError:
            pass
        with open(p, "a", encoding="utf-8") as fh:
            fh.write("%s %s\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), text))
    except OSError:
        pass


class SwitchStore:
    """运行开关的统一持久化 + 到期回默认。"""

    def __init__(self, path):
        self.path = path
        self.lock = threading.RLock()
        self.items = {}
        self.apply = {}
        self.saved_at = 0.0
        self.boot_id = _boot_id()

    # ---- 注册 / 快照 ----
    def register(self, name, fn):
        if name not in SWITCH_DEFAULTS:
            raise KeyError(name)
        self.apply[name] = fn

    def _item_copy(self, name):
        with self.lock:
            return dict(self.items.get(name) or {})

    def snapshot_one(self, name, now=None):
        now = time.time() if now is None else float(now)
        with self.lock:
            item = self.items.get(name) or {}
            default = SWITCH_DEFAULTS[name]
            on = bool(item.get("on", default))
            until = float(item.get("until") or 0)
            off_at = float(item.get("off_at") or 0)
            return {
                "name": name,
                "label": SWITCH_LABELS.get(name, name),
                "group": SWITCH_GROUPS.get(name, ""),
                "on": on,
                "default": bool(default),
                "changed": on != default,
                "persisted": bool(item),
                "lease": float(item.get("lease") or 0),
                "until": until,
                "left": (max(0.0, until - now) if until > 0 else None),
                "manual": bool(on != default and until <= 0),
                "src": item.get("src"),
                "off_for": (max(0.0, now - off_at) if off_at else 0.0),
                "meta": dict(item.get("meta") or {}),
            }

    def snapshot(self):
        now = time.time()
        with self.lock:
            return {name: self.snapshot_one(name, now) for name in SWITCH_ORDER}

    # ---- 读 / 写 ----
    def _normalize_item(self, name, item, now):
        default = SWITCH_DEFAULTS[name]
        try:
            on = _as_bool(item.get("on", default), default)
        except (TypeError, ValueError):
            on = default
        try:
            lease = max(0.0, float(item.get("lease") or 0))
        except (TypeError, ValueError):
            lease = 0.0
        try:
            until = max(0.0, float(item.get("until") or 0))
        except (TypeError, ValueError):
            until = 0.0
        try:
            off_at = max(0.0, float(item.get("off_at") or 0))
        except (TypeError, ValueError):
            off_at = 0.0
        meta = item.get("meta") if isinstance(item.get("meta"), dict) else {}
        src = item.get("src")

        if on == default:
            until = 0.0
            lease = 0.0
            off_at = 0.0
        elif until > 0:
            backward = bool(self.saved_at) and now < self.saved_at - 300.0
            if backward:
                # 时钟倒退：安全方向 —— 一律回默认，避免“解锁时间被无限延长”
                on, until, lease, off_at = default, 0.0, 0.0, 0.0
            elif not _clock_sane(now):
                # 没 RTC / 还没 NTP：按保存时的剩余时间继续
                try:
                    left = max(0.0, float(item.get("left_at_save") or 0))
                except (TypeError, ValueError):
                    left = 0.0
                if left > 0:
                    until = now + left
                    lease = left
                else:
                    on, until, lease, off_at = default, 0.0, 0.0, 0.0
            elif until <= now:
                on, until, lease, off_at = default, 0.0, 0.0, 0.0

        if on == default and not meta:
            return None
        return {"on": on, "lease": lease, "until": until, "src": src,
                "off_at": off_at, "meta": dict(meta)}

    def load(self):
        now = time.time()
        try:
            with open(self.path, "r", encoding="utf-8") as fh:
                doc = json.load(fh)
        except FileNotFoundError:
            with self.lock:
                self.items = {}
                self.saved_at = 0.0
            return
        except Exception as exc:  # noqa: BLE001
            try:
                os.replace(self.path, self.path + ".bad")
            except OSError:
                pass
            print("[switch] 读取 %s 失败（已备份为 .bad）：%s"
                  % (self.path, exc), flush=True)
            with self.lock:
                self.items = {}
                self.saved_at = 0.0
            return
        if not isinstance(doc, dict):
            with self.lock:
                self.items = {}
                self.saved_at = 0.0
            return
        try:
            self.saved_at = float(doc.get("saved_at") or 0)
        except (TypeError, ValueError):
            self.saved_at = 0.0
        raw = doc.get("items") if isinstance(doc.get("items"), dict) else {}
        items = {}
        for name, item in raw.items():
            if name not in SWITCH_DEFAULTS or not isinstance(item, dict):
                continue
            norm = self._normalize_item(name, item, now)
            if norm is not None:
                items[name] = norm
        with self.lock:
            self.items = items
        # 规范化后回写：把已过期的项清掉，并刷新 saved_at
        self.save()

    def save(self):
        with self.lock:
            now = time.time()
            items = {}
            for name, item in self.items.items():
                out = dict(item)
                until = float(out.get("until") or 0)
                out["left_at_save"] = (max(0.0, until - now) if until > 0 else 0.0)
                items[name] = out
            doc = {"version": 1, "saved_at": now, "boot_id": self.boot_id,
                   "items": items}
            self.saved_at = now
        try:
            folder = os.path.dirname(self.path) or "."
            os.makedirs(folder, exist_ok=True)
            tmp = self.path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump(doc, fh, ensure_ascii=False, indent=2, sort_keys=True)
                fh.flush()
                try:
                    os.fsync(fh.fileno())
                except OSError:
                    pass
            os.replace(tmp, self.path)
        except OSError as exc:
            print("[switch] 保存 %s 失败：%s" % (self.path, exc), flush=True)

    def remember(self, name, on, lease=None, src=None, meta=None):
        """记录状态但不在运行时重复 apply（调用方已经改过 live 状态）。"""
        if name not in SWITCH_DEFAULTS:
            raise KeyError(name)
        now = time.time()
        default = SWITCH_DEFAULTS[name]
        on = _as_bool(on, default)
        with self.lock:
            cur = self.items.get(name) or {}
            cur_on = bool(cur.get("on", default))
            same = (cur_on == on)
            if on == default:
                lease = 0.0
                until = 0.0
            elif lease is None:
                if same:
                    lease = float(cur.get("lease") or 0)
                    until = float(cur.get("until") or 0)
                else:
                    lease = DEFAULT_SWITCH_LEASE
                    until = now + lease
            else:
                try:
                    lease = max(0.0, float(lease))
                except (TypeError, ValueError):
                    lease = DEFAULT_SWITCH_LEASE
                until = (now + lease) if lease > 0 else 0.0

            item = {
                "on": on,
                "lease": lease,
                "until": until,
                "src": (src if src is not None else cur.get("src")),
                "off_at": ((cur.get("off_at") or now) if on != default else 0.0),
                "meta": dict(cur.get("meta") or {}),
            }
            if meta:
                item["meta"].update(meta)
            if on == default and not item["meta"]:
                self.items.pop(name, None)
            else:
                self.items[name] = item
            changed = ((not cur) or cur_on != on
                       or float(cur.get("lease") or 0) != lease)
            self.save()
        if changed:
            switch_audit("%s -> %s lease=%s src=%s"
                         % (name, "开" if on else "关",
                            ("永久" if lease <= 0 else "%ds" % lease),
                            src or "-"))
        return self.snapshot_one(name)

    def apply_item(self, name, item=None):
        fn = self.apply.get(name)
        if fn is None:
            return
        item = self._item_copy(name) if item is None else dict(item)
        on = bool(item.get("on", SWITCH_DEFAULTS[name]))
        try:
            fn(on, item)
        except Exception as exc:  # noqa: BLE001
            print("[switch] 应用 %s 失败：%s" % (name, exc), flush=True)

    def apply_and_remember(self, name, on, lease=None, src=None, meta=None):
        self.remember(name, on, lease=lease, src=src, meta=meta)
        self.apply_item(name)
        return self.snapshot_one(name)

    def restore(self):
        self.load()
        for name in SWITCH_ORDER:
            self.apply_item(name)
        return [v for v in self.snapshot().values() if v["changed"]]

    def reset_all(self):
        with self.lock:
            for name, item in list(self.items.items()):
                meta = dict(item.get("meta") or {})
                if meta:
                    self.items[name] = {"on": SWITCH_DEFAULTS[name],
                                        "lease": 0.0, "until": 0.0,
                                        "src": None, "off_at": 0.0,
                                        "meta": meta}
                else:
                    self.items.pop(name, None)
            self.save()
        for name in SWITCH_ORDER:
            self.apply_item(name)
        return self.snapshot()

    def notify_default(self, name):
        label = SWITCH_LABELS.get(name, name)
        default = "开" if SWITCH_DEFAULTS[name] else "关"
        msg = "开关到期：%s 已恢复默认（%s）" % (label, default)
        print("[switch] " + msg, flush=True)
        switch_audit("%s 到期 -> 默认(%s)" % (name, default))
        try:
            push_notice(msg, "warn")
        except Exception:  # noqa: BLE001
            pass

    def expire(self):
        now = time.time()
        changed = []
        with self.lock:
            backward = bool(self.saved_at) and now < self.saved_at - 300.0
            for name, item in list(self.items.items()):
                until = float(item.get("until") or 0)
                if until <= 0:
                    continue
                if not (backward or now >= until):
                    continue
                default = SWITCH_DEFAULTS[name]
                new = dict(item)
                new.update({"on": default, "lease": 0.0,
                            "until": 0.0, "off_at": 0.0})
                if not new.get("meta"):
                    self.items.pop(name, None)
                else:
                    self.items[name] = new
                changed.append(name)
            if changed:
                self.save()
        for name in changed:
            self.apply_item(name)
            self.notify_default(name)
        return changed


def switch_snapshot():
    return SWITCHES.snapshot() if SWITCHES is not None else {}


def switch_remember(name, on, lease=None, src=None, meta=None):
    if SWITCHES is None:
        return None
    try:
        return SWITCHES.remember(name, on, lease=lease, src=src, meta=meta)
    except Exception as exc:  # noqa: BLE001
        print("[switch] 记录 %s 失败：%s" % (name, exc), flush=True)
        return None


def switch_note_default(name, why=""):
    """RosBridge 自己回锁/回默认后，把落盘状态同步过去（不再重复 apply）。"""
    if SWITCHES is None:
        return
    try:
        if not SWITCHES.snapshot_one(name)["changed"]:
            return
        SWITCHES.remember(name, SWITCH_DEFAULTS[name], lease=0)
        SWITCHES.notify_default(name)
    except Exception as exc:  # noqa: BLE001
        print("[switch] 同步默认值 %s 失败：%s" % (name, exc), flush=True)


def switch_watchdog(interval=1.0):
    while True:
        if SWITCHES is not None:
            try:
                SWITCHES.expire()
            except Exception as exc:  # noqa: BLE001
                print("[switch] 到期检查失败：%s" % exc, flush=True)
        time.sleep(interval)


# ---- 统一中位补偿（steer_trim.json）：遥控/回放 + 驱动 neutral_servo_pwm 单源真相 ----
def steer_center_file():
    return os.path.join(CONFIG.get("workspace", "."), "steer_trim.json")


def read_steer_center_from_disk():
    p = steer_center_file()
    if MM is not None:
        return MM.load_steer_center(p)
    try:
        with open(p, "r", encoding="utf-8") as f:
            raw = json.load(f)
        deg = max(-15.0, min(15.0, float(raw.get("deg", 0.0))))
    except Exception:  # noqa: BLE001
        deg = 0.0
    u0 = int(round(1500.0 - deg * 2000.0 / 180.0))
    return ({
        "version": 2, "neutral_servo_pwm": u0, "offset_pwm": u0 - 1500,
        "deg": round((1500 - u0) * 0.09, 3),
        "neutral_servo_pwm_type": "unknown", "tier": "normal", "updated_at": "",
    }, None)


def steer_center_snapshot(b=None):
    """返回完整中位补偿与双侧机械包络快照（兼容真实 RosBridge 与测试 FakeBridge）。"""
    if b is not None and hasattr(b, "steer_center_status"):
        return b.steer_center_status()
    cfg, err = read_steer_center_from_disk()
    if b is not None and hasattr(b, "steer_trim"):
        try:
            bt = float(getattr(b, "steer_trim", 0.0))
            if math.isfinite(bt) and abs(bt - float(cfg["deg"])) > 0.05 and MM is not None:
                cfg = MM.parse_steer_center_update(
                    deg=max(-MM.TRIM_MAX_DEG, min(MM.TRIM_MAX_DEG, bt)), cur=cfg)
        except Exception:  # noqa: BLE001
            pass
    u0 = int(cfg["neutral_servo_pwm"])
    deg = float(cfg["deg"])
    lo, hi = steer_ang_range(deg)
    center_ang = 90.0 + deg
    if MM is not None:
        l_cap, r_cap = MM.servo_pwm_caps(u0)
    else:
        l_cap = max(0.0, min(400.0, 1900.0 - u0))
        r_cap = max(0.0, min(400.0, u0 - 1100.0))
    return {
        **cfg,
        "error": err,
        "config_version": 1,
        "ang_min": round(lo, 2),
        "ang_max": round(hi, 2),
        "center_ang": round(center_ang, 2),
        "effective_left_deg": round(max(0.0, center_ang - lo), 2),
        "effective_right_deg": round(max(0.0, hi - center_ang), 2),
        "nav_headroom_left_pwm": round(l_cap, 1),
        "nav_headroom_right_pwm": round(r_cap, 1),
        "driver_probe": None,
        "driver_verified": False,
        "restart_needed": (u0 != 1500),
    }


# ---- 转向回正消回差补偿（steer_return.json：解决转弯回正滞环导致斜着走） ----
def steer_return_file():
    return os.path.join(CONFIG.get("workspace", "."), "steer_return.json")


def read_steer_return_from_disk():
    p = steer_return_file()
    if MM is not None and hasattr(MM, "load_steer_return"):
        return MM.load_steer_return(p)
    return ({
        "version": 1, "enabled": True, "kick_pwm": 11,
        "move_sec": 0.35, "stop_sec": 0.45, "min_turn_deg": 2.0, "updated_at": "",
    }, None)


def steer_return_snapshot(b=None):
    if b is not None and hasattr(b, "steer_return_status"):
        return b.steer_return_status()
    cfg, err = read_steer_return_from_disk()
    kp = int(cfg.get("kick_pwm", 11))
    return {
        **cfg,
        "kick_deg": round(kp * 0.09, 3),
        "active": False,
        "error": err,
    }


# ---- Nav2 单边转向补偿（只作用于 /cmd_vel -> /car_cmd_vel 的 relay） ----
def nav_comp_file():
    return os.path.join(CONFIG.get("workspace", "."), "nav_steer_comp.json")


def read_tuning_meta():
    """从 tuning.json 读当前预设的驱动增益（和 nav.sh / launch 同一个文件）。"""
    p = os.path.join(CONFIG.get("workspace", "."),
                     "src", "racecar", "config", "tuning.json")
    try:
        with open(p, "r", encoding="utf-8") as f:
            d = json.load(f)
    except Exception:  # noqa: BLE001
        return None, "", ""
    try:
        scale = float(d.get("navigation_steering_scale"))
    except (TypeError, ValueError):
        scale = None
    return scale, str(d.get("preset") or ""), str(d.get("preset_label") or "")


def read_nav_comp():
    """Web / 状态栏用的转向补偿快照。"""
    scale, preset, label = read_tuning_meta()
    sc = steer_center_snapshot(BRIDGE)
    neutral_pwm = int(sc["neutral_servo_pwm"])
    out = {
        "available": NSC is not None,
        "error": (NSC_ERROR if NSC is None else None),
        "file": nav_comp_file(),
        "scale": scale,
        "preset": preset,
        "preset_label": label,
        "neutral_pwm": neutral_pwm,
        "relay_running": proc_running("relay.py"),
        "config": None,
        "effective": None,
        "double_comp_conflict": False,
    }
    if NSC is None:
        return out
    cfg, err = NSC.load_config(nav_comp_file())
    out["config"] = cfg
    out["error"] = err
    conflict = (neutral_pwm != 1500 and abs(float(cfg.get("center_offset_pwm", 0.0))) > 1e-6)
    out["double_comp_conflict"] = conflict
    if scale and scale > 0:
        cfg_on = dict(cfg)
        cfg_on["enabled"] = True   # 预览按“启用后”算，和卡片一致

        def pwm(z):
            try:
                val = NSC.apply(z, scale, cfg_on, neutral_pwm=neutral_pwm)
            except TypeError:
                val = NSC.apply(z, scale, cfg_on)
            return round(neutral_pwm + val * scale, 1)

        if MM is not None:
            l_cap, r_cap = MM.servo_pwm_caps(neutral_pwm, cfg["left_max_pwm"], cfg["right_max_pwm"])
        else:
            l_cap = max(0.0, min(cfg["left_max_pwm"], 400.0, 1900.0 - neutral_pwm))
            r_cap = max(0.0, min(cfg["right_max_pwm"], 400.0, neutral_pwm - 1100.0))
        out["effective"] = {
            "neutral_pwm": neutral_pwm,
            "z_pos_pwm": pwm(1.0),
            "z_neg_pwm": pwm(-1.0),
            "left_pwm_max": round(neutral_pwm + l_cap, 1),
            "right_pwm_min": round(neutral_pwm - r_cap, 1),
            "left_cap_pwm": round(l_cap, 1),
            "right_cap_pwm": round(r_cap, 1),
            "note": "按 enabled=true 预览（已计入中位 %d 与机械硬限）" % neutral_pwm,
        }
    return out


def _wrap180(x):
    """把角度折到 (-180, 180]。"""
    return (x + 180.0) % 360.0 - 180.0


def clamp_teleop(lin, ang):
    """把遥控原始值夹进逻辑输入安全范围（不随 trim 平移，保留 90° 为零转输入语义）。

    驱动限幅 [500,2500] 是电调的，不是舵机的；实测舵机机械量程
    PWM 1089–1911 → 角度 53–127°。这里保持未叠加 trim 的逻辑输入包络。
    """
    lo, hi = steer_ang_range(0.0)
    if MM is not None:
        return MM.clamp_lin_ang(lin, ang, lo, hi)
    try:
        lin = max(1330.0, min(1680.0, float(lin)))
    except (TypeError, ValueError):
        lin = 1500.0
    try:
        ang = max(lo, min(hi, float(ang)))
    except (TypeError, ValueError):
        ang = 90.0
    return (lin, ang)


def clamp_publish(lin, ang, trim=0.0):
    """发布前的最后一道夹紧（以 90+trim 为中心展开左右上限，并守住绝对 54..126）。"""
    lo, hi = steer_ang_range(trim)
    if MM is not None:
        return MM.clamp_command(lin, ang, trim, lo, hi)
    try:
        lin = max(1330.0, min(1680.0, float(lin)))
    except (TypeError, ValueError):
        lin = 1500.0
    try:
        ang = max(lo, min(hi, float(ang) + float(trim)))
    except (TypeError, ValueError):
        ang = 90.0
    return (lin, ang)


def local_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


def resolve_camera_device(explicit, index):
    """优先用 /dev/v4l/by-id 稳定路径，避免 USB 重新枚举后编号变化。"""
    if explicit:
        return explicit
    candidates = sorted(glob.glob("/dev/v4l/by-id/*video-index0"))
    for path in candidates:
        if "icspring" in path.lower():
            return path
    if candidates:
        return candidates[0]
    return index


# ---------------------------------------------------------------------------
# 摄像头：只保留最新帧；空闲低频保活；USB 拔插自动重连
# ---------------------------------------------------------------------------
class NearField:
    """视觉近障：比对"画面下缘中央那条带"和"空场地面基线"。

    为什么需要它：雷达 range_min=0.2m，**贴在车头 0.2m 以内的东西一个回波都没有**
    （物理盲区），车会一直推着它走。摄像头往下看着地面，一旦那片地面被东西占住
    （箱子/人/墙贴着车头），这一路的分数就会跳起来 —— 用它可以拦下前进。

    抗光照：两边都先做"零均值+单位方差"归一化，再比图案差异；所以开灯关灯、
    阴影变化不会误报，只有"地面的花纹被换成了别的东西"才会跳。
    """

    def __init__(self):
        self.lock = threading.Lock()
        self.w = 32
        self.h = 12
        self.band_rows = 0.30     # 关注画面这一段高度（比例）：从下往上
        self.band_top = 0.42      # 上边线（0=画面顶）
        self.band_cols = 0.70     # 中间这么宽
        self.band = None          # 基线（归一化后的小图）
        self.learn_left = 0       # >0 表示正在学习：还要采这么多帧
        self.score = None
        self.raw = None           # 未归一化的平均亮度（仅参考）
        self.hits = 0             # 连续"异常"帧数
        self.misss = 0            # 连续"正常"帧数
        self.blocked = False
        self.enable = False       # 是否用它拦前进（默认关：先验证再开）
        self.thr = 0.85
        self.last_t = 0.0
        self.events = deque(maxlen=40)
        self.available = False

    def _file(self):
        return os.path.join(CONFIG.get("workspace", "."), "nearfield.json")

    def load(self):
        try:
            with open(self._file(), "r", encoding="utf-8") as f:
                d = json.load(f)
            self.enable = bool(d.get("enable", False))
            self.thr = max(0.2, min(2.0, float(d.get("thr", self.thr))))
        except Exception:  # noqa: BLE001
            pass

    def save(self):
        try:
            with open(self._file(), "w", encoding="utf-8") as f:
                json.dump({"enable": self.enable, "thr": self.thr}, f)
        except Exception as e:  # noqa: BLE001
            print(f"[near] 参数保存失败: {e}", flush=True)

    def set_cfg(self, enable=None, thr=None):
        with self.lock:
            if enable is not None:
                self.enable = bool(enable)
            if thr is not None:
                self.thr = max(0.2, min(2.0, float(thr)))
        self.save()
        print(f"[near] 视觉近障 enable={self.enable} thr={self.thr:.2f}", flush=True)
        return self.status()

    # -- 内部：把一帧转成归一化小图 --
    def _band_img(self, frame, cv2):
        """关注区 = 画面中下部一条横带（摄像头俯视时，这里正好是车头前 0.3~2m 的地面）。
        物体一进来，这条带子的花纹就"不再是地砖"，分数跳起来。"""
        H, W = frame.shape[:2]
        r0 = int(H * self.band_top)
        r1 = int(H * min(0.99, self.band_top + self.band_rows))
        c0 = int(W * (0.5 - self.band_cols / 2.0))
        c1 = int(W * (0.5 + self.band_cols / 2.0))
        sub = frame[r0:r1, c0:c1]
        g = cv2.cvtColor(sub, cv2.COLOR_BGR2GRAY)
        g = cv2.resize(g, (self.w, self.h), interpolation=cv2.INTER_AREA)
        g = g.astype("float32")
        self.raw = float(g.mean())
        return (g - g.mean()) / (g.std() + 1e-3)

    def process(self, frame, cv2):
        try:
            cur = self._band_img(frame, cv2)
        except Exception:  # noqa: BLE001
            return
        with self.lock:
            self.last_t = time.time()
            self.available = True
            if self.learn_left > 0:
                if self.band is None:
                    self.band = cur.copy()
                else:
                    self.band = 0.7 * self.band + 0.3 * cur
                self.learn_left -= 1
                return
            if self.band is None:
                self.band = cur.copy()          # 第一帧先当基线
                return
            score = float(abs(cur - self.band).mean())
            self.score = score
            bad = score > self.thr
            if bad:
                self.hits += 1
                self.misss = 0
            else:
                self.misss += 1
                self.hits = 0
            if not self.blocked and self.hits >= 2:
                self.blocked = True
                self.events.append({"t": time.time(), "ev": "near",
                                    "score": round(score, 2)})
                print(f"[near] 视觉近障：score={score:.2f} > {self.thr:.2f}"
                      f"（画面下缘被东西占住）", flush=True)
            elif self.blocked and self.misss >= 3:
                self.blocked = False
                self.events.append({"t": time.time(), "ev": "clear",
                                    "score": round(score, 2)})
                print(f"[near] 视觉近障解除：score={score:.2f}", flush=True)
            # 没被挡住时慢慢跟一下基线（0.5%/帧），适应地面脏了/光照缓变
            if not self.blocked:
                self.band = 0.995 * self.band + 0.005 * cur

    def learn(self, frames=12):
        with self.lock:
            self.learn_left = max(1, min(60, int(frames)))
            self.hits = 0
            self.misss = 0
        return self.learn_left

    def blocks(self):
        """该不该拦前进：开了开关 + 真判到近障 + 数据是新鲜的（1.5s 内）"""
        with self.lock:
            if not self.enable or not self.blocked:
                return False
            return (time.time() - self.last_t) < 1.5

    def status(self):
        with self.lock:
            age = round(time.time() - self.last_t, 1) if self.last_t else None
            return {
                "available": self.available,
                "score": round(self.score, 3) if self.score is not None else None,
                "raw": round(self.raw, 1) if self.raw is not None else None,
                "blocked": bool(self.blocked),
                "enable": bool(self.enable),
                "thr": self.thr,
                "learned": self.band is not None,
                "learning": self.learn_left > 0,
                "age": age,
                "events": [dict(e) for e in list(self.events)[-6:]],
            }


NEARFIELD = None


class CameraStream:
    def __init__(self, device, width, height):
        self.cv2 = None
        try:
            import cv2
            self.cv2 = cv2
        except Exception as exc:  # noqa: BLE001
            print(f"[camera] 未安装 OpenCV，摄像头功能关闭: {exc}")
        self.device = device
        self.width = width
        self.height = height
        self.enabled = self.cv2 is not None
        self.available = False
        self.cap = None
        self._opening = False
        self.lock = threading.Lock()
        self.frame = None
        self.sequence = 0
        self.stop_event = threading.Event()
        self.thread = None
        self._clients = 0
        self._clients_lock = threading.Lock()
        self.paused = False          # 视觉脚本要独占摄像头时，网页这里先让出来
        if self.enabled:
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()

    def _open(self):
        cv2 = self.cv2
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(self.device)
        if not cap.isOpened():
            cap.release()
            return None
        try:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        except Exception:  # noqa: BLE001
            pass
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def acquire(self):
        with self._clients_lock:
            self._clients += 1

    def release(self):
        with self._clients_lock:
            self._clients = max(0, self._clients - 1)

    def has_clients(self):
        with self._clients_lock:
            return self._clients > 0

    def pause(self):
        """让出摄像头（视觉脚本要自己开摄像头时用），等设备真的关掉再返回。"""
        with self.lock:
            self.paused = True
        deadline = time.monotonic() + 1.2
        while True:
            with self.lock:
                if not self.paused:
                    return False
                if not self._opening and self.cap is None:
                    return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.05)

    def resume(self):
        with self.lock:
            self.paused = False
        return True

    def _run(self):
        min_period = 1.0 / 30.0
        idle_period = 0.4
        while not self.stop_event.is_set():
            if self.paused:
                if self.cap is not None:
                    try:
                        self.cap.release()
                    except Exception:  # noqa: BLE001
                        time.sleep(0.1)
                        continue
                    self.cap = None
                    self.available = False
                time.sleep(0.3)
                continue
            if self.cap is None:
                # pause() must also wait for a USB open already in progress.
                with self.lock:
                    if self.paused:
                        continue
                    self._opening = True
                try:
                    self.cap = self._open()
                finally:
                    with self.lock:
                        self._opening = False
                if self.paused:
                    continue
                if self.cap is None:
                    self.available = False
                    time.sleep(2.0)
                    continue
                self.available = True
                print(f"[camera] 已打开 {self.device}")

            t0 = time.monotonic()
            ok, frame = self.cap.read()
            if not ok or frame is None:
                try:
                    self.cap.release()
                except Exception:  # noqa: BLE001
                    pass
                self.cap = None
                self.available = False
                time.sleep(0.5)
                continue

            with self.lock:
                self.frame = frame
                self.sequence += 1
            if NEARFIELD is not None:
                try:
                    NEARFIELD.process(frame, self.cv2)
                except Exception:  # noqa: BLE001
                    pass

            period = min_period if self.has_clients() else idle_period
            dt = period - (time.monotonic() - t0)
            if dt > 0:
                time.sleep(dt)

    def latest(self):
        with self.lock:
            return self.sequence, self.frame

    def jpeg(self):
        _, frame = self.latest()
        if frame is None:
            return None
        scale = CONFIG["display_scale"]
        if scale != 1.0:
            frame = self.cv2.resize(frame, None, fx=scale, fy=scale,
                                    interpolation=self.cv2.INTER_AREA)
        ok, buf = self.cv2.imencode(
            ".jpg", frame,
            [self.cv2.IMWRITE_JPEG_QUALITY, CONFIG["jpeg_quality"]],
        )
        return buf.tobytes() if ok else None

    def stop(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=1.0)
        if self.cap:
            self.cap.release()


# ---------------------------------------------------------------------------
# 道路感知（红绿灯 + 人行道）
#   按出厂 traffic_light_detector.py 的算法在网页端重写一遍，好处：
#     1) 摄像头只被"网页"一个程序占用，不会和识别脚本抢设备
#     2) 调 ROI / HSV / 白纸阈值所见即所得，不用 SSH + X11 看 OpenCV 窗口
#     3) 结果可以直接发到 /road_perception 给 go.py 用（和出厂脚本二选一）
#   参数名与出厂脚本保持一致，方便互相对照。
# ---------------------------------------------------------------------------
class RoadPerception:
    DEFAULTS = {
        # —— 红绿灯 ——
        "roi_top": 0.30, "roi_bottom": 0.78, "roi_left": 0.05, "roi_right": 0.95,
        "min_component_area": 40, "score_value_floor": 150,
        "min_active_score": 45.0, "confirm_frames": 2,
        "red_h_lo1": 0, "red_h_hi1": 15, "red_h_lo2": 163, "red_h_hi2": 179,
        "red_s": 45, "red_v": 70,
        "green_h_lo": 32, "green_h_hi": 105, "green_s": 25, "green_v": 70,
        # —— 人行道（白纸条）——
        "cw_top": 0.55, "cw_bottom": 1.00, "cw_left": 0.02, "cw_right": 0.98,
        "cw_white_min_value": 190, "cw_white_max_saturation": 70,
        "cw_min_white_area_ratio": 0.08, "cw_min_valid_area_ratio": 0.055,
        "cw_min_blob_area_ratio": 0.012, "cw_min_blob_fill_ratio": 0.62,
        "cw_min_hw_ratio": 0.70, "cw_max_hw_ratio": 4.50,
        "cw_min_blobs": 2, "cw_min_center_span_ratio": 0.16,
        "cw_confirm_frames": 1,
        "cw_lock": 1,          # 1=一次触发即锁定（出厂行为）；0=每次经过都触发（跑多圈时用）
        # —— 运行 ——
        "rate": 10.0,
    }

    def __init__(self, bridge=None, camera=None):
        self.bridge = bridge
        self.camera = camera
        self.cv2 = getattr(camera, "cv2", None)
        self.np = None
        try:
            import numpy as np
            self.np = np
        except Exception as exc:  # noqa: BLE001
            print(f"[perception] 未安装 numpy，感知功能关闭: {exc}")
        self.params = dict(self.DEFAULTS)
        self.lock = threading.Lock()
        self.road = {"traffic_light": "UNKNOWN", "crosswalk": False}
        self.metrics = {"state": "UNKNOWN", "raw": "UNKNOWN", "crosswalk": False,
                        "raw_crosswalk": False, "white": 0.0, "valid": 0.0,
                        "papers": 0, "locked": False}
        self.publish_on = False
        self.locked = False          # 人行道"一次触发即锁定"，与出厂脚本一致
        self.annot = None
        self.annot_time = 0.0
        self._light_hist = deque(maxlen=16)
        self._cw_hist = deque(maxlen=16)
        self.enabled = (self.np is not None and self.cv2 is not None
                        and camera is not None and getattr(camera, "enabled", False))
        self.watchers = 0            # 正在看"带识别叠加"画面的客户端数
        self._watch_lock = threading.Lock()
        self.last_error = None
        self.stop_event = threading.Event()
        self.thread = None
        if self.enabled:
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()

    # ---- 参数 / 状态 ----
    def get_params(self):
        with self.lock:
            return dict(self.params)

    def set_params(self, updates):
        with self.lock:
            for k, v in updates.items():
                if k not in self.params:
                    continue
                cur = self.params[k]
                try:
                    nv = float(v) if isinstance(cur, float) else int(round(float(v)))
                except (TypeError, ValueError):
                    continue
                if isinstance(cur, float):
                    nv = max(0.0, nv)
                self.params[k] = nv
            return dict(self.params)

    def reset_latch(self):
        self.locked = False
        self._cw_hist.clear()
        return True

    def set_publish(self, on):
        on = bool(on)
        if self.camera is not None:
            try:
                if on and not self.publish_on:
                    self.camera.acquire()      # 让摄像头跑满帧率
                elif not on and self.publish_on:
                    self.camera.release()
            except Exception:  # noqa: BLE001
                pass
        self.publish_on = on
        return on

    def watch(self, delta):
        """有人/没人看带识别的画面。没人看且没在发布时，识别就歇着，省 CPU。"""
        with self._watch_lock:
            self.watchers = max(0, self.watchers + delta)
            return self.watchers

    @property
    def active(self):
        return bool(self.publish_on) or self.watchers > 0

    def status(self):
        with self.lock:
            return {
                "enabled": self.enabled,
                "active": self.active,
                "watchers": self.watchers,
                "publish": bool(self.publish_on),
                "road": dict(self.road),
                "metrics": {k: v for k, v in self.metrics.items()
                            if k not in ("light_roi", "cw_roi")},
                "params": dict(self.params),
                "age": (round(time.time() - self.annot_time, 2)
                        if self.annot_time else None),
                "error": self.last_error,
            }

    def jpeg(self):
        with self.lock:
            ann = self.annot
        if ann is None or self.cv2 is None:
            return None
        ok, buf = self.cv2.imencode(
            ".jpg", ann, [self.cv2.IMWRITE_JPEG_QUALITY, CONFIG["jpeg_quality"]])
        return buf.tobytes() if ok else None

    # ---- 识别 ----
    @staticmethod
    def _roi_box(w, h, top, bottom, left, right):
        y0 = max(0, min(int(h * top), h - 1))
        y1 = max(y0 + 1, min(int(h * bottom), h))
        x0 = max(0, min(int(w * left), w - 1))
        x1 = max(x0 + 1, min(int(w * right), w))
        return x0, y0, x1, y1

    def _light(self, hsv, w, h, p):
        x0, y0, x1, y1 = self._roi_box(w, h, p["roi_top"], p["roi_bottom"],
                                       p["roi_left"], p["roi_right"])
        roi = hsv[y0:y1, x0:x1]
        v = roi[:, :, 2]
        scores, areas = {}, {}
        for name in ("red", "green"):
            if name == "red":
                m1 = self.cv2.inRange(
                    roi, (p["red_h_lo1"], p["red_s"], p["red_v"]), (p["red_h_hi1"], 255, 255))
                m2 = self.cv2.inRange(
                    roi, (p["red_h_lo2"], p["red_s"], p["red_v"]), (p["red_h_hi2"], 255, 255))
                mask = self.cv2.bitwise_or(m1, m2)
            else:
                mask = self.cv2.inRange(
                    roi, (p["green_h_lo"], p["green_s"], p["green_v"]), (p["green_h_hi"], 255, 255))
            sel = (mask > 0) & (v >= p["score_value_floor"])
            n = int(sel.sum())
            areas[name] = n
            scores[name] = (n * float(v[sel].mean()) / 255.0) if n else 0.0
        raw = "UNKNOWN"
        best = "red" if scores["red"] >= scores["green"] else "green"
        if scores[best] >= p["min_active_score"] and areas[best] >= p["min_component_area"]:
            raw = "RED" if best == "red" else "GREEN"
        return raw, scores, areas, (x0, y0, x1, y1)

    def _crosswalk(self, hsv, w, h, p):
        x0, y0, x1, y1 = self._roi_box(w, h, p["cw_top"], p["cw_bottom"],
                                       p["cw_left"], p["cw_right"])
        roi = hsv[y0:y1, x0:x1]
        total = max(1, roi.shape[0] * roi.shape[1])
        white = ((roi[:, :, 2] >= p["cw_white_min_value"])
                 & (roi[:, :, 1] <= p["cw_white_max_saturation"])).astype(self.np.uint8)
        white_ratio = float(white.sum()) / total
        _, _, stats, cents = self.cv2.connectedComponentsWithStats(white, 8)
        min_blob_area = p["cw_min_blob_area_ratio"] * total
        blobs, valid_area = 0, 0
        cx_min = cx_max = None
        for i in range(1, len(stats)):
            area = int(stats[i, self.cv2.CC_STAT_AREA])
            if area < min_blob_area:
                continue
            bw = int(stats[i, self.cv2.CC_STAT_WIDTH])
            bh = int(stats[i, self.cv2.CC_STAT_HEIGHT])
            if bw <= 0 or bh <= 0:
                continue
            if area / float(bw * bh) < p["cw_min_blob_fill_ratio"]:
                continue
            hw = bh / float(bw)
            if not (p["cw_min_hw_ratio"] <= hw <= p["cw_max_hw_ratio"]):
                continue
            blobs += 1
            valid_area += area
            cx = float(cents[i][0])
            cx_min = cx if cx_min is None else min(cx_min, cx)
            cx_max = cx if cx_max is None else max(cx_max, cx)
        valid_ratio = valid_area / total
        span = 0.0 if cx_min is None else (cx_max - cx_min) / float(roi.shape[1])
        ok = (blobs >= p["cw_min_blobs"]
              and white_ratio >= p["cw_min_white_area_ratio"]
              and valid_ratio >= p["cw_min_valid_area_ratio"]
              and span >= p["cw_min_center_span_ratio"])
        return ok, {"white": white_ratio, "valid": valid_ratio, "papers": blobs,
                    "span": span, "roi": (x0, y0, x1, y1)}

    @staticmethod
    def _stable(hist, raw, need, prev):
        hist.append(raw)
        need = max(1, int(need))
        if need <= 1:
            return raw
        recent = list(hist)[-need:]
        if len(recent) >= need and len(set(recent)) == 1:
            return recent[-1]
        return prev

    def _process(self, frame):
        p = self.get_params()
        h, w = frame.shape[:2]
        hsv = self.cv2.cvtColor(frame, self.cv2.COLOR_BGR2HSV)
        raw_light, scores, areas, lroi = self._light(hsv, w, h, p)
        raw_cw, cwm = self._crosswalk(hsv, w, h, p)

        # 红绿灯：UNKNOWN 不覆盖已确认状态（go.py 只认 GREEN 才会解锁红灯停车）
        prev_light = self.metrics.get("state", "UNKNOWN")
        confirmed = self._stable(self._light_hist, raw_light, p["confirm_frames"], prev_light)
        state = confirmed if confirmed in ("RED", "GREEN") else prev_light

        if self.locked:
            cw = True
        else:
            cw = self._stable(self._cw_hist, raw_cw, p["cw_confirm_frames"],
                              self.metrics.get("crosswalk", False))
            if cw and p.get("cw_lock", 1):
                self.locked = True

        self.metrics = {
            "state": state, "raw": raw_light,
            "red_score": round(scores["red"], 1), "green_score": round(scores["green"], 1),
            "red_area": areas["red"], "green_area": areas["green"],
            "crosswalk": bool(cw), "raw_crosswalk": bool(raw_cw),
            "white": round(cwm["white"], 3), "valid": round(cwm["valid"], 3),
            "papers": cwm["papers"], "span": round(cwm["span"], 3),
            "locked": bool(self.locked), "light_roi": lroi, "cw_roi": cwm["roi"],
        }
        self.road = {"traffic_light": state, "crosswalk": bool(cw)}

        ann = frame.copy()
        self.cv2.rectangle(ann, (lroi[0], lroi[1]), (lroi[2], lroi[3]), (255, 200, 0), 1)
        self.cv2.rectangle(ann, (cwm["roi"][0], cwm["roi"][1]), (cwm["roi"][2], cwm["roi"][3]),
                           (0, 200, 255), 1)
        lcolor = (0, 0, 255) if state == "RED" else ((0, 200, 0) if state == "GREEN" else (150, 150, 150))
        self.cv2.putText(ann, f"LIGHT={state} raw={raw_light} red={scores['red']:.0f} green={scores['green']:.0f}",
                         (8, 22), self.cv2.FONT_HERSHEY_SIMPLEX, 0.55, lcolor, 2)
        ccolor = (0, 215, 255) if cw else (140, 140, 140)
        self.cv2.putText(ann, f"CROSSWALK={'True' if cw else 'False'} raw={raw_cw} papers={cwm['papers']} "
                              f"white={cwm['white']:.2f} valid={cwm['valid']:.2f} span={cwm['span']:.2f}",
                         (8, 46), self.cv2.FONT_HERSHEY_SIMPLEX, 0.45, ccolor, 1)

        with self.lock:
            self.annot = ann
            self.annot_time = time.time()
        if self.publish_on and self.bridge is not None:
            self.bridge.publish_road(json.dumps(self.road))

    def _run(self):
        last_seq = -1
        while not self.stop_event.is_set():
            if not self.enabled:
                time.sleep(1.0)
                continue
            if not self.active:
                time.sleep(0.3)
                continue
            seq, frame = self.camera.latest()
            if frame is None or seq == last_seq:
                time.sleep(0.02)
                continue
            last_seq = seq
            t0 = time.monotonic()
            try:
                self._process(frame)
                self.last_error = None
            except Exception as exc:  # noqa: BLE001
                self.last_error = str(exc)
                print(f"[perception] 处理失败: {exc}")
                time.sleep(0.5)
            dt = 1.0 / max(1.0, self.get_params()["rate"]) - (time.monotonic() - t0)
            if dt > 0:
                time.sleep(dt)

    def stop(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=1.0)


# ---------------------------------------------------------------------------
# ROS 桥：遥控发布 + 地图/激光/路径订阅 + TF
# ---------------------------------------------------------------------------
class RosBridge:
    def __init__(self, teleop_topic):
        self.available = False
        self.node = None
        self.topic = teleop_topic
        self._lin = 1500.0
        self._ang = 90.0
        self._last_cmd = 0.0
        # 遥控“说话窗口”：有人操作时持续发；松开后只补一小段中值，然后闭嘴。
        # 不能一直 20 Hz 发中值，否则会和 /car_cmd_vel 的循迹/导航抢底盘
        # （驱动是“最后一条消息赢”，表现为轮子左右抖、车不走）。
        self._pub_until = 0.0
        self._move_start = 0.0       # 连续非中值指令的起始时刻（安全限时用）
        self._capped = False
        self._latched = False        # 安全锁触发后保持停车，直到收到中值
        # ---- 回放脚本模式 ----
        # 回放线程用 begin_script() 拿一个 token，之后所有 script_command()
        # 都要带同一个 token。手动 set_command() 会让 token 失效，回放线程
        # 下一次下发就会失败并自己退出 —— 这样「人接管」永远优先，而且不会
        # 出现回放线程事后又覆盖手动指令的竞态。
        self.script_mode = False
        self._script_token = 0
        self._last_script_cmd = 0.0
        self.safety = True           # 安全锁：前端可关
        self._safety_off_t = 0.0     # 安全锁被关闭的时刻（0 = 现在是开着的）
        self._safety_src = None      # 是谁关的（IP），方便事后追
        self._safety_until = 0.0     # 解锁有效期到点（0 = 永久/未设）
        self._safety_lease = 300.0   # 上次选择的解锁时长（秒，0=永久）
        self._safety_manual = False  # True = 选了“直到手动上锁”，跳过空闲自动回锁
        self._lock = threading.Lock()
        self._map = None       # dict
        self._scan = None      # dict
        self._plan = None      # list[(x,y)]
        self._map_time = 0.0
        self._scan_time = 0.0
        self._road = None      # dict: 道路感知 {"traffic_light":..,"crosswalk":..}
        self._road_time = 0.0
        # 前方避障（雷达兜底）：正前/正后方近距有障碍就强制回中值
        self.guard = True
        self.guard_dist = 0.8
        self.guard_angle = 35.0
        self.guard_min_points = 2      # 扇区内至少这么多"近距离回波"才算真障碍（抗单点噪声）
        # 舵机中位补偿（单源真相：steer_trim.json，neutral_servo_pwm + trim_deg）。
        # 只影响"发出去的舵机角度"，不影响逻辑输入中值判定；驱动同步由 fix-launch 注入。
        self._steer_center_err = None
        self._steer_center_ver = 1
        self._steer_saved_at = 0.0
        self._driver_probe = None
        self._steer_center = self._load_steer_center()
        self.steer_trim = float(self._steer_center["deg"])
        self._steer_return_cfg, self._steer_return_err = read_steer_return_from_disk()
        self._return_comp = (MM.ReturnCompensator(self._steer_return_cfg)
                             if (MM is not None and hasattr(MM, "ReturnCompensator"))
                             else None)
        self._preview_until = 0.0
        self._preview_ang = 90.0
        self._preview_pwm = 1500
        self._last_motor_move = 0.0
        self._last_fwd_out_t = 0.0
        self._rev_dwell_until = 0.0
        self._rev_boost_start = 0.0
        self._rev_need_release = True  # Web 重启时不知道电调最后行驶的方向
        self._rev_phase = ""
        self._rev_phase_t = 0.0
        self._jog_until = 0.0
        self._client_remote_mesh = False
        # 雷达朝向（0°/90°/180°/270°）：雷达 0° 对应车的哪个方向。
        # 实测发现"前进却按车尾判断"就是雷达装反（0°=车尾）→ 设 180° 即可。
        self.guard_yaw_offset = self._load_yaw()
        # 安装偏置（米）：雷达到"车体外壳"的距离。雷达装在车体内部，原始距离是
        # "雷达到障碍"；减掉偏置才是"车壳到障碍"的净距 —— 前端显示与避障判据都用净距。
        # 默认 0（不校准就是原始距离，行为不变），用界面上"贴住校准"按钮一键标定。
        self.off = {"front": 0.0, "rear": 0.0, "left": 0.0, "right": 0.0}
        self.off_cal = {}              # 校准时读到的原始值（供事后核对）
        self._load_offsets()
        self._guard = None
        self._guard_state = None       # 上一次的拦截状态（只在状态变化时记一条事件）
        # ---- 主动刹车（2026-10-15 撞墙事故后加）----
        # 这车没有刹车：回中位只是断动力，靠滑行停。事故实测："避障在 0.8m 内才
        # 发现 + 当时速度 → 只剩 0.6 秒，滑行距离 > 阈值"，所以避障拦下前进时
        # 补一个**很短的反向点动**把动量吃掉，把停止距离压下来。
        # brake_on/pwm/sec 可以用 /api/guard 或网页调；brake_min_cmd 是"速度门槛"：
        # 指令没超过 1500+这个值（车慢）就不刹车，免得慢慢走时突然往后顿一下。
        self.brake_on = bool(CONFIG.get("brake_enable", True))
        self.brake_pwm = float(CONFIG.get("brake_pwm", 150.0))
        self.brake_sec = float(CONFIG.get("brake_seconds", 0.30))
        self.brake_min_cmd = float(CONFIG.get("brake_min_cmd", 100.0))
        self.brake_cooldown = float(CONFIG.get("brake_cooldown", 0.8))
        self._brake_until = 0.0
        self._brake_last = 0.0
        self._brake_count = 0
        # ---- 直行自测（你开，机器量）----
        # 目的：不靠人眼看前轮、也不靠自动驾驶。用户照常手动直行，后台用 IMU 量
        # "这段直行里航向变了多少 / 用了多久" = 偏航速率(°/s)（同一速度下可比较）。
        # 样本累积起来后线性拟合出"°/s = 0"的微调值。
        self._imu_yaw = None
        self._imu_t = 0.0
        self._odom_yaw = None
        self._front_rule = None      # 正前方 ±8° 中位数距离（"尺子"）
        self._front_rule_t = 0.0
        self._m_on = False
        self._m_t0 = 0.0
        self._m_yaw0 = None
        self._m_oyaw0 = None
        self._m_trim = 0.0
        self._m_pwm = 0.0
        self._m_bad = False
        self._m_end = 0.0
        self._m_yaw_end = None
        self._m_oyaw_end = None
        self._m_d0 = None
        self._scan_geom = None
        self._scan_ang = None
        self._data_lock = threading.Lock()
        self.last_error = None

        # ---- 单点导航（Nav2 action）/ 全图重定位（Trigger 服务）/ 速度看门狗 ----
        # 这几个对象在 ROS 初始化成功后才建；HTTP 侧只读共享字典，不阻塞 executor。
        self.nav_cli = None
        self.reloc_cli = None
        self._nav_lock = threading.Lock()
        self.nav_goal = {
            "state": "idle",          # idle/sending/accepted/executing/succeeded/aborted/canceled/rejected/failed
            "x": None, "y": None, "yaw": None,
            "distance_remaining": None,
            "message": "",
            "sent_at": 0.0, "done_at": 0.0,
            "feedback_t": 0.0,
            "handle": None,           # 不对外序列化
        }
        self.cmd_vel_t = 0.0          # 最近一次 /car_cmd_vel 非零的时刻（看门狗用）
        self.cmd_vel_lin = 0.0
        self.nav_watchdog_sec = float(CONFIG.get("nav_watchdog_sec", 6.0))
        self._nav_loc_check_t = 0.0   # 上次查定位质量的时刻
        self._nav_loc_bad = 0         # 连续几次定位失真

        try:
            import rclpy
            from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
            from nav_msgs.msg import OccupancyGrid, Path, Odometry
            from sensor_msgs.msg import LaserScan, Imu
            from std_msgs.msg import String
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile
            import tf2_ros
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            print(f"[ros] 无法导入 ROS 库，遥控/地图功能关闭(请先 source ROS 环境): {exc}")
            return

        try:
            if not rclpy.ok():
                rclpy.init(args=None)
            self.rclpy = rclpy
            self.Twist = Twist
            self.node = rclpy.create_node("racecar_web")
            self.pub = self.node.create_publisher(Twist, teleop_topic, 10)
            # 导航语义的零速（停车用；linear.x=0 → 底盘 PWM 1500）
            self.cmd_pub = self.node.create_publisher(Twist, "/car_cmd_vel", 10)
            self.competition_stop = self.node.create_publisher(Twist, '/competition/drive', 1)
            self.competition_status = (0, {})
            self.node.create_subscription(String, '/task1/status', self._competition_status, 1)
            # 在地图上点位置/朝向 → /initialpose（自带定位在听；AMCL 已静音）
            self.pose_pub = self.node.create_publisher(
                PoseWithCovarianceStamped, "/initialpose", 10)
            self.String = String
            # 道路感知：既能读别人发的 /road_perception，也能自己发（网页端识别时）
            self.road_pub = self.node.create_publisher(String, "/road_perception", 10)
            # 网页内部状态（5 Hz）：给 blackboxd 记录安全锁/避障/回放/进程，
            # 也让 replayd 知道“视觉近障有没有拦下”。
            self.console_pub = self.node.create_publisher(String, "/racecar_console", 10)
            # /map 同时挂 volatile 和 transient_local 两个订阅，兼容所有地图发布者
            qos_map = QoSProfile(depth=1)
            qos_map_tl = QoSProfile(depth=1)
            qos_map_tl.durability = DurabilityPolicy.TRANSIENT_LOCAL
            self.node.create_subscription(OccupancyGrid, "/map", self._on_map, qos_map)
            self.node.create_subscription(OccupancyGrid, "/map", self._on_map, qos_map_tl)
            self.node.create_subscription(LaserScan, "/scan", self._on_scan, 5)
            self.node.create_subscription(Path, "/plan", self._on_plan, 1)
            self.node.create_subscription(String, "/road_perception", self._on_road, 10)
            # 直行自测用：IMU 航向（主）+ 激光里程计航向（交叉核对）
            self.node.create_subscription(Imu, "/IMU_data", self._on_imu, 20)
            self.node.create_subscription(Odometry, "/odom_rf2o", self._on_odom, 10)
            # 单点导航：Nav2 action 客户端（server_is_ready() 就是「bt_navigator 已 active」）
            try:
                from action_msgs.msg import GoalStatus
                from nav2_msgs.action import NavigateToPose
                from rclpy.action import ActionClient
                self.GoalStatus = GoalStatus
                self.NavigateToPose = NavigateToPose
                self.nav_cli = ActionClient(self.node, NavigateToPose,
                                            "/navigate_to_pose")
            except Exception as exc:  # noqa: BLE001
                print(f"[nav] 单点导航不可用（{exc}）")
            # 全图重定位：调 map_localizer 的 /localizer/relocalize
            try:
                from std_srvs.srv import Trigger
                self.Trigger = Trigger
                self.reloc_cli = self.node.create_client(Trigger,
                                                         "/localizer/relocalize")
            except Exception as exc:  # noqa: BLE001
                print(f"[loc] 重定位服务客户端不可用（{exc}）")
            # 速度看门狗：Nav2 发目标后要能在 /car_cmd_vel 看到非零，否则自动取消
            self.node.create_subscription(Twist, "/car_cmd_vel", self._on_car_cmd, 10)
            self.buffer = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.buffer, self.node)
            self.node.create_timer(0.05, self._tick)
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            self.thread = threading.Thread(target=self.executor.spin, daemon=True)
            self.thread.start()
            self.available = True
            print(f"[ros] 节点就绪：遥控 -> {teleop_topic}，地图 -> /map")
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            print(f"[ros] 初始化失败: {exc}")

    # ---- 回调 ----
    def _on_map(self, msg):
        info = msg.info
        origin = info.origin
        with self._data_lock:
            self._map = {
                "width": info.width,
                "height": info.height,
                "resolution": info.resolution,
                "origin_x": origin.position.x,
                "origin_y": origin.position.y,
                "data": bytes(msg.data),
            }
            self._map_time = time.time()

    def _on_scan(self, msg):
        # 顺便算一个"正前方 ±8° 的中位数距离"当尺子：直行自测要用它证明
        # "这一趟车真的往前走了"（否则车没动也会被当成"走得很直"）。
        vals = []
        a0 = msg.angle_min
        inc = msg.angle_increment
        rmin = msg.range_min
        rmax = msg.range_max
        half = math.radians(8.0)
        pi = math.pi
        tau = 2.0 * pi
        for i, r in enumerate(msg.ranges):
            if not (rmin <= r <= rmax):
                continue
            a = a0 + i * inc
            if a > pi or a <= -pi:
                a = (a + pi) % tau - pi
            if -half <= a <= half:
                vals.append(r)
        med = None
        if vals:
            vals.sort()
            med = vals[len(vals) // 2]
        with self._data_lock:
            self._scan = {
                "angle_min": msg.angle_min,
                "angle_increment": msg.angle_increment,
                "range_min": msg.range_min,
                "range_max": msg.range_max,
                "ranges": tuple(msg.ranges),
            }
            self._front_rule = med          # 正前方尺子读数（米），None=没有效点
            self._front_rule_t = time.time()
            self._scan_time = self._front_rule_t

    def _on_plan(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        with self._data_lock:
            self._plan = pts

    def _on_road(self, msg):
        try:
            payload = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        if not isinstance(payload, dict):
            return
        with self._data_lock:
            self._road = payload
            self._road_time = time.time()

    def road_status(self):
        with self._data_lock:
            return (dict(self._road) if self._road else None), self._road_time

    # ---- 直行自测用的两个回调 ----
    @staticmethod
    def _yaw_of(q):
        return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                       1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def _on_imu(self, msg):
        with self._data_lock:
            self._imu_yaw = self._yaw_of(msg.orientation)
            self._imu_t = time.time()

    def _on_odom(self, msg):
        with self._data_lock:
            self._odom_yaw = self._yaw_of(msg.pose.pose.orientation)

    def publish_road(self, payload_json):
        if not self.available or getattr(self, "road_pub", None) is None:
            return False
        msg = self.String()
        msg.data = payload_json
        self.road_pub.publish(msg)
        return True

    def publish_console(self, payload_json):
        if not self.available or getattr(self, "console_pub", None) is None:
            return False
        try:
            msg = self.String()
            msg.data = payload_json
            self.console_pub.publish(msg)
            return True
        except Exception:  # noqa: BLE001
            return False

    def pub_count(self, topic):
        try:
            return int(self.node.count_publishers(topic)) if self.node else -1
        except Exception:  # noqa: BLE001
            return -1

    # ---- 前方避障：直接用雷达兜底，正前/正后方近了就把前进指令按回中值 ----
    def set_guard(self, on=None, dist=None, angle=None, brake=None,
                  brake_pwm=None, brake_sec=None):
        if on is not None:
            self.guard = bool(on)
        if dist is not None:
            # 下限跟着雷达盲区走：默认 range_min=0.2，所以 0.25 是原来的下限；
            # 把驱动 min_range 调小后（fix_min_range.sh），这里允许到 0.1
            self.guard_dist = max(0.1, min(3.0, float(dist)))
        if angle is not None:
            self.guard_angle = max(5.0, min(90.0, float(angle)))
        # 主动刹车参数（网页上可直接调）
        if brake is not None:
            self.brake_on = bool(brake)
        if brake_pwm is not None:
            self.brake_pwm = max(0.0, min(400.0, float(brake_pwm)))
        if brake_sec is not None:
            self.brake_sec = max(0.0, min(1.5, float(brake_sec)))
        return {"on": self.guard, "dist": self.guard_dist,
                "angle": self.guard_angle, "brake": self.brake_on,
                "brake_pwm": self.brake_pwm, "brake_sec": self.brake_sec}

    def brake_now(self, sec=None, pwm=None):
        """手动刹车：立刻给一段反向点动（不管车速门槛）。"""
        now = time.monotonic()
        with self._lock:
            self._preview_until = 0.0
            self._brake_until = now + (self.brake_sec if sec is None else sec)
            if pwm is not None:
                self.brake_pwm = max(0.0, min(400.0, float(pwm)))
            self._brake_count += 1
            s = self._brake_until - now
            p = self.brake_pwm
        print(f"[brake] 手动刹车 {s:.2f}s / PWM {1500 - p:.0f}", flush=True)
        GUARD_EVENTS.append({"t": time.time(), "ev": "brake_manual",
                             "sec": s, "pwm": round(1500 - p, 1)})
        return {"sec": round(s, 2), "pwm": round(1500 - p, 1)}

    def drift_status(self):
        """直行自测状态：正在量的那趟 + 历史样本 + 拟合出的建议微调。"""
        with self._data_lock:
            yaw = self._imu_yaw
            t = self._imu_t
        age = (round(time.time() - t, 1) if t else None)
        return {
            "active": bool(self._m_on),
            "trim": self.steer_trim,
            "steer_center": self.steer_center_status(),
            "imu_yaw": (round(yaw, 2) if yaw is not None else None),
            "imu_age": age,
            "count": len(DRIFT_SAMPLES),
            "samples": [dict(s, age=round(time.time() - s["t"], 1))
                        for s in list(DRIFT_SAMPLES)[-12:]],
            "fit": drift_fit(),
        }

    def clear_drift(self):
        DRIFT_SAMPLES.clear()
        return {"ok": True, "count": 0}

    def _angles(self, n, inc, a0):
        key = (n, round(inc, 9), round(a0, 9))
        if self._scan_geom != key:
            self._scan_geom = key
            self._scan_ang = [((math.degrees(a0 + i * inc) + 180.0) % 360.0) - 180.0
                              for i in range(n)]
        return self._scan_ang

    def _snap(self):
        with self._data_lock:
            return self._scan

    def _sector_min(self, center_deg, half_deg, snap=None):
        scan = snap if snap is not None else self._snap()
        if not scan:
            return None
        if MM is not None:
            return MM.sector_min(
                scan, center_deg, half_deg,
                angles=self._angles(len(scan["ranges"]),
                                    scan["angle_increment"],
                                    scan["angle_min"]))
        rng = scan["ranges"]
        angs = self._angles(len(rng), scan["angle_increment"], scan["angle_min"])
        rmin = scan["range_min"]
        rmax = min(scan["range_max"], 6.0)
        best = None
        for i, r in enumerate(rng):
            try:
                r = float(r)
            except (TypeError, ValueError):
                continue
            if not (rmin <= r <= rmax):
                continue
            d = abs(((angs[i] - center_deg + 180.0) % 360.0) - 180.0)
            if d <= half_deg and (best is None or r < best[0]):
                best = (r, angs[i])
        return best

    def _sector_hits(self, center_deg, half_deg, dist, snap=None):
        """扇区内"距离小于 dist"的有效回波点数，以及最近距离。
        用点数而不是单点最小值，避免一个噪声点就把前进拦死。"""
        scan = snap if snap is not None else self._snap()
        if not scan:
            return 0, None
        rng = scan["ranges"]
        angs = self._angles(len(rng), scan["angle_increment"], scan["angle_min"])
        rmin = scan["range_min"]
        rmax = min(scan["range_max"], 6.0)
        cnt = 0
        nearest = None
        for i, r in enumerate(rng):
            try:
                r = float(r)
            except (TypeError, ValueError):
                continue
            if not (rmin <= r <= rmax):
                continue
            d = abs(((angs[i] - center_deg + 180.0) % 360.0) - 180.0)
            if d > half_deg:
                continue
            if nearest is None or r < nearest:
                nearest = r
            if r < dist:
                cnt += 1
        return cnt, nearest

    # ---- 安装偏置：把"雷达到障碍"换成"车壳到障碍"的净距 ----
    @staticmethod
    def _side_of(car_deg):
        """车体角度 -> 属于哪一侧（0=车头，逆时针为正，90=左侧）。"""
        a = float(car_deg) % 360.0
        if a <= 45.0 or a >= 315.0:
            return "front"
        if a < 135.0:
            return "left"
        if a < 225.0:
            return "rear"
        return "right"

    def _net(self, raw, car_deg):
        """原始距离 -> 净距（不减到负数）。"""
        if raw is None:
            return None
        return max(0.0, float(raw) - self.off[self._side_of(car_deg)])

    def _sector_net(self, center_deg, half_deg, dist, snap=None):
        """扇区内按"净距"统计：返回 (净距<dist 的点数, 最近净距)。
        净距 = 原始距离 - 该侧安装偏置，所以 dist 说的是"车壳到障碍的余量"。"""
        scan = snap if snap is not None else self._snap()
        if not scan:
            return 0, None
        off = self.off[self._side_of(center_deg)]
        if MM is not None:
            return MM.sector_net(
                scan, center_deg, half_deg, dist, off,
                angles=self._angles(len(scan["ranges"]),
                                    scan["angle_increment"],
                                    scan["angle_min"]))
        rng = scan["ranges"]
        angs = self._angles(len(rng), scan["angle_increment"], scan["angle_min"])
        rmin = scan["range_min"]
        rmax = min(scan["range_max"], 6.0)
        cnt = 0
        nearest = None
        for i, r in enumerate(rng):
            try:
                r = float(r)
            except (TypeError, ValueError):
                continue
            if not (rmin <= r <= rmax):
                continue
            d = abs(((angs[i] - center_deg + 180.0) % 360.0) - 180.0)
            if d > half_deg:
                continue
            net = r - off
            if net < 0.0:
                net = 0.0
            if nearest is None or net < nearest:
                nearest = net
            if net < dist:
                cnt += 1
        return cnt, nearest

    def _nearest_return(self, snap=None):
        """全车最近的那一个有效回波：距离 + 角度（雷达系/车体系）。
        用来精确标定"雷达 0° 到底对着车的哪边"（比 45° 分格准得多）。"""
        scan = snap if snap is not None else self._snap()
        if not scan:
            return None
        if MM is not None:
            ret = MM.nearest_return(
                scan, angles=self._angles(len(scan["ranges"]),
                                          scan["angle_increment"],
                                          scan["angle_min"]))
            if not ret:
                return None
            d, a_radar = ret["dist"], ret["radar_deg"]
        else:
            rng = scan["ranges"]
            angs = self._angles(len(rng), scan["angle_increment"], scan["angle_min"])
            rmin = scan["range_min"]
            rmax = min(scan["range_max"], 6.0)
            best = None
            for i, r in enumerate(rng):
                try:
                    r = float(r)
                except (TypeError, ValueError):
                    continue
                if not (rmin <= r <= rmax):
                    continue
                if best is None or r < best[0]:
                    best = (r, angs[i])
            if best is None:
                return None
            d, a_radar = best
        car_deg = (a_radar - self.guard_yaw_offset) % 360.0
        return {"dist": round(d, 2),
                "radar_deg": round(a_radar % 360.0, 1),
                "car_deg": round(car_deg, 1),
                "side": self._side_of(car_deg),
                "net": round(self._net(d, car_deg), 2)}

    def guard_status(self):
        # 全部用"车体角度"表达（0=车头），内部按雷达朝向换算 —— 这样界面看到的就是
        # 车头/车尾，而不是雷达自己的 0°/180°
        # 关键：整段只取**一个**扫描快照，避免不同字段读到不同帧、数字互相打架
        snap = self._snap()
        # 原始（雷达到障碍）与净距（车壳到障碍，已减安装偏置）都算出来：
        # 显示用净距，调试时还能看到原始值，方便核对校准。
        f_raw = self._sector_min(self._car_ang(0.0), self.guard_angle, snap)
        b_raw = self._sector_min(self._car_ang(180.0), self.guard_angle, snap)
        f = self._net(f_raw[0], 0.0) if f_raw else None
        b = self._net(b_raw[0], 180.0) if b_raw else None
        fcnt, _ = self._sector_net(self._car_ang(0.0), self.guard_angle,
                                   self.guard_dist, snap)
        rcnt, _ = self._sector_net(self._car_ang(180.0), self.guard_angle,
                                   self.guard_dist, snap)
        sec8 = {}
        sec8_raw = {}
        for a in (0, 45, 90, 135, 180, 225, 270, 315):
            m = self._sector_min(self._car_ang(a), 22.5, snap)
            sec8_raw[str(a)] = round(m[0], 2) if m else None
            sec8[str(a)] = round(self._net(m[0], a), 2) if m else None
        now = time.time()
        if not GUARD_LOG or now - GUARD_LOG[-1]["t"] > 0.5:
            GUARD_LOG.append({
                "t": now, "dist": self.guard_dist,
                "front": round(f, 2) if f is not None else None,
                "rear": round(b, 2) if b is not None else None,
                "fh": fcnt, "rh": rcnt, "blocked": bool(self._guard),
                "cmd": self._lin, "sec": sec8,
            })
        return {
            "on": bool(self.guard),
            "dist": self.guard_dist,
            "angle": self.guard_angle,
            "min_points": self.guard_min_points,
            "yaw": self.guard_yaw_offset,
            "hard": CONFIG.get("guard_hard_dist", 0.4),
            "brake": bool(self.brake_on),
            "brake_pwm": self.brake_pwm,
            "brake_sec": self.brake_sec,
            "brake_min_cmd": self.brake_min_cmd,
            "brake_active": time.monotonic() < self._brake_until,
            "brake_count": self._brake_count,
            "blocked": self._guard,
            "front": round(f, 2) if f is not None else None,
            "rear": round(b, 2) if b is not None else None,
            "front_raw": round(f_raw[0], 2) if f_raw else None,
            "front_rule": (round(self._front_rule, 2)
                           if self._front_rule is not None else None),
            "rear_raw": round(b_raw[0], 2) if b_raw else None,
            "front_hits": fcnt,
            "rear_hits": rcnt,
            "sectors": sec8,
            "sectors_raw": sec8_raw,
            "off": dict(self.off),
            "off_cal": dict(self.off_cal),
            "nearest": self._nearest_return(snap),
            "scan": bool(self._scan),
        }

    # ---- 雷达朝向（0° 对应车的哪个方向） ----
    def _yaw_file(self):
        return os.path.join(CONFIG.get("workspace", "."), "guard_yaw.json")

    def _load_yaw(self):
        try:
            with open(self._yaw_file(), "r", encoding="utf-8") as f:
                return float(json.load(f).get("deg", 0.0)) % 360.0
        except Exception:  # noqa: BLE001
            return 0.0

    def set_guard_yaw(self, deg):
        try:
            deg = float(deg) % 360.0
        except (TypeError, ValueError):
            return self.guard_yaw_offset
        with self._lock:
            self.guard_yaw_offset = deg
        try:
            with open(self._yaw_file(), "w", encoding="utf-8") as f:
                json.dump({"deg": deg}, f)
        except Exception as e:  # noqa: BLE001
            print(f"[guard] 雷达朝向保存失败: {e}", flush=True)
        print(f"[guard] 雷达朝向 -> {deg:g}°（0=0° 朝车头）", flush=True)
        return deg

    def _car_ang(self, car_deg):
        """车体角度 -> 雷达角度（叠加朝向偏移）。"""
        return (float(car_deg) + float(self.guard_yaw_offset)) % 360.0

    # ---- 统一舵机中位补偿（steer_trim.json：neutral_servo_pwm 为唯一权威值） ----
    def _trim_file(self):
        return os.path.join(CONFIG.get("workspace", "."), "steer_trim.json")

    def _load_steer_center(self):
        cfg, err = read_steer_center_from_disk()
        with self._lock:
            self._steer_center = dict(cfg)
            self._steer_center_err = err
            self.steer_trim = float(cfg["deg"])
        return cfg

    def _load_trim(self):
        return float(self._load_steer_center()["deg"])

    def steer_center_status(self):
        with self._lock:
            cfg = dict(self._steer_center)
            err = self._steer_center_err
            ver = int(self._steer_center_ver)
            saved_at = float(self._steer_saved_at)
            probe = dict(self._driver_probe) if self._driver_probe else None
        u0 = int(cfg["neutral_servo_pwm"])
        deg = float(cfg["deg"])
        lo, hi = steer_ang_range(deg)
        center_ang = 90.0 + deg
        if MM is not None:
            l_cap, r_cap = MM.servo_pwm_caps(u0)
        else:
            l_cap = max(0.0, min(400.0, 1900.0 - u0))
            r_cap = max(0.0, min(400.0, u0 - 1100.0))
        restart_needed = False
        if probe and probe.get("neutral_servo_pwm") is not None:
            try:
                restart_needed = int(round(float(probe["neutral_servo_pwm"]))) != u0
            except (TypeError, ValueError):
                restart_needed = (u0 != 1500)
        else:
            latest_start = 0.0
            for k in ("car", "nav", "nav_one"):
                p = PROCESSES.get(k)
                if p is not None and p.running():
                    latest_start = max(latest_start, float(getattr(p, "started_at", 0.0) or 0.0))
            if saved_at > 0 and (latest_start <= 0 or saved_at > latest_start):
                restart_needed = True
            elif u0 != 1500 and (proc_running("racecar_driver_node") if self.available else False):
                restart_needed = True
        return {
            **cfg,
            "error": err,
            "config_version": ver,
            "ang_min": round(lo, 2),
            "ang_max": round(hi, 2),
            "center_ang": round(center_ang, 2),
            "effective_left_deg": round(max(0.0, center_ang - lo), 2),
            "effective_right_deg": round(max(0.0, hi - center_ang), 2),
            "nav_headroom_left_pwm": round(l_cap, 1),
            "nav_headroom_right_pwm": round(r_cap, 1),
            "driver_probe": probe,
            "driver_verified": bool(probe and probe.get("ok")),
            "restart_needed": bool(restart_needed),
        }

    def set_steer_center(self, deg=None, *, pwm=None, offset_pwm=None, pwm_type=None):
        with self._lock:
            cur = dict(self._steer_center)
        if MM is not None:
            cand = MM.parse_steer_center_update(
                pwm=pwm, offset_pwm=offset_pwm, deg=deg, pwm_type=pwm_type, cur=cur)
            saved = MM.save_steer_center(self._trim_file(), cand)
        else:
            if deg is None or isinstance(deg, bool):
                raise ValueError("缺少有效 deg")
            dval = float(deg)
            if not math.isfinite(dval) or abs(dval) > 15.0:
                raise ValueError("deg 超出 ±15°")
            u0 = max(1334, min(1666, int(round(1500.0 - dval * 2000.0 / 180.0))))
            saved = {
                "version": 2, "neutral_servo_pwm": u0, "offset_pwm": u0 - 1500,
                "deg": round((1500 - u0) * 0.09, 3),
                "neutral_servo_pwm_type": cur.get("neutral_servo_pwm_type", "unknown"),
                "tier": "normal", "updated_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
            }
            tmp = self._trim_file() + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(saved, f, ensure_ascii=False, indent=2)
                f.write("\n")
            os.replace(tmp, self._trim_file())
        with self._lock:
            self._steer_center = dict(saved)
            self._steer_center_err = None
            self.steer_trim = float(saved["deg"])
            self._steer_center_ver += 1
            self._steer_saved_at = time.time()
        print(
            f"[trim] 舵机中位 -> PWM {saved['neutral_servo_pwm']} "
            f"({saved['offset_pwm']:+d} µs / {saved['deg']:+.2f}°)",
            flush=True,
        )
        return dict(saved)

    def set_trim(self, deg):
        return float(self.set_steer_center(deg=deg)["deg"])

    def steer_return_status(self):
        now = time.monotonic()
        with self._lock:
            cfg = dict(self._steer_return_cfg)
            err = self._steer_return_err
            rc = self._return_comp
            active = bool(rc is not None and rc.is_active(now))
        kp = int(cfg.get("kick_pwm", 11))
        return {
            **cfg,
            "kick_deg": round(kp * 0.09, 3),
            "active": active,
            "error": err,
        }

    def set_steer_return(self, *, enabled=None, kick_pwm=None, move_sec=None,
                         stop_sec=None, min_turn_deg=None, reverse_servo_pwm=None):
        with self._lock:
            cur = dict(self._steer_return_cfg)
            if reverse_servo_pwm is not None and (
                    self.script_mode or self._lin != 1500.0 or self._ang != 90.0
                    or time.monotonic() < self._brake_until):
                raise ValueError("请先停车回正，再保存倒车舵机值")
        cand = dict(cur)
        if reverse_servo_pwm is not None:
            cand["reverse_servo_pwm"] = reverse_servo_pwm
        if enabled is not None:
            cand["enabled"] = enabled
        if kick_pwm is not None:
            cand["kick_pwm"] = kick_pwm
        if move_sec is not None:
            cand["move_sec"] = move_sec
        if stop_sec is not None:
            cand["stop_sec"] = stop_sec
        if min_turn_deg is not None:
            cand["min_turn_deg"] = min_turn_deg
        if MM is not None and hasattr(MM, "save_steer_return"):
            saved = MM.save_steer_return(steer_return_file(), cand)
        else:
            raise ValueError("回正补偿模块不可用")
        with self._lock:
            self._steer_return_cfg = dict(saved)
            self._steer_return_err = None
            if self._return_comp is not None:
                self._return_comp.update_config(saved)
        print(
            f"[return_comp] 回正补偿 -> {'开' if saved['enabled'] else '关'} · "
            f"{saved['kick_pwm']} µs ({saved['kick_pwm']*0.09:.2f}°) · "
            f"行驶 {saved['move_sec']:.2f}s / 静止 {saved['stop_sec']:.2f}s",
            flush=True,
        )
        return dict(saved)

    def note_client_ip(self, ip):
        with self._lock:
            self._client_remote_mesh = str(ip or "").startswith("10.126.126.")

    def jog_command(self, lin, ang, dur_sec):
        """设置指令和点动截止时间共用一把锁，停止/接管后没有延时回调重新给油。"""
        dur = max(0.10, min(2.0, float(dur_sec)))
        self.set_command(lin, ang, jog_sec=dur)

    def _reverse_output(self, now, lin, near):
        """每拍只处理仍有效的同一条倒车指令。换向中途松手、失联或遇障不能自动续跑。"""
        with self._lock:
            phase = self._rev_phase
            if not phase or self.script_mode or self._lin != CONFIG["reverse_assist_pwm"]:
                return 1500.0
            if (self._guard or not self.guard or not self.safety or now < self._brake_until
                    or near is None or near < self.guard_dist
                    or not 0 <= time.time() - self._scan_time <= 0.35):
                self._rev_phase = ""
                self._jog_until = self._move_start = 0.0
                self._lin, self._ang = 1500.0, 90.0
                self._latched = True
                return 1500.0
            if lin >= 1499:  # 前进后原有的中立等待还未结束
                return 1500.0
            if phase == "wait":
                self._rev_phase, self._rev_phase_t = "request", now
            elif phase == "request" and now - self._rev_phase_t >= CONFIG["reverse_request_sec"]:
                self._rev_phase, self._rev_phase_t = "release", now
                return 1500.0
            elif phase == "release":
                # 按住方向键时必须收到松油门阶段之后的续按，不能凭旧心跳恢复。
                if (now - self._rev_phase_t < CONFIG["reverse_release_sec"]
                        or self._last_cmd <= self._rev_phase_t):
                    return 1500.0
                self._rev_phase = "drive"
                self._rev_need_release = False
            return lin

    def start_steer_preview(self, pwm, sec=0.8):
        """安全只打舵不走电机的中位标定预览（不修改持久化配置，不清安全锁）。"""
        if not self.available:
            raise RuntimeError("ROS 不可用")
        if MM is not None:
            u = MM._parse_strict_int(pwm, "pwm")
            dur = MM._parse_strict_float(sec, "sec")
        else:
            if isinstance(pwm, bool):
                raise ValueError("pwm 必须是整数")
            u = int(pwm)
            dur = float(sec)
            if not math.isfinite(dur):
                raise ValueError("sec 无效")
        if not (1100 <= u <= 1900):
            raise ValueError("预览 pwm 超出安全范围 1100..1900（当前 %d）" % u)
        dur = max(0.2, min(2.0, dur))
        ang = max(54.0, min(126.0, 90.0 + (1500 - u) * 0.09))
        now = time.monotonic()
        with self._lock:
            if self.script_mode:
                raise RuntimeError("正在回放动作，不能预览舵机")
            if now < self._brake_until:
                raise RuntimeError("正在主动刹车，请稍后预览")
            if abs(self._lin - 1500.0) > 1.0:
                raise RuntimeError("电机未回中，不能预览舵机")
            if self._last_motor_move > 0.0 and now - self._last_motor_move < 0.5:
                raise RuntimeError("车辆刚停稳，请等 0.5 s 再预览")
            self._preview_pwm = u
            self._preview_ang = ang
            self._preview_until = now + dur
            if self._return_comp is not None:
                self._return_comp.reset()
        return {"pwm": u, "ang": round(ang, 2), "sec": round(dur, 2)}

    def stop_steer_preview(self):
        with self._lock:
            was_active = self._preview_until > time.monotonic()
            self._preview_until = 0.0
            trim = self.steer_trim
        if was_active and self.available and getattr(self, "pub", None) is not None:
            try:
                _lin, pub_ang = clamp_publish(1500.0, 90.0, trim)
                m = self.Twist()
                m.linear.x = 1500.0
                m.angular.z = float(pub_ang)
                self.pub.publish(m)
            except Exception:  # noqa: BLE001
                pass
        return True

    # ---- 安装偏置（净距校准）：offsets.json ----
    def _off_file(self):
        return os.path.join(CONFIG.get("workspace", "."), "offsets.json")

    def _load_offsets(self):
        try:
            with open(self._off_file(), "r", encoding="utf-8") as f:
                d = json.load(f)
        except Exception:  # noqa: BLE001
            return
        if not isinstance(d, dict):
            return
        for k in ("front", "rear", "left", "right"):
            try:
                self.off[k] = max(0.0, min(2.0, float(d.get(k, 0.0))))
            except (TypeError, ValueError):
                pass
        cal = d.get("cal")
        if isinstance(cal, dict):
            self.off_cal = cal

    def _save_offsets(self):
        try:
            with open(self._off_file(), "w", encoding="utf-8") as f:
                json.dump({"front": self.off["front"], "rear": self.off["rear"],
                           "left": self.off["left"], "right": self.off["right"],
                           "cal": self.off_cal}, f)
        except Exception as e:  # noqa: BLE001
            print(f"[cal] 安装偏置保存失败: {e}", flush=True)

    def set_offsets(self, vals):
        for k, v in (vals or {}).items():
            if k in self.off and v is not None and v != "":
                try:
                    self.off[k] = max(0.0, min(2.0, float(v)))
                except (TypeError, ValueError):
                    pass
        self._save_offsets()
        print(f"[cal] 安装偏置 -> {self.off} m", flush=True)
        return dict(self.off)

    def cal_offset(self, side, actual=0.0):
        """校准某一侧的安装偏置。
        actual = 障碍物到**车壳**的实际间距（米）：
          - 贴住该侧 → 0
          - 或量一个已知间距（如拿尺子摆在正前 0.5m）→ 0.5，更准（不受雷达盲区影响）
        偏置 = 本侧当前最近回波 - actual。
        """
        center = {"front": 0.0, "rear": 180.0,
                  "left": 90.0, "right": 270.0}.get(side)
        if center is None:
            return None, "side 只能是 front/rear/left/right"
        try:
            actual = max(0.0, min(5.0, float(actual)))
        except (TypeError, ValueError):
            actual = 0.0
        snap = self._snap()
        if not snap:
            return None, "雷达数据还没到"
        m = self._sector_min(self._car_ang(center), 45.0, snap)
        if not m:
            return None, (f"{side} 这一侧现在没有有效回波 —— 障碍贴太近（进了雷达盲区 0.2m）？"
                          f"还是超出了量程？把障碍挪远一点再点一次，或用「已知间距」方式校准")
        val = max(0.0, min(2.0, float(m[0]) - actual))
        self.off[side] = val
        self.off_cal[side] = {"raw": round(float(m[0]), 2), "actual": round(actual, 2)}
        self._save_offsets()
        print(f"[cal] {side} 安装偏置 -> {val:.2f} m"
              f"（原始读数 {m[0]:.2f} m - 实际间距 {actual:.2f} m）", flush=True)
        return val, None

    def lock_state(self):
        """安全锁内部状态（排查"指令发了但车不理"用）。"""
        with self._lock:
            return {
                "latched": bool(self._latched),
                "capped": bool(self._capped),
                "safety": bool(self.safety),
                "off_for": (round(time.monotonic() - self._safety_off_t, 1)
                            if self._safety_off_t else 0.0),
                "off_src": self._safety_src,
                "lease_sec": round(self._safety_lease, 1),
                "lease_left": (round(max(0.0, self._safety_until
                                           - time.monotonic()), 1)
                               if (not self.safety and self._safety_until)
                               else None),
                "manual": bool(self._safety_manual),
                "lin": self._lin,
                "ang": self._ang,
                "since_last_cmd": round(time.monotonic() - self._last_cmd, 3),
                "move_seconds": (round(time.monotonic() - self._move_start, 3)
                                 if self._move_start else 0.0),
                "script_mode": bool(self.script_mode),
                "script_token": int(self._script_token),
                "since_script": (round(time.monotonic() - self._last_script_cmd, 3)
                                 if self._last_script_cmd else 0.0),
            }

    def _competition_status(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict) and data.get('run_id'):
                self.competition_status = (time.monotonic(), data)
        except (ValueError, TypeError):
            pass

    def _tick(self):
        vm = getattr(self, 'vehicle', None)
        if vm and vm.mode in ('stopped', 'finished', 'saving'):
            # Also cover a restarted supervisor, residual drivers and brake pulses.
            self.quiet()
            for publisher in (self.competition_stop, self.cmd_pub):
                try:
                    publisher.publish(self.Twist())
                except Exception as exc:
                    self.last_error = '停车输出未确认：' + str(exc)
            return
        if vm and vm.mode in ('preparing', 'ready', 'starting', 'running'):
            return
        now = time.monotonic()
        script_timed_out = False
        safety_note = None
        with self._lock:
            if self._jog_until > 0.0:
                if now < self._jog_until:
                    self._last_cmd = now
                else:
                    self._jog_until = 0.0
                    self._lin, self._ang = 1500.0, 90.0
                    self._move_start = 0.0
                    self._last_cmd = now
                    self._pub_until = max(self._pub_until, now + 0.30)
            # 回放线程每 50ms 喂一次；0.30s 是 6 倍余量，板子负载高时不至于误杀。
            base_to = float(CONFIG.get("cmd_timeout", 0.6))
            if self._client_remote_mesh:
                base_to = max(base_to, float(CONFIG.get("remote_cmd_timeout", 0.85)))
            timeout = 0.30 if self.script_mode else base_to
            if now - self._last_cmd > timeout:
                self._lin, self._ang = 1500.0, 90.0
                self._move_start = 0.0
            # 回放脚本看门狗：线程卡死/异常时不能留在“无限连动”状态。
            # 先回中，再让 token 失效，最后通知回放器收尾。
            if self.script_mode and now - self._last_script_cmd > 0.55:
                self.script_mode = False
                self._script_token += 1
                self._lin, self._ang = 1500.0, 90.0
                self._move_start = 0.0
                self._last_cmd = now
                self._pub_until = now + 0.20
                if self._return_comp is not None:
                    self._return_comp.reset()
                script_timed_out = True
            # 安全限时：开着安全锁时，连续非中值超过上限就强制回中值，防止一直前进撞车。
            # 回放有自己的总时长上限，这里不套 1.5s（否则长动作必被截）。
            cap = 0 if self.script_mode else (
                CONFIG.get("max_move_seconds", 0) if self.safety else 0)
            if cap > 0 and self._move_start and now - self._move_start > cap:
                self._lin, self._ang = 1500.0, 90.0
                self._move_start = 0.0
                self._latched = True
                self._m_bad = True      # 被安全限时掐断的趟，不做直行自测样本
                if not self._capped:
                    self._capped = True
                    print(f"[safety] 连续运动超过 {cap}s，已自动停车（松手后才能再动）")
            if self.script_mode or self._lin != CONFIG["reverse_assist_pwm"]:
                self._rev_phase = ""
            assisted = bool(self._rev_phase)
            cmd_lin, cmd_ang = self._lin, self._ang
            lin, ang = self._lin, self._ang
            start = self._move_start
            if abs(lin - 1500.0) > 1.0 or now < self._brake_until or self.script_mode:
                self._preview_until = 0.0
            preview_active = (self._preview_until > 0.0 and now <= self._preview_until
                              and not self.script_mode)
            preview_expired = (self._preview_until > 0.0 and now > self._preview_until
                               and not self.script_mode)
            if preview_expired:
                self._preview_until = 0.0
            preview_ang = self._preview_ang
            # 解锁有效期到点：自动重新上锁并回中（比“一直关着”安全）。
            if (not self.safety and self._safety_until
                    and now >= self._safety_until):
                self.safety = True
                self._safety_until = 0.0
                self._safety_off_t = 0.0
                self._safety_src = None
                self._safety_manual = False
                self._capped = False
                self._latched = True
                self._lin, self._ang = 1500.0, 90.0
                self._move_start = 0.0
                self._last_cmd = now
                self._pub_until = now + 0.25
                print("[safety] 解锁有效期到点，已自动重新上锁并回中", flush=True)
                safety_note = "lease"
            # 安全网：安全锁被人为关掉后（例如体检脚本中途被打断），只要"关着的
            # 时间够久"且"最近没人操作"，就自动重新锁上，不让它悄悄一直关着。
            # 但用户明确选了“直到手动上锁”时不要抢他的选择。
            if (not self.safety and self._safety_off_t
                    and not self._safety_manual
                    and not self._safety_until
                    and now - self._safety_off_t > CONFIG.get("safety_idle_rearm", 300.0)
                    and now - self._last_cmd > 60.0):
                self.safety = True
                self._safety_off_t = 0.0
                self._safety_until = 0.0
                self._safety_src = None
                self._safety_manual = False
                self._capped = False
                self._latched = False
                print("[safety] 安全锁被关闭后长时间无人操作，已自动重新锁上")
                safety_note = "idle"
        if safety_note and self.safety:
            switch_note_default("safety", safety_note)
        if script_timed_out and REPLAY is not None:
            REPLAY.force_stop("回放线程超时", brake=False)
        # 前方避障：正前（或正后）方太近就回中值，宁可不动。这是"雷达兜底"，
        # 不管是谁在下发速度（网页遥控 / 键盘 / 点动），都从这里过一道。
        self._guard = None
        near = None
        if self.guard and abs(lin - 1500.0) > 1.0 and now >= self._brake_until:
            fwd = lin > 1500.0
            # 前进看"车头"、后退看"车尾"（车体坐标，内部按 guard_yaw_offset 换算到雷达角度）
            # 判据用"净距"（原始距离 - 该侧安装偏置），所以阈值说的是"车壳到障碍还有多远"
            cnt, near = self._sector_net(self._car_ang(0.0 if fwd else 180.0),
                                         self.guard_angle, self.guard_dist)
            # 两条判据：
            #   ① 阈值内回波点 ≥ guard_min_points（抗单点噪声）
            #   ② 只要有 1 个点进了"硬停圈"（默认 0.4m）也直接停 ——
            #      细目标（人的腿、锥桶边缘）常常只回 1-2 个点，凑不够点数会漏拦
            hard = CONFIG.get("guard_hard_dist", 0.4) or 0.0
            hard_hit = bool(hard) and near is not None and near <= hard
            blocked = None
            if cnt >= self.guard_min_points or hard_hit:
                if hard_hit and cnt < self.guard_min_points:
                    why = (f"最近净距 {near:.2f}m 进了 {hard:.2f}m 硬停圈"
                           f"（雷达只回了 {cnt} 个点，也按障碍算）")
                else:
                    why = f"{self.guard_dist}m 阈值内 {cnt} 个回波点（净距）"
                blocked = {"dir": "前" if fwd else "后",
                           "dist": round(near, 2) if near is not None else None,
                           "points": cnt,
                           "angle": self.guard_angle,
                           "net": True,
                           "why": why}
            # ② 视觉近障（补雷达的"矮障碍"盲区：雷达只在一个水平面上扫，
            #    矮箱子/锥桶/鞋它天生看不见；摄像头俯视可以）
            if blocked is None and fwd and NEARFIELD is not None and NEARFIELD.blocks():
                st = NEARFIELD.status()
                blocked = {"dir": "前", "dist": None, "points": 0,
                           "angle": self.guard_angle, "visual": True,
                           "score": st.get("score"), "thr": st.get("thr"),
                           "why": (f"视觉近障：正前下方有近距离物体"
                                   f"（score {st.get('score')} > {st.get('thr')}，"
                                   f"雷达平面看不到的矮障碍）")}
            if blocked:
                self._guard = blocked
                lin = 1500.0
                if self._guard_state != "blocked":
                    self._guard_state = "blocked"
                    GUARD_EVENTS.append({
                        "t": time.time(), "ev": "block",
                        "dir": blocked["dir"], "dist": blocked["dist"],
                        "points": blocked["points"], "thr": self.guard_dist,
                        "visual": blocked.get("visual", False),
                        "why": blocked["why"], "cmd": self._lin})
                    print(f"[guard] 拦下{'前' if fwd else '后'}进：{blocked['why']}"
                          f"（指令 lin={self._lin:g}）", flush=True)
                # ---- 主动刹车：真拦下「前进」时，补一个很短的反向点动 ----
                # 只在"指令速度够快"时刹（慢走不顿），并且有冷却，避免连续点。
                if (fwd and self.brake_on and self.brake_pwm > 0
                        and self.brake_sec > 0
                        and (self._lin - 1500.0) >= self.brake_min_cmd
                        and now - self._brake_last >= self.brake_cooldown):
                    self._brake_until = now + self.brake_sec
                    self._brake_last = now
                    self._brake_count += 1
                    print(f"[brake] 反向点动刹车：{self.brake_sec:.2f}s / "
                          f"PWM {1500 - self.brake_pwm:.0f}"
                          f"（拦下时指令 {self._lin:g}）", flush=True)
                    GUARD_EVENTS.append({
                        "t": time.time(), "ev": "brake",
                        "sec": self.brake_sec,
                        "pwm": round(1500 - self.brake_pwm, 1),
                        "cmd": self._lin})
            elif self._guard_state == "blocked":
                self._guard_state = "clear"
                GUARD_EVENTS.append({"t": time.time(), "ev": "clear", "cmd": self._lin})
        # 前进 -> 倒车电调中立保护 + 倒车起步补偿：
        #   1) 许多电调从前进(>1500)直接切 <1500 会把第一次反向当刹车锁死而不后退；
        #      这里若距最近一次前进输出不足 reverse_neutral_dwell (0.32s)，先自动发 1500 中位过渡，随后平滑进倒车。
        #   2) 倒车起步用独立的 _rev_boost_start 计时（防止前进阶段已占满 _move_start 导致切倒车时丢失起步推力）。
        rb = CONFIG.get("reverse_boost", 0.0) or 0.0
        if lin < 1499.0 and now >= self._brake_until:
            dwell = 0.0 if self.script_mode else float(CONFIG.get("reverse_neutral_dwell", 0.32) or 0.0)
            if dwell > 0.0 and self._last_fwd_out_t > 0.0 and (now - self._last_fwd_out_t) < dwell:
                self._rev_dwell_until = max(self._rev_dwell_until, self._last_fwd_out_t + dwell)
            if not self.script_mode and now < self._rev_dwell_until:
                lin = 1500.0
                self._rev_boost_start = 0.0
                with self._lock:
                    self._pub_until = max(self._pub_until, self._rev_dwell_until + 0.35)
            else:
                if self._rev_boost_start == 0.0:
                    self._rev_boost_start = now
                if rb > 0 and (now - self._rev_boost_start) < CONFIG.get("reverse_boost_seconds", 0.3):
                    lin = min(lin, 1500.0 - rb)
        else:
            self._rev_boost_start = 0.0
            if lin > 1501.0:
                self._rev_dwell_until = 0.0
        if assisted:
            lin = self._reverse_output(now, lin, near)
        # 刹车脉冲：覆盖成反向（放最后，避免被倒车起步补偿削掉力度）
        if now < self._brake_until:
            lin = 1500.0 - self.brake_pwm

        # 转向回正消回差脉冲：先计算本拍补偿舵角，并确保脉冲结束后至少再发 0.25s 纯中位帧
        kick_active = False
        should_pub = False
        with self._lock:
            rc = self._return_comp
            # 仅对实测档的直线倒车使用单车标定。换向松油门期间保持同一舵角，
            # 真正停车交由回正逻辑处理。手动转弯、其他中位、脚本和刹车不叠加。
            if (assisted and self._rev_phase in ("request", "release", "drive")
                    and not self.script_mode and self.guard and self.safety
                    and ang == self._ang == 90.0 and self.steer_trim == 0.0
                    and now >= self._brake_until and rc is not None and rc.enabled):
                pwm = self._steer_return_cfg.get("reverse_servo_pwm", 1500)
                ang = 90.0 + MM.pwm_to_trim_deg(pwm)
                cmd_ang = ang  # 录下实际请求，回放不再额外补一次
            comp_ang = ang
            if preview_active and rc is not None:
                rc.reset()
            should_pub = (now <= self._pub_until) or bool(rc is not None and rc.is_active(now))
            if should_pub and rc is not None and not preview_active and not preview_expired:
                was_active = rc.is_active(now)
                comp_ang = rc.step(ang, now, moving=(abs(lin - 1500.0) > 1.0))
                kick_active = rc.is_active(now)
                if kick_active:
                    self._pub_until = max(self._pub_until, rc.until + 0.25)
                elif was_active:
                    self._pub_until = max(self._pub_until, now + 0.25)
                should_pub = (now <= self._pub_until)

        # ---- 直行自测：指令是"前进 + 方向正"时，量这趟的航向变化 ----
        # 不靠人眼看前轮、也不靠自动驾驶：用户照常手动直行，这里用 IMU 量
        # "这趟直行航向变了多少、用了多久"= 偏航速率(°/s)。同一速度下可横向比较，
        # 样本攒够就线性拟合出"°/s=0"的微调值。
        want = (cmd_lin - 1500.0) >= 53.0 and abs(cmd_ang - 90.0) < 1.0 and not kick_active
        if want and not self._m_on:
            self._m_on = True
            self._m_t0 = now
            with self._data_lock:
                self._m_yaw0 = self._imu_yaw
                self._m_oyaw0 = self._odom_yaw
                self._m_d0 = self._front_rule
            self._m_trim = self.steer_trim
            self._m_pwm = cmd_lin - 1500.0
            self._m_end = 0.0
            self._m_bad = False
        elif not want and self._m_on:
            self._m_on = False
            end_t = self._m_end or now
            dur = end_t - self._m_t0
            with self._data_lock:
                if self._m_end:
                    y1, oy1 = self._m_yaw_end, self._m_oyaw_end
                else:
                    y1, oy1 = self._imu_yaw, self._odom_yaw
                d1 = self._front_rule
            travel = (self._m_d0 - d1
                      if (self._m_d0 is not None and d1 is not None) else None)
            if (dur >= 0.7 and not self._m_bad
                    and self._m_yaw0 is not None and y1 is not None):
                dy = _wrap180(y1 - self._m_yaw0)
                rate = dy / dur
                doy = (_wrap180(oy1 - self._m_oyaw0)
                       if (oy1 is not None and self._m_oyaw0 is not None)
                       else None)
                # 关键：证明"车真的动了"。位移太小（<10cm）说明多半没走动或被挡住，
                # 这种"很直"是假的，不记样本。
                if travel is None:
                    print("[drift] 这趟没有雷达尺子读数，跳过", flush=True)
                elif travel < 0.10:
                    print(f"[drift] 这趟只走了 {travel*100:.0f} cm —— 多半没走动"
                          f"（PWM+{self._m_pwm:.0f} 不够/被挡住），不记样本",
                          flush=True)
                else:
                    DRIFT_SAMPLES.append({
                        "t": time.time(), "trim": self._m_trim,
                        "pwm": round(self._m_pwm), "dur": round(dur, 2),
                        "dyaw": round(dy, 2), "rate": round(rate, 2),
                        "travel": round(travel, 3),
                        "per_m": round(dy / travel, 1),
                        "odom_rate": (round(doy / dur, 2) if doy is not None
                                      else None)})
                    print(f"[drift] 直行自测：微调 {self._m_trim:+.1f}° / "
                          f"PWM+{self._m_pwm:.0f} {dur:.1f}s 走了 {travel:.2f}m，"
                          f"航向 {dy:+.2f}° → {rate:+.2f} °/s / "
                          f"{dy/travel:+.1f} °/m"
                          f"（里程计 "
                          f"{('%.2f' % (doy / dur)) if doy is not None else 'n/a'}"
                          f" °/s）", flush=True)
        if self._m_on and self._guard is not None and not self._m_end:
            # 这一趟中途被避障拦下：把测量窗口**截到拦下那一刻**（而不是整趟作废），
            # 这样紧凑房间里"快到墙边才被拦"的趟也能用。
            self._m_end = now
            with self._data_lock:
                self._m_yaw_end = self._imu_yaw
                self._m_oyaw_end = self._odom_yaw

        # ---- 录制：只记「人下的命令」，不记避障/刹车/起步补偿/trim ----
        # cmd_lin/cmd_ang 是取得锁时的用户命令；安全限时和看门狗回中已经
        # 反映在里面。回放时这些安全层会重新生效。
        if REC is not None and REC.running and not self.script_mode:
            rec_speed = (lin if assisted else cmd_lin) - 1500.0
            if now < self._brake_until:
                # 主动刹车/避障点刹期间，车实际是被反向点动的；
                # 不把这段录成「继续前进」，而是记成停顿（event 仍保留）。
                rec_speed = 0.0
            REC.sample(now, rec_speed, cmd_ang - 90.0,
                       {"guard": self._guard is not None,
                        "brake": now < self._brake_until,
                        "capped": self._capped})

        # 舵机静态中位预览（优先且只在电机=1500、非回放、非刹车时直接发候选角，不叠旧 trim）
        if vm and vm.mode != 'idle':
            return
        if (preview_active and not self.script_mode and now >= self._brake_until
                and abs(lin - 1500.0) <= 1.0):
            m = self.Twist()
            m.linear.x = 1500.0
            m.angular.z = float(max(54.0, min(126.0, preview_ang)))
            self.pub.publish(m)
        elif preview_expired and abs(lin - 1500.0) <= 1.0 and now >= self._brake_until:
            _plin, pang = clamp_publish(1500.0, 90.0, self.steer_trim)
            m = self.Twist()
            m.linear.x = 1500.0
            m.angular.z = float(pang)
            self.pub.publish(m)
        # 空闲时不要一直发中值去覆盖 /car_cmd_vel（循迹/导航）。
        elif should_pub:
            pub_lin, pub_ang = clamp_publish(lin, comp_ang, self.steer_trim)
            if abs(pub_lin - 1500.0) > 1.0:
                with self._lock:
                    self._last_motor_move = now
                    if pub_lin > 1501.0 and now >= self._brake_until:
                        self._last_fwd_out_t = now
                        self._rev_need_release = True
            m = self.Twist()
            m.linear.x = float(pub_lin)
            m.angular.z = float(pub_ang)
            self.pub.publish(m)

        # 单点导航看门狗（Nav2 接了目标却不发速度时自动取消）
        self._nav_tick()

    @staticmethod
    def _is_neutral(lin, ang):
        return abs(lin - 1500.0) <= 1.0 and abs(ang - 90.0) <= 1.0

    # ---- 外部接口 ----
    def set_command(self, lin, ang, *, jog_sec=None):
        # VehicleManager verifies takeover before delivering a manual command.
        lin, ang = clamp_teleop(lin, ang)
        neutral = self._is_neutral(lin, ang)
        motor_neutral = abs(float(lin) - 1500.0) <= 1.0
        now = time.monotonic()
        with self._lock:
            # 手动指令 = 人接管：让正在跑的回放 token、点动租约与预览立即失效
            self._jog_until = 0.0
            if lin != CONFIG["reverse_assist_pwm"] or self.script_mode:
                self._rev_phase = ""
            self._preview_until = 0.0
            self._script_token += 1
            self.script_mode = False
            # 有人操作：从这一刻起持续发；松开后再补 0.35 s 中值，让底盘确实停住。
            to = float(CONFIG.get("cmd_timeout", 0.6))
            if self._client_remote_mesh:
                to = max(to, float(CONFIG.get("remote_cmd_timeout", 0.85)))
            self._pub_until = max(self._pub_until, now + to + 0.35)
            if neutral:
                self._latched = False
                self._move_start = 0.0
                self._capped = False
                self._lin, self._ang = float(lin), float(ang)
                self._last_cmd = now
                return
            if self._latched:
                # 安全锁已触发：电机必须保持中位（车不能动），但舵角仍然允许改。
                # 之前的实现把所有非中位指令一起丢掉，结果是：
                #   · 按住方向键超过 1.5s 后，再按 C 回正完全没反应；
                #   · 只打方向（电机 1500）也被当成"连动"锁存。
                # 这里只放行舵角，lin 强制 1500；要恢复行驶仍然必须先发一次全中位。
                self._lin = 1500.0
                self._ang = float(ang)
                self._move_start = 0.0
                self._last_cmd = now
                return
            # 只有电机非中位才算"连动"。只打方向不会让车动，
            # 不应该触发 max_move_seconds 的 1.5s 上限（否则静止打方向 1.5s
            # 就会被强制回中并锁存，看起来像"自己回正"）。
            if motor_neutral:
                self._move_start = 0.0
            elif self._move_start == 0.0:
                self._move_start = now
            if (lin == CONFIG["reverse_assist_pwm"] and self.guard and self.safety
                    and not self._rev_phase and (jog_sec is None or jog_sec >= 1.0)):
                self._rev_phase = "wait" if self._rev_need_release else "drive"
            if jog_sec is not None:
                extra = 0.0
                if lin < 1499.0 and self._last_fwd_out_t:
                    extra = max(0.0, self._last_fwd_out_t + CONFIG["reverse_neutral_dwell"] - now)
                if self._rev_phase == "wait":
                    extra += CONFIG["reverse_request_sec"] + CONFIG["reverse_release_sec"]
                self._jog_until = now + jog_sec + extra
                if self._rev_phase and CONFIG["max_move_seconds"] > 0:
                    self._jog_until = min(self._jog_until, self._move_start + CONFIG["max_move_seconds"] - 0.03)
                self._pub_until = max(self._pub_until, self._jog_until + 0.35)
            self._lin, self._ang = float(lin), float(ang)
            self._last_cmd = now

    def stop_command(self):
        self.set_command(1500.0, 90.0)

    def quiet(self):
        """回放开始前让网页侧闭嘴：发一次中位，然后立刻停止发布。

        和 stop_command 的区别：stop_command 会保持 0.35s 的发布窗口，
        可能和 replayd 抢；quiet 只发一帧就退出。
        """
        now = time.monotonic()
        with self._lock:
            self._jog_until = 0.0
            self._brake_until = 0.0
            self._rev_phase = ''
            self._preview_until = 0.0
            if self._return_comp is not None:
                self._return_comp.reset()
            self._script_token += 1
            self.script_mode = False
            self._lin, self._ang = 1500.0, 90.0
            self._last_cmd = now
            self._move_start = 0.0
            self._pub_until = 0.0
        if self.available and getattr(self, "pub", None) is not None:
            try:
                lin, ang = clamp_publish(1500.0, 90.0, self.steer_trim)
                m = self.Twist()
                m.linear.x = float(lin)
                m.angular.z = float(ang)
                self.pub.publish(m)
            except Exception:  # noqa: BLE001
                pass

    def force_relock(self):
        """到期/恢复默认时强制回锁并回中：和 _tick 里的到期处理一致。"""
        now = time.monotonic()
        with self._lock:
            self._jog_until = 0.0
            self._preview_until = 0.0
            self.safety = True
            self._safety_until = 0.0
            self._safety_off_t = 0.0
            self._safety_src = None
            self._safety_manual = False
            self._capped = False
            self._latched = True
            self._lin, self._ang = 1500.0, 90.0
            self._move_start = 0.0
            self._last_cmd = now
            self._pub_until = now + 0.25

    # ---- 回放脚本模式 ----
    def begin_script(self):
        """回放开始：拿 token，并先给一段中位。"""
        now = time.monotonic()
        with self._lock:
            self._jog_until = 0.0
            self._preview_until = 0.0
            if self._return_comp is not None:
                self._return_comp.reset()
            self._script_token += 1
            self.script_mode = True
            self._last_script_cmd = now
            self._latched = False
            self._capped = False
            self._move_start = 0.0
            self._lin, self._ang = 1500.0, 90.0
            self._last_cmd = now
            self._pub_until = now + 0.20
            return self._script_token

    def script_command(self, token, lin, ang):
        """回放线程专用；token 失效（人接管/看门狗）时返回 False。"""
        lin, ang = clamp_teleop(lin, ang)
        now = time.monotonic()
        with self._lock:
            if token != self._script_token:
                return False
            self.script_mode = True
            self._last_script_cmd = now
            self._latched = False
            self._capped = False
            self._move_start = 0.0
            self._lin, self._ang = float(lin), float(ang)
            self._last_cmd = now
            self._pub_until = now + 0.20
            return True

    def end_script(self, token):
        with self._lock:
            if token == self._script_token:
                self._script_token += 1
                self.script_mode = False

    def invalidate_script(self):
        """让回放 token 立刻失效（人接管/紧急停止）。"""
        with self._lock:
            self._script_token += 1
            self.script_mode = False

    def path_blocked(self, fwd=True):
        """独立于当前指令的避障检查（回放暂停时 _guard 会是空的，不能用它）。"""
        if not self.guard:
            return None
        blocked = None
        if MM is not None:
            scan = self._snap()
            blocked = MM.blocked_reason(
                scan, fwd, guard_angle=self.guard_angle,
                guard_dist=self.guard_dist, offsets=self.off,
                yaw_offset=self.guard_yaw_offset,
                hard_dist=CONFIG.get("guard_hard_dist", 0.4),
                min_points=self.guard_min_points,
                angles=(self._angles(len(scan["ranges"]),
                                     scan["angle_increment"],
                                     scan["angle_min"]) if scan else None))
        else:
            cnt, near = self._sector_net(
                self._car_ang(0.0 if fwd else 180.0),
                self.guard_angle, self.guard_dist)
            hard = CONFIG.get("guard_hard_dist", 0.4) or 0.0
            hard_hit = bool(hard) and near is not None and near <= hard
            if cnt >= self.guard_min_points or hard_hit:
                if hard_hit and cnt < self.guard_min_points:
                    why = ("最近净距 %.2fm 进了 %.2fm 硬停圈"
                           "（雷达只回了 %d 个点）" % (near, hard, cnt))
                else:
                    why = "%.2fm 阈值内 %d 个回波点（净距）" % (self.guard_dist, cnt)
                blocked = {"dir": "前" if fwd else "后",
                           "dist": round(near, 2) if near is not None else None,
                           "points": cnt, "angle": self.guard_angle,
                           "net": True, "why": why}
        if blocked:
            return blocked
        if fwd and NEARFIELD is not None and NEARFIELD.blocks():
            st = NEARFIELD.status()
            return {"dir": "前", "dist": None, "points": 0,
                    "angle": self.guard_angle, "visual": True,
                    "score": st.get("score"), "thr": st.get("thr"),
                    "why": ("视觉近障：正前下方有近距离物体"
                            "（score %s > %s，雷达平面看不到的矮障碍）"
                            % (st.get("score"), st.get("thr")))}
        return None

    def set_safety(self, on, src=None, lease_sec=None):
        with self._lock:
            now = time.monotonic()
            self.safety = bool(on)
            self._capped = False
            self._latched = False
            if on:
                self._safety_off_t = 0.0
                self._safety_until = 0.0
                self._safety_src = None
                self._safety_manual = False
                self._move_start = 0.0
            else:
                if lease_sec is not None:
                    try:
                        lease = float(lease_sec)
                    except (TypeError, ValueError):
                        lease = self._safety_lease
                    self._safety_lease = max(0.0, min(86400.0, lease))
                elif self._safety_lease <= 0:
                    # 脚本没传 lease 时不要沿用上一次的“直到手动”，默认 5 分钟
                    self._safety_lease = DEFAULT_SWITCH_LEASE
                self._safety_until = (now + self._safety_lease
                                      if self._safety_lease > 0 else 0.0)
                self._safety_manual = (self._safety_lease <= 0)
                if not self._safety_off_t:
                    # 记住"从什么时刻起被关掉"，用于前端提示 + 空闲自动回锁
                    self._safety_off_t = now
                    self._safety_src = src

    def restore_safety(self, on, item=None):
        """启动时按落盘的绝对到期时间恢复安全锁（monotonic 换算一次）。"""
        item = item or {}
        with self._lock:
            now = time.monotonic()
            self.safety = bool(on)
            self._capped = False
            self._latched = False
            if on:
                self._safety_off_t = 0.0
                self._safety_until = 0.0
                self._safety_src = None
                self._safety_manual = False
                self._safety_lease = 300.0
                self._move_start = 0.0
                return
            wall_until = 0.0
            try:
                wall_until = max(0.0, float(item.get("until") or 0))
            except (TypeError, ValueError):
                wall_until = 0.0
            left = (max(0.0, wall_until - time.time())
                    if wall_until > 0 else 0.0)
            try:
                off_at = max(0.0, float(item.get("off_at") or 0))
            except (TypeError, ValueError):
                off_at = 0.0
            off_for = (max(0.0, time.time() - off_at) if off_at else 0.0)
            self._safety_manual = (wall_until <= 0)
            try:
                lease_sel = float(item.get("lease") or 0)
            except (TypeError, ValueError):
                lease_sel = 0.0
            self._safety_lease = (lease_sel if lease_sel > 0 else left)
            self._safety_until = (now + left if left > 0 else 0.0)
            self._safety_off_t = (now - off_for) if off_for else now
            self._safety_src = item.get("src")

    def subscribers(self):
        try:
            if hasattr(self.node, "get_subscriptions_info_by_topic"):
                infos = self.node.get_subscriptions_info_by_topic(self.topic)
                real = [
                    i for i in infos
                    if getattr(i, "node_name", "") not in (
                        "racecar_replayd", "racecar_blackboxd")
                ]
                return len(real)
            return self.node.count_subscribers(self.topic)
        except Exception:  # noqa: BLE001
            return 0

    def has_map(self):
        return self._map is not None

    def map_snapshot(self):
        with self._data_lock:
            return dict(self._map) if self._map else None

    def scan_snapshot(self):
        with self._data_lock:
            return dict(self._scan) if self._scan else None

    def plan_snapshot(self):
        with self._data_lock:
            return list(self._plan) if self._plan else None

    def lookup_2d(self, parent, child):
        if not self.available:
            return None
        try:
            from rclpy.duration import Duration
            from rclpy.time import Time
            t = self.buffer.lookup_transform(
                parent, child, Time(), Duration(seconds=0.1))
            tr = t.transform.translation
            q = t.transform.rotation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            return (tr.x, tr.y, math.atan2(siny, cosy))
        except Exception:  # noqa: BLE001
            return None

    # ---- 给「地图页定位置 / 跑车」用的几个小工具 ----
    def tf_age(self, parent, child):
        """parent→child 最新 TF 的时间戳离现在多久（秒）；查不到返回 None。"""
        if not self.available:
            return None
        try:
            from rclpy.time import Time
            t = self.buffer.lookup_transform(parent, child, Time())
            st = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
            return max(0.0, time.time() - st)
        except Exception:  # noqa: BLE001
            return None

    def pose_subscribers(self):
        try:
            return int(self.node.count_subscribers("/initialpose"))
        except Exception:  # noqa: BLE001
            return 0

    def publish_initial_pose(self, x, y, yaw, times=3):
        """把位姿发给 /initialpose（自带定位在听）。返回成功发了几次。"""
        if not self.available:
            return 0
        from geometry_msgs.msg import PoseWithCovarianceStamped
        n = 0
        for _ in range(max(1, times)):
            try:
                msg = PoseWithCovarianceStamped()
                msg.header.frame_id = "map"
                msg.header.stamp = self.node.get_clock().now().to_msg()
                msg.pose.pose.position.x = float(x)
                msg.pose.pose.position.y = float(y)
                msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
                msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
                cov = [0.0] * 36
                cov[0] = cov[7] = 0.25       # 0.5 m 标准差
                cov[35] = 0.0685             # ≈15°
                msg.pose.covariance = cov
                self.pose_pub.publish(msg)
                n += 1
            except Exception as exc:  # noqa: BLE001
                print("[pose] 发布 /initialpose 失败：%s" % exc, flush=True)
                break
            time.sleep(0.15)
        return n

    def stop_cmd(self, times=12):
        """按导航语义连发零速（linear.x=0/angular.z=0 → PWM 1500 / 舵机回正）。"""
        if not self.available:
            return 0
        from geometry_msgs.msg import Twist
        n = 0
        for _ in range(max(1, times)):
            try:
                self.cmd_pub.publish(Twist())
                n += 1
            except Exception as exc:  # noqa: BLE001
                print("[stop] 发零速失败：%s" % exc, flush=True)
                break
            time.sleep(0.05)
        return n

    # ------------------------------------------------------------------
    # 单点导航（Nav2 /navigate_to_pose）
    # ------------------------------------------------------------------
    def _on_car_cmd(self, msg):
        """记录最近一次「真的有速度」的 /car_cmd_vel（Nav2 停车也会发 0，不能算活）。"""
        try:
            v = float(msg.linear.x)
        except Exception:  # noqa: BLE001
            return
        if abs(v) > 0.01:
            with self._nav_lock:
                self.cmd_vel_t = time.time()
                self.cmd_vel_lin = v

    def nav_ready(self):
        """action server 在 ≈ bt_navigator 已 active（比逐个查 lifecycle 快得多）。"""
        try:
            return bool(self.nav_cli is not None and self.nav_cli.server_is_ready())
        except Exception:  # noqa: BLE001
            return False

    def nav_state(self):
        now = time.time()
        with self._nav_lock:
            g = {k: v for k, v in self.nav_goal.items() if k != "handle"}
            alive = self.cmd_vel_t
        g["elapsed"] = (round((g["done_at"] or now) - g["sent_at"], 1)
                        if g["sent_at"] else 0.0)
        g["cmd_vel_age"] = round(now - alive, 1) if alive else None
        g["active"] = g["state"] in ("sending", "accepted", "executing", "canceling")
        return g

    def send_nav_goal(self, x, y, yaw):
        """发一个 Nav2 目标。返回 (ok, msg)。"""
        if not self.available or self.nav_cli is None:
            return False, "ROS / Nav2 客户端不可用"
        if not self.nav_ready():
            return False, "Nav2 还没就绪（/navigate_to_pose 没有 action server）"
        with self._nav_lock:
            if self.nav_goal["state"] in ("sending", "accepted", "executing"):
                return False, "已经有目标在跑，先「停车」"
            self.nav_goal.update({
                "state": "sending", "x": round(float(x), 3),
                "y": round(float(y), 3), "yaw": round(math.degrees(yaw), 1),
                "distance_remaining": None, "message": "已发送，等 Nav2 接收",
                "sent_at": time.time(), "done_at": 0.0, "handle": None,
                "feedback_t": 0.0,
            })
        try:
            goal = self.NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.node.get_clock().now().to_msg()
            goal.pose.pose.position.x = float(x)
            goal.pose.pose.position.y = float(y)
            goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
            fut = self.nav_cli.send_goal_async(goal,
                                               feedback_callback=self._nav_feedback)
            fut.add_done_callback(self._nav_goal_response)
        except Exception as exc:  # noqa: BLE001
            with self._nav_lock:
                self.nav_goal.update({"state": "failed",
                                      "message": "发目标失败：%s" % exc,
                                      "done_at": time.time()})
            return False, "发目标失败：%s" % exc
        return True, "已发送 (%.2f, %.2f, %.0f°)" % (x, y, math.degrees(yaw))

    def _nav_goal_response(self, fut):
        try:
            handle = fut.result()
        except Exception as exc:  # noqa: BLE001
            with self._nav_lock:
                self.nav_goal.update({"state": "failed",
                                      "message": "Nav2 没有响应：%s" % exc,
                                      "done_at": time.time()})
            print("[nav] 发目标失败：%s" % exc, flush=True)
            return
        if handle is None or not handle.accepted:
            with self._nav_lock:
                self.nav_goal.update({"state": "rejected",
                                      "message": "Nav2 拒绝了目标",
                                      "done_at": time.time()})
            print("[nav] 目标被拒绝", flush=True)
            return
        with self._nav_lock:
            cancelled = self.nav_goal['state'] == 'canceling'
            self.nav_goal["state"] = "accepted"
            self.nav_goal["message"] = "Nav2 已接受，等开始行驶"
            self.nav_goal["handle"] = handle
        try:
            handle.get_result_async().add_done_callback(self._nav_result)
        except Exception as exc:  # noqa: BLE001
            print("[nav] 订阅结果失败：%s" % exc, flush=True)
        if cancelled:
            self.cancel_nav_goal('目标接收前已要求停车')

    def _nav_feedback(self, fb):
        d = None
        try:
            d = float(fb.feedback.distance_remaining)
        except Exception:  # noqa: BLE001
            pass
        with self._nav_lock:
            # 收到 feedback 就说明目标已被接受。DDS 里万一有两个 action server
            # （重启 nav 后残留的发现条目），goal response 会被 rclpy 丢掉，
            # 这时只有 feedback 能证明“已经在跑”，否则界面会一直卡在“发送中”。
            if self.nav_goal["state"] in ("sending", "accepted", "executing"):
                self.nav_goal["state"] = "executing"
                self.nav_goal["message"] = "行驶中"
            if d is not None:
                self.nav_goal["distance_remaining"] = round(d, 3)
            self.nav_goal["feedback_t"] = time.time()

    def _nav_result(self, fut):
        status, msg = None, ""
        try:
            res = fut.result()
            status = int(getattr(res, "status", 0))
        except Exception as exc:  # noqa: BLE001
            msg = "取结果失败：%s" % exc
        named = {
            2: ("executing", "在执行（这不该出现）"),
            4: ("succeeded", "已到达目标"),
            5: ("canceled", "已取消"),
            6: ("aborted", "导航失败（aborted）"),
        }
        st, text = named.get(status, ("failed", "未知结果 %s" % status))
        with self._nav_lock:
            self.nav_goal.update({
                "state": st,
                "message": msg or text,
                "distance_remaining": (0.0 if st == "succeeded" else
                                       self.nav_goal.get("distance_remaining")),
                "done_at": time.time(),
                "handle": None,
            })
        print("[nav] 目标结束：%s %s" % (st, msg or text), flush=True)

    def cancel_nav_goal(self, why="手动停车"):
        """取消当前目标并补零速。"""
        with self._nav_lock:
            handle = self.nav_goal.get("handle")
            st = self.nav_goal["state"]
            if handle is None and st not in ("sending", "accepted",
                                             "executing", "canceling"):
                return False, "现在没有目标在跑"
            self.nav_goal["state"] = "canceling"
            self.nav_goal["message"] = why
        zeros = self.stop_cmd(3)
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001
                print("[nav] 取消失败：%s" % exc, flush=True)
        return True, "已取消（补零速 %d 帧）" % zeros

    def _nav_tick(self):
        """看门狗：Nav2 接了目标却迟迟不发速度 → 自动取消（防「路径有了车不动」）。"""
        now = time.time()
        with self._nav_lock:
            st = self.nav_goal["state"]
            sent = self.nav_goal["sent_at"]
            alive = self.cmd_vel_t
            has_handle = self.nav_goal.get("handle") is not None
        # 定位失真保护：边跑边查 loc 状态，明显偏了就停车（别让它拿着错位姿盲开）
        if st in ("accepted", "executing") and now - self._nav_loc_check_t > 1.0:
            self._nav_loc_check_t = now
            ls = read_loc_status()
            bad = (not ls.get("stale")
                   and ((float(ls.get("all") or 0.0) > 0.55)
                        or (float(ls.get("good") or 1.0) < 0.30)
                        or (float(ls.get("score") or 0.0) > 0.35)))
            self._nav_loc_bad = self._nav_loc_bad + 1 if bad else 0
            if self._nav_loc_bad >= 2:
                self._nav_loc_bad = 0
                print("[nav] 定位失真（score=%.2f good=%.0f%%）→ 自动停车"
                      % (float(ls.get("score") or 0.0),
                         float(ls.get("good") or 0.0) * 100), flush=True)
                self.cancel_nav_goal(
                    "定位失真（score=%.2f / good=%.0f%%），已自动停车；"
                    "先点「全图重定位」再发车"
                    % (float(ls.get("score") or 0.0),
                       float(ls.get("good") or 0.0) * 100))
                return
        if st == "sending" and sent and now - sent > 20.0:
            with self._nav_lock:
                self.nav_goal.update({"state": "failed",
                                      "message": "发目标 20 s 没有响应（Nav2 卡住？）",
                                      "done_at": now})
            print("[nav] 发目标 20 s 无响应，放弃", flush=True)
            return
        if st == "canceling" and sent and now - sent > 8.0:
            # 取消后 Nav2 有时不回 result（节点卡住）：界面不能一直转圈
            with self._nav_lock:
                self.nav_goal.update({"state": "canceled",
                                      "message": self.nav_goal.get("message")
                                      or "已取消",
                                      "done_at": now, "handle": None})
            print("[nav] 取消后 8 s 没回结果，按已取消处理", flush=True)
            return
        if (st in ("accepted", "executing") and has_handle and sent
                and now - sent > self.nav_watchdog_sec and alive < sent):
            print("[nav] 目标已接受 %.0f s 但 /car_cmd_vel 没有非零 → 自动取消"
                  % (now - sent), flush=True)
            self.cancel_nav_goal(
                "Nav2 接了目标但 %.0f s 内 /car_cmd_vel 全为零，已自动取消；"
                "看 controller_server 日志（上次是避障误判）" % (now - sent))
            return
        # 兜底：feedback 停了、速度也停了、又迟迟没有最终结果 ——
        # 常见于 DDS 里有残留的 action server（重启 nav 后），rclpy 会把 response 丢掉。
        if st == "executing" and sent and now - sent > 3.0:
            with self._nav_lock:
                fb_t = self.nav_goal.get("feedback_t") or 0.0
                remain = self.nav_goal.get("distance_remaining")
            if now - fb_t > 6.0 and now - alive > 3.0:
                ok = remain is not None and float(remain) <= 0.30
                with self._nav_lock:
                    self.nav_goal.update({
                        "state": "succeeded" if ok else "aborted",
                        "message": ("已到达（没收到最终结果，按反馈距离判断）" if ok
                                    else "控制器停了但没收到最终结果；看 nav 日志"),
                        "done_at": now, "handle": None})
                print("[nav] 6 s 没有 feedback/结果，按 %s 收尾"
                      % ("已到达" if ok else "失败"), flush=True)
                return

    # ------------------------------------------------------------------
    # 全图重定位（map_localizer 的 /localizer/relocalize）
    # ------------------------------------------------------------------
    def relocalize_call(self, timeout=20.0):
        """同步等服务返回（全图搜索车上 1~3 s）；只在 HTTP 线程里调，别在 executor 里调。"""
        if self.reloc_cli is None:
            return False, "重定位客户端没起来（std_srvs/Trigger 不可用）"
        try:
            if not self.reloc_cli.service_is_ready() and not \
                    self.reloc_cli.wait_for_service(timeout_sec=0.5):
                return False, "定位没在跑：/localizer/relocalize 服务不在（先「启动定位」）"
            fut = self.reloc_cli.call_async(self.Trigger.Request())
        except Exception as exc:  # noqa: BLE001
            return False, "调用重定位服务失败：%s" % exc
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            time.sleep(0.05)
        if not fut.done():
            return False, "重定位超时（%.0f s 没返回，板子负载太高？）" % timeout
        try:
            res = fut.result()
        except Exception as exc:  # noqa: BLE001
            return False, "重定位失败：%s" % exc
        if res is None:
            return False, "重定位没有返回（定位节点可能刚退出）"
        return bool(res.success), str(res.message)

    def map_free_at(self, x, y, slack=1):
        """目标点是不是可通行。返回 True/False；没有地图时 None（不判断）。"""
        m = self.map_snapshot()
        if not m:
            return None
        try:
            res = float(m["resolution"])
            w, h = int(m["width"]), int(m["height"])
            data = m["data"]
            col = int(round((float(x) - float(m["origin_x"])) / res))
            row = int(round((float(y) - float(m["origin_y"])) / res))
        except (KeyError, TypeError, ValueError, ZeroDivisionError):
            return None

        def cell(c, r):
            if not (0 <= c < w and 0 <= r < h):
                return None
            return data[r * w + c]        # bytes → 0..255（-1 未知变成 255）

        def blocked(v):
            return v is None or 50 <= v <= 100

        if blocked(cell(col, row)):
            return False
        c0 = max(0, int(slack))
        for dr in range(-c0, c0 + 1):
            for dc in range(-c0, c0 + 1):
                if blocked(cell(col + dc, row + dr)):
                    return False
        return True


# ---------------------------------------------------------------------------
# 地图渲染（服务端把 /map 画成 PNG）
# ---------------------------------------------------------------------------
def render_scan(bridge, view_m=3.0, size=620):
    """把 /scan 画成俯视图（雷达系：0°=正前，+90°=左）。
    专门用来看"近处到底有没有点"：红圈 = range_min 盲区圈，红点 = 最近的。
    不依赖地图/SLAM，只要有 /scan 就能看。
    """
    snap = bridge.scan_snapshot()
    if not snap:
        return None, {"ok": False, "reason": "还没有雷达数据（底盘/雷达没跑？）"}

    import numpy as np
    import cv2

    view_m = max(0.5, min(20.0, float(view_m)))
    img = np.full((size, size, 3), (24, 22, 20), np.uint8)
    cx = cy = size // 2
    ppm = (size / 2.0 - 10.0) / view_m          # 像素/米

    def px(ang_deg, r_m):
        """雷达角度+距离 -> 屏幕像素。**车头朝上**（像地图那样看）：
        0°=上 / +90°(左)=左 / 180°=下 / 270°(右)=右"""
        return (int(cx - math.sin(math.radians(ang_deg)) * r_m * ppm),
                int(cy - math.cos(math.radians(ang_deg)) * r_m * ppm))

    # 距离圈 + 30° 辐条
    r = 0.5
    while r <= view_m + 1e-6:
        cv2.circle(img, (cx, cy), int(r * ppm), (56, 58, 62), 1, cv2.LINE_AA)
        r += 0.5
    for a in range(0, 360, 30):
        cv2.line(img, (cx, cy), px(a, view_m), (48, 50, 54), 1, cv2.LINE_AA)

    # 避障扇区（车体 0°±angle，按「雷达朝向」换算到雷达系）
    try:
        yaw = bridge.guard_yaw_offset
        ang = bridge.guard_angle
        for csign in (yaw - ang, yaw + ang):
            cv2.line(img, (cx, cy), px(csign, view_m), (110, 90, 30), 1, cv2.LINE_AA)
    except Exception:  # noqa: BLE001
        pass

    # 盲区圈 range_min
    rmin = float(snap["range_min"])
    cv2.circle(img, (cx, cy), max(2, int(rmin * ppm)), (70, 70, 235), 2, cv2.LINE_AA)

    # 车体轮廓（TF: laser_link 在 base_footprint 前 0.07m；车约 0.4 宽 × 0.5 长）
    cv2.rectangle(img,
                  px(-90.0, 0.07 + 0.25), px(90.0, 0.07 - 0.25),
                  (95, 95, 95), 1, cv2.LINE_AA)
    cv2.line(img, (cx, cy), px(0.0, 0.07 + 0.32), (150, 150, 150), 1)

    rngs = snap["ranges"]
    a0 = snap["angle_min"]
    inc = snap["angle_increment"]
    hard_max = min(float(snap["range_max"]), 6.0)
    n_ok = 0
    n_far = 0
    nearest = None
    for i, rv in enumerate(rngs):
        try:
            rv = float(rv)
        except (TypeError, ValueError):
            continue
        if rv != rv or rv == float("inf") or rv < rmin or rv > hard_max:
            continue
        n_ok += 1
        a = math.degrees(a0 + i * inc)
        if nearest is None or rv < nearest[0]:
            nearest = (rv, a % 360.0)
        if rv > view_m:
            n_far += 1
            x, y = px(a, view_m)          # 超出视场：贴在最外圈，暗灰
            img[max(0, min(size - 1, y)), max(0, min(size - 1, x))] = (72, 72, 72)
            continue
        x, y = px(a, rv)
        if rv < 0.5:
            col = (60, 60, 255)      # 近：红
        elif rv < 1.0:
            col = (60, 165, 255)     # 橙
        elif rv < 2.0:
            col = (90, 220, 170)     # 黄绿
        else:
            col = (200, 200, 120)    # 远：青灰
        cv2.circle(img, (x, y), 2, col, -1, cv2.LINE_AA)

    txt = "rmin=%.2f  n=%d  far=%d  view=%.1fm" % (rmin, n_ok, n_far, view_m)
    cv2.putText(img, txt, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                (200, 200, 200), 1, cv2.LINE_AA)
    if nearest:
        cv2.putText(img, "nearest %.2fm @ %.1fdeg" % nearest, (8, size - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (80, 80, 255), 1, cv2.LINE_AA)
    cv2.putText(img, "0 FRONT", (cx - 30, 14),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (120, 220, 120), 1, cv2.LINE_AA)
    cv2.putText(img, "90 LEFT", (6, cy + 4),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (150, 150, 150), 1, cv2.LINE_AA)
    cv2.putText(img, "270 RIGHT", (size - 86, cy + 4),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (150, 150, 150), 1, cv2.LINE_AA)
    cv2.putText(img, "180 REAR", (cx - 30, size - 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (150, 150, 150), 1, cv2.LINE_AA)
    if bridge._guard:
        cv2.putText(img, "GUARD BLOCK: %s" % str(bridge._guard.get("why", ""))[:46],
                    (8, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (60, 60, 255), 1,
                    cv2.LINE_AA)

    ok, buf = cv2.imencode(".png", img)
    if not ok:
        return None, {"ok": False, "reason": "编码失败"}
    return buf.tobytes(), {"ok": True, "n": n_ok, "far": n_far,
                           "rmin": rmin, "view": view_m,
                           "nearest": (round(nearest[0], 2),
                                       round(nearest[1], 1)) if nearest else None}


def render_map(bridge, want_laser=True, want_plan=True, want_robot=True):
    snap = bridge.map_snapshot()
    if not snap:
        return None, {"ok": False, "reason": "还没有地图数据"}

    import numpy as np
    import cv2

    h, w = snap["height"], snap["width"]
    res = snap["resolution"]
    ox, oy = snap["origin_x"], snap["origin_y"]
    if h <= 0 or w <= 0 or res <= 0:
        return None, {"ok": False, "reason": "地图尺寸异常"}

    arr = np.frombuffer(snap["data"], dtype=np.int8)
    if arr.size != h * w:
        return None, {"ok": False, "reason": "地图数据长度异常"}
    grid = arr.reshape(h, w)

    img = np.empty((h, w, 3), np.uint8)
    img[:] = (231, 226, 223)          # 未知（BGR）
    img[grid == 0] = (255, 255, 255)  # 可通行
    img[grid >= 50] = (21, 17, 15)    # 障碍（#0f1115 -> BGR）
    img = np.ascontiguousarray(np.flipud(img))  # OccupancyGrid 原点在左下

    scale = min(1.0, CONFIG["map_max_px"] / float(max(h, w)))
    if scale < 1.0:
        img = cv2.resize(img, (max(1, int(w * scale)), max(1, int(h * scale))),
                         interpolation=cv2.INTER_NEAREST)

    def to_px(x, y):
        px = (x - ox) / res * scale
        py = (h - 1 - (y - oy) / res) * scale
        return int(round(px)), int(round(py))

    info = {
        "ok": True, "width": w, "height": h, "resolution": res,
        "size_x": round(w * res, 2), "size_y": round(h * res, 2),
        "scale": round(scale, 3), "laser_points": 0,
        "robot_x": None, "robot_y": None, "robot_yaw": None,
        "age": round(time.time() - bridge._map_time, 1),
    }

    # 规划路径
    if want_plan:
        plan = bridge.plan_snapshot()
        if plan and len(plan) > 1:
            pts = [to_px(x, y) for x, y in plan]
            for i in range(1, len(pts)):
                cv2.line(img, pts[i - 1], pts[i], (94, 197, 34), 2, cv2.LINE_AA)

    # 激光点（map <- laser_link 变换后叠加）
    if want_laser:
        scan = bridge.scan_snapshot()
        tf = bridge.lookup_2d("map", "laser_link")
        if scan and tf:
            dx, dy, yaw = tf
            amin = scan["angle_min"]
            ainc = scan["angle_increment"]
            rmin, rmax = scan["range_min"], scan["range_max"]
            n = 0
            step = max(1, len(scan["ranges"]) // 720)
            for i in range(0, len(scan["ranges"]), step):
                r = scan["ranges"][i]
                if not (r == r) or r < rmin or r > rmax:  # NaN 判断
                    continue
                a = amin + i * ainc + yaw
                x = r * math.cos(a) + dx
                y = r * math.sin(a) + dy
                px, py = to_px(x, y)
                if 0 <= px < img.shape[1] and 0 <= py < img.shape[0]:
                    cv2.circle(img, (px, py), 1, (68, 68, 239), -1)  # #ef4444
                    n += 1
            info["laser_points"] = n

    # 车辆位姿
    if want_robot:
        pose = bridge.lookup_2d("map", "base_footprint")
        if pose:
            dx, dy, yaw = pose
            info["robot_x"] = round(dx, 2)
            info["robot_y"] = round(dy, 2)
            info["robot_yaw"] = round(math.degrees(yaw), 1)
            cx, cy = to_px(dx, dy)
            L = max(10, int(0.35 / res * scale))
            tip = (int(cx + L * math.cos(yaw)), int(cy - L * math.sin(yaw)))
            bl = (int(cx + L * 0.6 * math.cos(yaw + 2.6)),
                  int(cy - L * 0.6 * math.sin(yaw + 2.6)))
            br = (int(cx + L * 0.6 * math.cos(yaw - 2.6)),
                  int(cy - L * 0.6 * math.sin(yaw - 2.6)))
            cv2.fillPoly(img, [np.array([tip, bl, br])], (254, 100, 57))  # #3964fe
            cv2.polylines(img, [np.array([tip, bl, br])], True, (255, 255, 255), 1)

    ok, buf = cv2.imencode(".png", img)
    if not ok:
        return None, {"ok": False, "reason": "编码失败"}
    return buf.tobytes(), info


# ---------------------------------------------------------------------------
# 航点表 + 循迹（地图页「离路线多远」和「跑车」用）
# ---------------------------------------------------------------------------
FOLLOW = None                        # main() 里创建；命令由 /api/follow/start 拼
FOLLOW_STATUS_FILE = "/tmp/follow_status.json"
FOLLOW_LOG_CSV = "/tmp/follow.csv"


def scripts_dir():
    return os.path.join(CONFIG["workspace"], "src", "racecar", "scripts")


def default_route():
    # 新阿克曼节点优先用圆弧化路线；没有就退回 raw 27 点
    smooth = os.path.join(scripts_dir(), "out_smooth.csv")
    if os.path.isfile(smooth):
        return smooth
    return os.path.join(scripts_dir(), "out_test.csv")


def list_routes():
    out = []
    try:
        for name in sorted(os.listdir(scripts_dir())):
            if name.lower().endswith(".csv"):
                p = os.path.join(scripts_dir(), name)
                try:
                    st = os.stat(p)
                except OSError:
                    continue
                out.append({"name": name, "size": st.st_size, "mtime": int(st.st_mtime)})
    except OSError:
        pass
    return out


# ---------------------------------------------------------------------------
# 地图文件管理（地图页「建图 / 存图」用）
#   车端地图都放在 src/racecar/map/<名字>.{pgm,yaml}；
#   .active_map 记「当前地图」，map_static.sh / 定位启动时都读它。
# ---------------------------------------------------------------------------
DEFAULT_MAP = "test_map"
ACTIVE_MAP_FILE = ".active_map"
MAP_SAVE_TIMEOUT = 30
MAP_NAME_RE = re.compile(r"^[A-Za-z0-9_\-\u4e00-\u9fff]{1,48}$")
_MAP_SAVE_LOCK = threading.Lock()

SLAM_ACTION_KEYS = ("gmapping", "gmapping_rviz", "cartographer",
                    "cartographer_rviz", "explorer", "explorer_save")


def map_dir():
    return os.path.join(CONFIG["workspace"], "src", "racecar", "map")


def sanitize_map_name(name, default=""):
    """图名：中英文/数字/下划线/短横线，1~48 字（和本地标注工具同一套规则）。"""
    name = (name or "").strip()
    if not name:
        name = default
    if not MAP_NAME_RE.match(name or ""):
        raise ValueError("图名只能用中英文、数字、下划线、短横线（1~48 个字符）")
    return name


def default_map_name():
    return time.strftime("field_%Y%m%d_%H%M%S")


def map_files(name):
    d = map_dir()
    return os.path.join(d, name + ".pgm"), os.path.join(d, name + ".yaml")


def map_exists(name):
    pgm, yml = map_files(name)
    return os.path.isfile(pgm) and os.path.isfile(yml)


def active_map_path():
    return os.path.join(CONFIG["workspace"], ACTIVE_MAP_FILE)


def read_active_map():
    """当前地图名；文件坏了/图被删了 → 回退 test_map（都没有就返回空）。"""
    name = ""
    try:
        with open(active_map_path(), "r", encoding="utf-8") as fh:
            name = fh.read().strip()
    except OSError:
        pass
    if name and MAP_NAME_RE.match(name) and map_exists(name):
        return name
    if map_exists(DEFAULT_MAP):
        return DEFAULT_MAP
    return ""


def write_active_map(name):
    p = active_map_path()
    tmp = p + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        fh.write(name + "\n")
    os.replace(tmp, p)


def _pgm_size(path):
    try:
        with open(path, "rb") as fh:
            head = fh.read(256)
    except OSError:
        return None
    m = re.search(rb"P[25]\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)", head)
    if not m:
        return None
    return int(m.group(1)), int(m.group(2))


def _parse_map_yaml(txt):
    """读 yaml 里的 image/resolution/origin；有 PyYAML 就用，没有就正则兜底。"""
    out = {}
    try:
        import yaml
        d = yaml.safe_load(txt) or {}
        if isinstance(d, dict):
            out["image"] = str(d.get("image") or "")
            out["resolution"] = round(float(d.get("resolution") or 0.0), 4)
            org = d.get("origin") or [0.0, 0.0, 0.0]
            if isinstance(org, (list, tuple)) and len(org) >= 3:
                out["origin"] = [round(float(v), 3) for v in org[:3]]
            return out
    except Exception:  # noqa: BLE001 - 车上有 PyYAML，PC 上没有也不影响
        pass
    m = re.search(r"(?mi)^image:\s*(.+?)\s*$", txt)
    if m:
        out["image"] = m.group(1).strip().strip("'\"")
    m = re.search(r"(?mi)^resolution:\s*([-0-9.eE+]+)", txt)
    if m:
        out["resolution"] = round(float(m.group(1)), 4)
    m = re.search(r"(?mi)^origin:\s*\[([^\]]*)\]", txt)
    if m:
        try:
            out["origin"] = [round(float(v), 3) for v in m.group(1).split(",")[:3]]
        except ValueError:
            pass
    return out


def read_map_info(name):
    """一张已存地图的完整信息；文件不全返回 None。"""
    pgm, yml = map_files(name)
    if not os.path.isfile(pgm) or not os.path.isfile(yml):
        return None
    try:
        st = os.stat(pgm)
    except OSError:
        return None
    info = {
        "name": name,
        "pgm": os.path.basename(pgm),
        "yaml": os.path.basename(yml),
        "pgm_bytes": st.st_size,
        "mtime": int(st.st_mtime),
        "mtime_text": time.strftime("%Y-%m-%d %H:%M", time.localtime(st.st_mtime)),
        "active": (name == read_active_map()),
    }
    try:
        with open(yml, "r", encoding="utf-8", errors="replace") as fh:
            info.update(_parse_map_yaml(fh.read()))
    except OSError:
        pass
    size = _pgm_size(pgm)
    if size:
        info["width"], info["height"] = size
    return info


def list_saved_maps():
    out = []
    try:
        names = sorted(os.listdir(map_dir()))
    except OSError:
        return out
    for fn in names:
        if not fn.lower().endswith(".yaml"):
            continue
        name = fn[:-5]
        if not MAP_NAME_RE.match(name):
            continue
        info = read_map_info(name)
        if info:
            out.append(info)
    out.sort(key=lambda x: (-x.get("mtime", 0), x["name"]))
    return out


def _normalize_map_yaml(name):
    """map_saver_cli 可能把 image 写成车上的绝对路径；改成同目录相对名，方便拷到 PC。"""
    _pgm, yml = map_files(name)
    try:
        with open(yml, "r", encoding="utf-8") as fh:
            txt = fh.read()
    except OSError:
        return
    new = re.sub(r"(?m)^image:.*$", "image: %s.pgm" % name, txt)
    if new == txt:
        return
    tmp = yml + ".tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as fh:
            fh.write(new)
        os.replace(tmp, yml)
    except OSError:
        pass


def save_map_as(name, runner=None):
    """用 nav2 的 map_saver_cli 把当前 /map 存成 src/racecar/map/<name>.{pgm,yaml}。

    runner 只给离线测试用：runner(cmd) -> (returncode, output)。
    """
    name = sanitize_map_name(name)
    d = map_dir()
    os.makedirs(d, exist_ok=True)
    target = os.path.join(d, name)
    if map_exists(name):
        # 覆盖前留一份 .bak_时间戳，存坏了还能捞回来（列图时不会把它当一张图）
        stamp = time.strftime("%Y%m%d_%H%M%S")
        for p in map_files(name):
            try:
                shutil.copy2(p, p + ".bak_" + stamp)
            except OSError:
                pass
    cmd = ["bash", "-lc",
           'source /opt/ros/humble/setup.bash 2>/dev/null; '
           'source "%s/install/setup.bash" 2>/dev/null; '
           'exec ros2 run nav2_map_server map_saver_cli -f "%s"'
           % (CONFIG["workspace"], target)]
    t0 = time.time()
    if runner is not None:
        rc, out = runner(cmd)
    else:
        try:
            cp = subprocess.run(cmd, capture_output=True, text=True,
                                timeout=MAP_SAVE_TIMEOUT)
            rc = cp.returncode
            out = (cp.stdout or "") + (cp.stderr or "")
        except subprocess.TimeoutExpired:
            rc, out = 124, "map_saver_cli 超时（%d s）" % MAP_SAVE_TIMEOUT
        except OSError as exc:
            rc, out = 127, "跑 map_saver_cli 失败：%s" % exc
    info = read_map_info(name)
    if rc == 0 and info:
        _normalize_map_yaml(name)
        info = read_map_info(name)
    return {
        "ok": bool(rc == 0 and info),
        "name": name,
        "rc": rc,
        "secs": round(time.time() - t0, 2),
        "log": (out or "").strip()[-1500:],
        "map": info,
        "target": target,
    }


def delete_map_files(name):
    """删图不真删：挪到 map/.trash/，当前地图拒绝。"""
    name = sanitize_map_name(name)
    if name == read_active_map():
        raise ValueError("「%s」是当前地图，先切到别的图再删" % name)
    trash = os.path.join(map_dir(), ".trash")
    stamp = time.strftime("%Y%m%d_%H%M%S")
    moved = []
    for p in map_files(name):
        if not os.path.isfile(p):
            continue
        os.makedirs(trash, exist_ok=True)
        dst = os.path.join(trash, os.path.basename(p) + "." + stamp)
        shutil.move(p, dst)
        moved.append(os.path.basename(dst))
    if not moved:
        raise FileNotFoundError(name)
    return moved


def action_live(key):
    p = PROCESSES.get(key)
    return bool(p and (p.running() or p.external_running()))


def stop_action(key):
    """停一个动作（控制台起的或外部起的都行）。返回 (ok, msg)。"""
    p = PROCESSES.get(key)
    if not p:
        return False, "未知动作"
    try:
        if p.external_running():
            return p.stop_external()
        return p.stop()
    except Exception as exc:  # noqa: BLE001
        return False, "停止 %s 失败：%s" % (key, exc)


def slam_running_keys():
    return [k for k in SLAM_ACTION_KEYS if action_live(k)]


def maps_state(br=None):
    """给地图页「建图 / 存图」卡片的一整包状态。"""
    return {
        "ok": True,
        "dir": map_dir(),
        "active": read_active_map(),
        "default": default_map_name(),
        "maps": list_saved_maps(),
        "slam": slam_running_keys(),
        "mapstatic": action_live("mapstatic"),
        "loc": action_live("loc"),
        "live": (br.pub_count("/map") if br is not None else -1),
    }


_ROUTE_CACHE = {"key": None, "pts": None, "total": 0.0, "mod": None}


def load_route_info(path):
    """读航点 CSV，返回 (pts, total, pursuit_geom 模块)；按 mtime 缓存。"""
    try:
        mt = os.path.getmtime(path)
    except OSError:
        raise RuntimeError("没有航点表 %s" % os.path.basename(path))
    key = (os.path.abspath(path), mt)
    c = _ROUTE_CACHE
    if c["key"] == key and c["mod"] is not None:
        return c["pts"], c["total"], c["mod"]
    d = scripts_dir()
    if d not in sys.path:
        sys.path.insert(0, d)
    import importlib
    import pursuit_geom as PF
    importlib.reload(PF)             # 航点表换了不算，模块也可能刚更新
    pts = PF.load_route(path)
    if len(pts) < 2:
        raise RuntimeError("航点太少：%s" % os.path.basename(path))
    total = PF.route_len(pts)
    c.update({"key": key, "pts": pts, "total": total, "mod": PF})
    return pts, total, PF


def route_projection(x, y, path=None):
    """车离路线多远（全局最近，不按单调段走）。"""
    if path and not os.path.isabs(path) and os.sep not in path:
        path = os.path.join(scripts_dir(), path)
    path = path or default_route()
    pts, total, PF = load_route_info(path)
    d, seg, s = PF.nearest(pts, x, y)
    return {"route": os.path.basename(path), "off": round(d, 3),
            "s": round(s, 3), "seg": int(seg), "total": round(total, 2)}


def scan_front_min(bridge, half_deg=25.0, rmin=0.12, rmax=6.0):
    """正前方 ±half_deg 内最近的激光回波（米）；没数据返回 None。"""
    snap = bridge.scan_snapshot() if bridge else None
    if not snap:
        return None
    best = 9.9
    a0, inc = snap["angle_min"], snap["angle_increment"]
    lim = math.radians(half_deg)
    for i, r in enumerate(snap["ranges"]):
        try:
            r = float(r)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(r) or r < rmin or r > rmax:
            continue
        a = (a0 + i * inc + math.pi) % (2.0 * math.pi) - math.pi
        if abs(a) <= lim and r < best:
            best = r
    return None if best > 8.0 else round(best, 2)


def follow_cmd(q):
    """按网页上的参数拼 waypoint_follower（阿克曼）的命令行。"""
    csv_q = os.path.basename(q.get("csv") or os.path.basename(default_route()))
    csv_path = os.path.join(scripts_dir(), csv_q)
    try:
        vc = float(q.get("vcruise") or 0.60)
    except ValueError:
        vc = 0.60
    vc = max(0.10, min(0.80, vc))
    try:
        maxd = float(q.get("max_dist") or 0.0)
    except ValueError:
        maxd = 0.0
    try:
        maxt = float(q.get("max_travel") or 0.0)
    except ValueError:
        maxt = 0.0
    cmd = [sys.executable, "-u", os.path.join(scripts_dir(), "waypoint_follower.py"),
           "--route", csv_path,
           "--params", os.path.join(scripts_dir(), "car_params.json"),
           "--vcruise", "%.2f" % vc,
           "--status-file", FOLLOW_STATUS_FILE, "--log-csv", FOLLOW_LOG_CSV]
    if maxt > 0:
        # 从当前位置起算走了多远（起点不在 s=0 时用这个）
        cmd += ["--max-travel", "%.2f" % maxt]
    elif maxd > 0:
        cmd += ["--max-dist", "%.2f" % maxd]
    if q.get("dry", "0") == "1":
        cmd.append("--dry")
    return cmd


def follow_preflight(q, br):
    """发车前检查：返回 (ok, 给人看的一句话, 明细 dict)。"""
    info = {}
    if br is None or not br.available:
        return False, "ROS 不可用（控制台没连上）", info
    if not br.subscribers():
        return False, "底盘驱动没在跑（/car_cmd_vel 没有订阅者）—— 先起「底盘+传感器」", info
    scan_age = (time.time() - br._scan_time) if br._scan_time else None
    info["scan_age"] = round(scan_age, 2) if scan_age is not None else None
    if scan_age is None or scan_age > 1.0:
        return False, "激光数据不新鲜（%s）" % (
            "还没收到" if scan_age is None else "%.1f s 没更新" % scan_age), info
    tf_age = br.tf_age("map", "base_footprint")
    info["tf_age"] = round(tf_age, 2) if tf_age is not None else None
    if tf_age is None or tf_age > 1.0:
        return False, "定位没建立（map→base_footprint %s）—— 先点「启动定位」再定位置" % (
            "查不到" if tf_age is None else "%.1f s 没更新"), info
    pose = br.lookup_2d("map", "base_footprint")
    if not pose:
        return False, "读不到车位姿", info
    info["pose"] = {"x": round(pose[0], 2), "y": round(pose[1], 2),
                    "yaw": round(math.degrees(pose[2]), 1)}
    csv_q = os.path.basename(q.get("csv") or os.path.basename(default_route()))
    csv_path = os.path.join(scripts_dir(), csv_q)
    if not os.path.isfile(csv_path):
        return False, "航点表不存在：%s" % csv_q, info
    for f in ("waypoint_follower.py", "ackermann.py", "car_params.json"):
        if not os.path.isfile(os.path.join(scripts_dir(), f)):
            return False, "缺 %s —— 先跑 python run_task1.py --install" % f, info
    try:
        proj = route_projection(pose[0], pose[1], csv_path)
    except Exception as exc:  # noqa: BLE001
        return False, "航点表读不了：%s" % exc, info
    info.update(proj)
    if proj["off"] > 0.50:
        return False, "车离路线 %.2f m（>0.5 m）—— 在地图上把位置点准一点" % proj["off"], info
    try:
        maxd = float(q.get("max_dist") or 0.0)
    except ValueError:
        maxd = 0.0
    try:
        maxt = float(q.get("max_travel") or 0.0)
    except ValueError:
        maxt = 0.0
    info["max_dist"] = maxd
    info["max_travel"] = maxt
    info["remaining"] = round(max(0.0, proj["total"] - proj["s"]), 2)
    if maxt > 0:
        info["will_run"] = round(min(maxt, info["remaining"]), 2)
    elif maxd > 0:
        info["will_run"] = round(max(0.0, maxd - proj["s"]), 2)
    else:
        info["will_run"] = info["remaining"]
    info["front"] = scan_front_min(br)
    if info["front"] is not None and info["front"] < 0.45:
        return False, "正前方 %.2f m 有东西（<0.45 m）—— 先把车挪开或换个方向" % info["front"], info
    return True, "可以发车", info


# ---------------------------------------------------------------------------
# 遥控动作录制 / 回放（文件 + 预检 + 自动保存）
# ---------------------------------------------------------------------------
REC_SAVE_LOCK = threading.Lock()

MOTION_PATTERNS = (
    ("循迹", ("waypoint_follower.py", "path_follower.py")),
    ("go.py", ("go.py", "go_one.py")),
    ("nav2", ("nav.sh", "Run_nav", "Run_nav_amcl", "nav2_waypoint_cycle")),
    ("自主探索", ("explorer.sh", "Run_explorer")),
    ("巡线", ("line_follower", "line_follow")),
    ("避障跟踪", ("lidar_tracking.py", "color_object_tracker.py")),
)


def recordings_dir():
    d = CONFIG.get("recordings_dir") or os.path.join(CONFIG["workspace"], "recordings")
    return os.path.abspath(os.path.expanduser(d))


def blackbox_dir():
    d = CONFIG.get("blackbox_dir") or os.path.join(CONFIG["workspace"], "blackbox")
    return os.path.abspath(os.path.expanduser(d))


def blackbox_prefs_file():
    return os.path.join(CONFIG.get("workspace", "."), "blackbox_prefs.json")


def load_blackbox_prefs():
    out = {"auto": False, "triggers": ["nav", "replay"]}
    try:
        with open(blackbox_prefs_file(), "r", encoding="utf-8") as fh:
            d = json.load(fh)
        if isinstance(d, dict):
            out["auto"] = bool(d.get("auto"))
            tr = d.get("triggers")
            if isinstance(tr, list):
                out["triggers"] = [str(x) for x in tr if str(x)]
    except (OSError, ValueError):
        pass
    return out


def save_blackbox_prefs(d):
    out = load_blackbox_prefs()
    if "auto" in d:
        out["auto"] = bool(d.get("auto"))
    if "triggers" in d:
        tr = d.get("triggers")
        if isinstance(tr, str):
            tr = [x.strip() for x in tr.split(",") if x.strip()]
        if isinstance(tr, list):
            out["triggers"] = [str(x) for x in tr if str(x)]
    try:
        with open(blackbox_prefs_file(), "w", encoding="utf-8") as fh:
            json.dump(out, fh, ensure_ascii=False, indent=1)
    except OSError as exc:
        print("[blackbox] 保存偏好失败：%s" % exc, flush=True)
    return out


def maybe_blackbox_autostart(trigger):
    """导航/回放开始时自动开黑匣子（默认关，UI 里勾选后生效）。"""
    prefs = load_blackbox_prefs()
    if not prefs.get("auto") or trigger not in (prefs.get("triggers") or []):
        return
    if BLACKBOX is None:
        return
    try:
        st = BLACKBOX.status()
        if not st.get("online") or st.get("running"):
            return
        BLACKBOX.start("auto_" + str(trigger), 20.0,
                       "自动记录：%s 开始" % trigger)
        print("[blackbox] 自动开始记录（%s）" % trigger, flush=True)
    except Exception as exc:  # noqa: BLE001
        print("[blackbox] 自动开始失败：%s" % exc, flush=True)


def sanitize_recording_name(name):
    if TR is not None:
        return TR.sanitize_name(name)
    name = str(name or "").strip()
    if name.lower().endswith(".json"):
        name = name[:-5]
    name = re.sub(r"[^\w\u4e00-\u9fff .\-]+", "_", name.replace("..", "_"))
    name = name.strip(" ._-")
    return (name or ("rec_" + time.strftime("%Y%m%d_%H%M%S")))[:48]


def recording_path(name):
    d = recordings_dir()
    clean = sanitize_recording_name(name)
    p = os.path.abspath(os.path.join(d, clean + ".json"))
    if os.path.dirname(p) != d:
        raise ValueError("非法录制文件名")
    return p, clean


def unique_recording_name(name):
    base = sanitize_recording_name(name)
    try:
        p, _ = recording_path(base)
        if not os.path.exists(p):
            return base
        for i in range(2, 1000):
            cand = "%s_%d" % (base, i)
            p, _ = recording_path(cand)
            if not os.path.exists(p):
                return cand
    except ValueError:
        pass
    return "%s_%d" % (base, int(time.time()))


def save_recording_doc(doc):
    """原子写。REC_SAVE_LOCK 防止自动保存和手动保存同时写。"""
    if not isinstance(doc, dict):
        raise ValueError("录制内容不是对象")
    name = sanitize_recording_name(doc.get("name"))
    doc["name"] = name
    path, _ = recording_path(name)
    os.makedirs(recordings_dir(), exist_ok=True)
    tmp = path + ".tmp"
    with REC_SAVE_LOCK:
        with open(tmp, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(doc, fh, ensure_ascii=False, separators=(",", ":"),
                      allow_nan=False)
        os.replace(tmp, path)
    return name


def load_recording_doc(name):
    path, clean = recording_path(name)
    st = os.stat(path)
    if st.st_size > 8 * 1024 * 1024:
        raise ValueError("录制文件太大（>8MB）")
    with open(path, "r", encoding="utf-8") as fh:
        doc = json.load(fh)
    if not isinstance(doc, dict):
        raise ValueError("录制文件不是 JSON 对象")
    # 文件名才是唯一身份：外部改名/拷贝后，内部旧 name 不能把保存写回旧文件
    doc["name"] = clean
    if not isinstance(doc.get("raw"), list):
        doc["raw"] = []
    if not isinstance(doc.get("blocks"), list):
        doc["blocks"] = []
    if not isinstance(doc.get("warnings"), list):
        doc["warnings"] = []
    return doc


def list_recording_docs():
    d = recordings_dir()
    out = []
    try:
        names = sorted(os.listdir(d))
    except OSError:
        return out
    for fn in names:
        if not fn.lower().endswith(".json"):
            continue
        p = os.path.join(d, fn)
        try:
            st = os.stat(p)
        except OSError:
            continue
        item = {"name": fn[:-5], "file": fn,
                "size": st.st_size, "mtime": int(st.st_mtime)}
        if st.st_size > 8 * 1024 * 1024:
            item["error"] = "文件太大（>8MB）"
            out.append(item)
            continue
        try:
            with open(p, "r", encoding="utf-8") as fh:
                doc = json.load(fh)
            if not isinstance(doc, dict):
                raise ValueError("不是 JSON 对象")
            item["duration"] = doc.get("duration")
            _blocks = doc.get("blocks") or []
            item["blocks"] = len(_blocks) if isinstance(_blocks, list) else 0
            item["created_at"] = doc.get("created_at")
            item["notes"] = doc.get("notes", "")
            item["edited"] = bool(doc.get("edited"))
            item["edited_duration"] = doc.get("edited_duration")
            item["drop_jitter"] = bool(doc.get("drop_jitter", True))
            item["seg"] = doc.get("seg") if isinstance(doc.get("seg"), dict) else None
            item["warnings"] = list(doc.get("warnings") or [])[:6]
        except (OSError, ValueError) as exc:
            item["error"] = str(exc)
        out.append(item)
    out.sort(key=lambda x: x["mtime"], reverse=True)
    return out


def motion_conflicts(snap=None):
    """正在跑的自动程序（会和我们抢底盘/话题）。proc_snapshot 已排除 web 自己。"""
    snap = proc_snapshot() if snap is None else snap
    out = []
    for label, pats in MOTION_PATTERNS:
        for _, cmd in snap:
            if any(p in cmd for p in pats):
                out.append(label)
                break
    return sorted(set(out))


def _replay_timeline(q, raw_blocks):
    """校验 blocks 并生成时间线（不含硬件/进程检查）。

    返回 (plan, clean_blocks)。plan 里的 steps 就是服务端回放实际使用的时间线，
    网页预览直接按它画，避免前端再维护一套时长算法。
    """
    out = {"ok": False, "doc_ok": False, "msg": "", "warnings": [],
           "steps": [], "from": 1, "to": 1, "blocks": 0, "block_count": 0,
           "total": 0.0, "move_total": 0.0, "gap_total": 0.0,
           "scale": 1.0, "include_first_gap": False,
           "max_speed": 0, "min_speed": 0, "max_steer": 0.0,
           "min_abs_speed": 0, "deadzone_blocks": 0, "pure_steer_blocks": 0,
           "over_limit": False, "hw_checked": False,
           "max_sec": float(CONFIG.get("replay_max_sec", 120.0))}
    if TR is None:
        out["msg"] = "录制/回放模块不可用：%s" % (TR_ERROR or "缺 teleop_record.py")
        return out, []
    try:
        blocks, vwarn, err = TR.validate_blocks(raw_blocks or [])
    except Exception as exc:  # noqa: BLE001
        out["msg"] = "录制内容坏了：%s" % exc
        return out, []
    if err:
        out["msg"] = err
        return out, []
    try:
        fi = int(q.get("from") or 1)
        ti = int(q.get("to") or len(blocks))
    except (TypeError, ValueError):
        out["msg"] = "from/to 不是数字"
        return out, blocks
    try:
        scale = float(q.get("scale") or 1.0)
    except (TypeError, ValueError):
        scale = 1.0
    include_gap = str(q.get("include_gap", "0")).lower() in (
        "1", "true", "yes", "on")
    drop_jitter = str(q.get("drop_jitter", "1")).strip().lower() not in (
        "0", "false", "no", "off")
    # 「剔除抖动」是回放时的过滤器，不改动作表：只给短块打 _skip，
    # 这样关掉开关能立刻用同一份数据再跑，编辑也不会丢。
    run_blocks = (TR.filter_jitter(blocks) if drop_jitter
                  else [dict(b) for b in blocks])
    try:
        summ = TR.timeline_summary(run_blocks, fi, ti, scale, include_gap)
    except Exception as exc:  # noqa: BLE001
        out["msg"] = str(exc)
        return out, blocks
    out.update({
        "from": summ["from"], "to": summ["to"],
        "blocks": summ["blocks"], "block_count": len(blocks),
        "drop_jitter": drop_jitter,
        "skipped": sum(1 for b in run_blocks if b.get("_skip")),
        "total": summ["total"], "move_total": summ["move_total"],
        "gap_total": summ["gap_total"], "scale": summ["scale"],
        "include_first_gap": summ["include_first_gap"],
        "max_speed": summ["max_speed"], "min_speed": summ["min_speed"],
        "max_steer": summ["max_steer"], "min_abs_speed": summ["min_abs_speed"],
        "deadzone_blocks": summ["deadzone_blocks"],
        "pure_steer_blocks": summ["pure_steer_blocks"],
        "warnings": list(vwarn) + list(summ["warnings"]),
        "steps": summ["steps"],
    })
    if out["skipped"] and out["skipped"] >= len(run_blocks):
        out["doc_ok"] = False
        out["msg"] = ("剔除抖动后没有可执行动作 —— 关掉「剔除抖动」再跑，"
                      "或检查动作表")
    elif out["total"] > out["max_sec"] + 1e-6:
        out["doc_ok"] = False
        out["over_limit"] = True
        out["msg"] = ("总时长 %.1fs 超过上限 %.0fs —— 用「从第 A 段到第 B 段」局部运行"
                      % (out["total"], out["max_sec"]))
    else:
        out["doc_ok"] = True
        out["msg"] = "可以回放"
    out["ok"] = bool(out["doc_ok"])
    return out, blocks


def replay_plan(q, raw_blocks):
    """草稿时间线：只做校验/算时长，不碰文件、不发车、不要求硬件。"""
    plan, _blocks = _replay_timeline(q, raw_blocks)
    return plan


def replay_preflight(q, br):
    """回放前检查：返回 dict（ok/doc_ok/hw_ok/msg/摘要/警告/硬件/冲突）。"""
    out = {"ok": False, "doc_ok": False, "hw_ok": True, "msg": "",
           "warnings": [], "hw": {}, "conflicts": []}
    if TR is None:
        out["msg"] = "录制/回放模块不可用：%s" % (TR_ERROR or "缺 teleop_record.py")
        return out
    if REPLAY is not None and getattr(REPLAY, "is_daemon", False):
        try:
            REPLAY.refresh(0.5)
        except Exception:  # noqa: BLE001
            pass
    name = sanitize_recording_name(q.get("name"))
    try:
        doc = load_recording_doc(name)
    except Exception as exc:  # noqa: BLE001
        out["msg"] = "读不到录制：%s" % exc
        return out
    plan, blocks = _replay_timeline(q, doc.get("blocks") or [])
    out.update(plan)
    out["name"] = doc.get("name") or name
    out["duration"] = doc.get("duration")
    out["edited"] = bool(doc.get("edited"))
    out["edited_duration"] = doc.get("edited_duration")
    out["seg"] = doc.get("seg") if isinstance(doc.get("seg"), dict) else None
    out["warnings"] = (list(doc.get("warnings") or [])
                       + list(plan.get("warnings") or []))
    out["safety"] = bool(getattr(br, "safety", False))
    if out["safety"]:
        out["warnings"].append(
            "安全锁对回放不生效（回放有自己的总时长上限）；急停仍然有效")
    if not out["steps"] and not out["doc_ok"]:
        # 校验失败/空表：不用再查硬件，直接给原因
        return out

    # ---- 硬件检查（开环回放不需要定位，只要底盘/激光）----
    hw = {"driver_ok": False, "scan_ok": False}
    hw_ok = True
    hw_msg = "硬件就绪"
    if br is None or not br.available:
        hw_ok = False
        hw_msg = "ROS 不可用（控制台没连上）"
    else:
        try:
            hw["driver_ok"] = bool(br.subscribers() > 0)
        except Exception:  # noqa: BLE001
            hw["driver_ok"] = False
        if not hw["driver_ok"]:
            hw_ok = False
            hw_msg = "底盘驱动没在跑（/teleop_cmd_vel 没有订阅者）—— 先起「底盘+传感器」"
        else:
            scan_age = (time.time() - br._scan_time) if br._scan_time else None
            hw["scan_age"] = round(scan_age, 2) if scan_age is not None else None
            hw["scan_ok"] = bool(scan_age is not None and scan_age <= 1.0)
            if not hw["scan_ok"]:
                hw_ok = False
                hw_msg = "激光数据不新鲜（%s）" % (
                    "还没收到" if scan_age is None else "%.1f s 没更新" % scan_age)
            else:
                # 第一段有速度的动作决定看车头还是车尾
                fwd = True
                for b in blocks[out["from"] - 1:out["to"]]:
                    if b.get("_skip"):
                        continue
                    if abs(int(b.get("speed", 0))) > 1:
                        fwd = int(b["speed"]) > 0
                        break
                try:
                    snap = br._snap()
                    guard_on = bool(getattr(br, "guard", True))
                    guard_dist = float(getattr(br, "guard_dist", 0.8) or 0.8)
                    guard_half = float(getattr(br, "guard_angle", 25.0) or 25.0)
                    min_pts = int(getattr(br, "guard_min_points", 2) or 2)
                    # 避障用的是 ±guard_angle 的大扇区，边界会扫到车侧/地面；
                    # 预检判断"正前方通路"只用一个窄锥，避免把旁边 0.5m 的
                    # 回波算成"车头 0.2m 有东西"。
                    path_half = max(8.0, min(20.0, guard_half))
                    center = br._car_ang(0.0 if fwd else 180.0)
                    hits, near = br._sector_net(center, path_half, 9.9, snap)
                    wide_hits, wide_near = br._sector_net(
                        center, guard_half, 9.9, snap)
                    raw_min = br._sector_min(center, path_half, snap)
                except Exception:  # noqa: BLE001
                    snap = None
                    guard_on = False
                    guard_dist, guard_half = 0.8, 25.0
                    path_half, hits, wide_hits = 20.0, 0, 0
                    near = wide_near = None
                    raw_min = None
                    min_pts = 2
                dirn = "前" if fwd else "后"
                try:
                    off_side = float((getattr(br, "off", {}) or {}).get(
                        "front" if fwd else "rear", 0.0) or 0.0)
                except Exception:  # noqa: BLE001
                    off_side = 0.0
                hw["check_dir"] = dirn
                hw["check_deg"] = round(path_half, 1)
                hw["guard"] = guard_on
                hw["guard_deg"] = round(guard_half, 1)
                hw["guard_dist"] = round(guard_dist, 2)
                hw["front"] = round(near, 2) if near is not None else None
                hw["front_raw"] = round(raw_min[0], 2) if raw_min else None
                hw["front_angle"] = round(raw_min[1], 1) if raw_min else None
                hw["front_hits"] = hits
                hw["front_wide"] = (round(wide_near, 2)
                                    if wide_near is not None else None)
                hw["front_wide_hits"] = wide_hits

                if near is None:
                    # 窄锥里没有回波 = 这段路至少 6m 没东西（或激光照空），
                    # 不能再显示成 0.00m 把车拦死。
                    out["warnings"].append(
                        "%s方 ±%.0f° 内没有回波（按无遮挡处理）"
                        % (dirn, path_half))
                elif near <= 0.02:
                    raw_txt = ("%.2f" % raw_min[0]) if raw_min else "—"
                    out["warnings"].append(
                        "%s方最近净距 0.00 m（原始 %s m）：回波落在安装偏置 %.2f m 内，"
                        "可能是地面/车身反光，不一定是真障碍"
                        % (dirn, raw_txt, off_side))
                    if guard_on:
                        hw_ok = False
                        hw_msg = ("%s方最近净距 0.00 m（原始 %s m，在 %.2f m 安装偏置内）"
                                  "—— 先把车挪开或换个方向；确认是地面反光可关掉避障再跑"
                                  % (dirn, raw_txt, off_side))
                elif near < 0.45:
                    if guard_on:
                        hw_ok = False
                        hw_msg = ("%s方 %.2f m 有东西（±%.0f°，%d 个回波点，<0.45 m）"
                                  "—— 先把车挪开或换个方向"
                                  % (dirn, near, path_half, hits))
                    else:
                        out["warnings"].append(
                            "%s方 %.2f m 有回波（±%.0f°，%d 点），但避障已关："
                            "回放不会自动停，确认安全再跑"
                            % (dirn, near, path_half, hits))

                if (guard_on and hw_ok and wide_near is not None
                        and wide_hits >= min_pts and wide_near < guard_dist):
                    # 和回放中的 path_blocked 用同一套判据：这样预检说能跑，
                    # 回放就不会一启动又被自己的避障立刻暂停。
                    hw_ok = False
                    hw_msg = ("%s方 ±%.0f° 有 %d 个回波在 %.2f m 内（最近净距 %.2f m），"
                              "但正前方窄锥是通的 —— 避障开着会立刻暂停；"
                              "确认这些回波在车侧/地面，可在「高级 → 前方避障」"
                              "关掉避障或把角度调小"
                              % (dirn, guard_half, wide_hits, guard_dist,
                                 wide_near))
                elif near is not None and near < guard_dist:
                    out["warnings"].append(
                        "%s方 %.2f m 在避障阈值 %.2f m 内，回放会立刻暂停"
                        % (dirn, near, guard_dist))
                if not guard_on:
                    out["warnings"].append(
                        "避障已关：回放遇到障碍不会自己停，预检只做提示、不拦运行")

    conflicts = motion_conflicts()
    if FOLLOW is not None:
        try:
            if FOLLOW.running():
                conflicts.append("循迹")
        except Exception:  # noqa: BLE001
            pass
    try:
        if RACE.get("running"):
            conflicts.append("比赛流程")
        if RACE.get("mode"):
            conflicts.append("比赛模式（遥控锁定）")
    except Exception:  # noqa: BLE001
        pass
    if REC is not None:
        try:
            if REC.running:
                conflicts.append("正在录制")
        except Exception:  # noqa: BLE001
            pass
    if REPLAY is not None:
        try:
            if REPLAY.running():
                conflicts.append("已经在回放")
        except Exception:  # noqa: BLE001
            pass
    conflicts = sorted(set(conflicts))
    out["conflicts"] = conflicts
    if conflicts and hw_ok:
        hw_ok = False
        hw_msg = "正在跑：%s —— 先停掉再回放" % "、".join(conflicts)

    out["hw"] = hw
    out["hw_ok"] = hw_ok
    out["hw_msg"] = hw_msg
    out["hw_checked"] = True
    out["can_force"] = bool(out["doc_ok"] and not conflicts
                            and not hw_ok)
    out["ok"] = bool(out["doc_ok"] and hw_ok)
    if out["ok"]:
        out["msg"] = "可以回放"
    elif out["doc_ok"]:
        out["msg"] = hw_msg
    return out




# ---------------------------------------------------------------------------
# 常驻服务客户端（replayd / blackboxd）
# ---------------------------------------------------------------------------
class DaemonError(RuntimeError):
    pass


class HttpDaemon:
    """127.0.0.1 上的小 HTTP 服务客户端（只用于本机常驻服务）。"""

    def __init__(self, name, base, script_dir="", start_script="",
                 restart_script=""):
        self.name = name
        self.base = base.rstrip("/")
        self.script_dir = script_dir or os.path.dirname(os.path.abspath(__file__))
        self.start_script = start_script
        self.restart_script = restart_script

    def _url(self, path):
        return self.base + (path if path.startswith("/") else "/" + path)

    def request(self, path, method="GET", payload=None, timeout=1.0):
        data = None
        headers = {}
        if payload is not None:
            data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            headers["Content-Type"] = "application/json; charset=utf-8"
        req = urllib.request.Request(self._url(path), data=data,
                                     headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                raw = resp.read()
        except urllib.error.HTTPError as exc:
            try:
                body = json.loads(exc.read().decode("utf-8"))
                msg = body.get("msg") or body.get("error") or str(exc)
            except Exception:  # noqa: BLE001
                msg = str(exc)
            raise DaemonError(msg)
        except Exception as exc:  # noqa: BLE001
            raise DaemonError("%s 连不上：%s" % (self.name, exc))
        try:
            obj = json.loads(raw.decode("utf-8"))
        except Exception:  # noqa: BLE001
            raise DaemonError("%s 返回的不是 JSON" % self.name)
        if isinstance(obj, dict) and obj.get("ok") is False:
            raise DaemonError(obj.get("msg") or "%s 操作失败" % self.name)
        return obj if isinstance(obj, dict) else {}

    def get(self, path, timeout=0.8):
        return self.request(path, "GET", None, timeout)

    def post(self, path, payload=None, timeout=2.0):
        return self.request(path, "POST", payload or {}, timeout)

    def health(self, timeout=0.4):
        try:
            d = self.get("/health", timeout)
            return bool(d.get("ok"))
        except Exception:  # noqa: BLE001
            return False

    def run_script(self, name):
        path = os.path.join(self.script_dir, name)
        if not os.path.exists(path):
            return False, "缺脚本 %s" % name
        try:
            kw = {}
            if IS_POSIX:
                kw["start_new_session"] = True
            subprocess.Popen(["bash", path], cwd=self.script_dir,
                             stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL, **kw)
            return True, ""
        except Exception as exc:  # noqa: BLE001
            return False, str(exc)

    def ensure(self, wait=5.0):
        if self.health():
            return True, ""
        if not self.start_script:
            return False, "%s 没在跑" % self.name
        ok, msg = self.run_script(self.start_script)
        if not ok:
            return False, msg
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait:
            if self.health(0.3):
                return True, ""
            time.sleep(0.25)
        return False, "%s 启动超时" % self.name

    def restart(self):
        if self.restart_script:
            ok, msg = self.run_script(self.restart_script)
            if not ok:
                return False, msg
        else:
            self.run_script("replay_stop.sh")
            self.run_script(self.start_script)
        time.sleep(0.4)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 6.0:
            if self.health(0.3):
                return True, ""
            time.sleep(0.25)
        return False, "%s 重启超时" % self.name


class ReplayProxy:
    """和 teleop_record.ReplayPlayer 同接口，但把回放交给常驻 replayd。"""

    is_daemon = True

    def __init__(self, bridge, daemon, max_sec=120.0, pause_max_sec=60.0):
        self.bridge = bridge
        self.daemon = daemon
        self.max_sec = float(max_sec)
        self.pause_max_sec = float(pause_max_sec)
        self._lock = threading.Lock()
        self._status = {"running": False, "state": "idle", "online": False,
                        "service": "daemon", "available": False,
                        "msg": "回放服务未连接"}
        self._status_t = 0.0
        self._stop_poll = False
        threading.Thread(target=self._poll_loop, daemon=True).start()

    # ---- 状态 ----
    def _poll_loop(self):
        while not self._stop_poll:
            try:
                self.refresh(0.6)
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.5)

    def refresh(self, timeout=0.8):
        try:
            st = self.daemon.get("/status", timeout)
            st.pop("ok", None)
            st["service"] = "daemon"
            st["online"] = True
            st["available"] = True
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                prev = dict(self._status)
            st = {"running": False, "state": "offline", "service": "daemon",
                  "online": False, "available": False,
                  "error": str(exc), "msg": str(exc),
                  "name": prev.get("name", ""),
                  "reason": prev.get("reason", "")}
        with self._lock:
            self._status = st
            self._status_t = time.monotonic()
        return st

    def status(self, light=False):
        with self._lock:
            st = dict(self._status)
            age = time.monotonic() - self._status_t
        if age > 2.0:
            st = self.refresh(0.5)
        if light:
            keys = ("running", "state", "reason", "name", "from", "to",
                    "block", "block_total", "elapsed", "total", "progress",
                    "on_block", "beat_timeout", "last_beat_age", "phase",
                    "speed", "steer", "forced", "online", "service", "error",
                    "msg", "version", "available")
            return {k: st.get(k) for k in keys if k in st}
        return st

    def running(self):
        with self._lock:
            return bool(self._status.get("running"))

    @property
    def online(self):
        with self._lock:
            return bool(self._status.get("online"))

    # ---- 配置 ----
    def _config_snapshot(self):
        b = self.bridge
        lim = steer_limits()
        sc = steer_center_snapshot(b)
        return {
            "guard": {
                "on": bool(getattr(b, "guard", True)),
                "dist": float(getattr(b, "guard_dist", 0.8)),
                "angle": float(getattr(b, "guard_angle", 35.0)),
                "min_points": int(getattr(b, "guard_min_points", 2)),
                "hard_dist": float(CONFIG.get("guard_hard_dist", 0.4) or 0.0),
                "yaw_offset": float(getattr(b, "guard_yaw_offset", 0.0)),
                "off": dict(getattr(b, "off", {}) or {}),
            },
            "brake": {
                "on": bool(getattr(b, "brake_on", True)),
                "pwm": float(getattr(b, "brake_pwm", 150.0)),
                "sec": float(getattr(b, "brake_sec", 0.3)),
                "min_cmd": float(getattr(b, "brake_min_cmd", 100.0)),
            },
            "steer": {
                "trim": float(sc["deg"]),
                "neutral_servo_pwm": int(sc["neutral_servo_pwm"]),
                "left_limit": float(min(36.0, lim.get("left", 26.0))),
                "right_limit": float(min(36.0, lim.get("right", 26.0))),
                "return_comp": steer_return_snapshot(b),
            },
        }

    def set_config(self, cfg=None):
        try:
            return self.daemon.post("/config",
                                    {"config": cfg or self._config_snapshot()},
                                    timeout=0.8)
        except Exception as exc:  # noqa: BLE001
            print("[replay] 推送配置失败：%s" % exc, flush=True)
            return None

    # ---- 控制 ----
    def start(self, blocks, from_i=1, to_i=None, time_scale=1.0,
              on_block="pause", beat_timeout=15.0, include_first_gap=False,
              name="", forced=False, drop_jitter=True):
        if self.running():
            raise RuntimeError("已经在回放")
        # 1) 先同步最新中位与左右上限到 replayd，再让网页侧闭嘴
        cfg = self._config_snapshot()
        self.set_config(cfg)
        try:
            self.bridge.quiet()
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.35)
        payload = {
            "name": name or sanitize_recording_name(name),
            "recordings_dir": recordings_dir(),
            "from": int(from_i or 1),
            "to": int(to_i) if to_i else None,
            "scale": float(time_scale or 1.0),
            "include_gap": bool(include_first_gap),
            "drop_jitter": bool(drop_jitter),
            "on_block": on_block or "pause",
            "beat_timeout": float(beat_timeout or 0.0),
            "forced": bool(forced),
            "manual_quiet_sec": 0.30,
            "config": cfg,
        }
        out = self.daemon.post("/start", payload, timeout=4.0)
        out.pop("ok", None)
        with self._lock:
            self._status.update({
                "running": True, "state": "playing", "online": True,
                "service": "daemon", "available": True,
                "name": out.get("name") or payload["name"],
                "from": out.get("from"), "to": out.get("to"),
                "block": out.get("from"), "block_total": out.get("blocks"),
                "total": out.get("total"), "elapsed": 0.0, "progress": 0.0,
                "on_block": out.get("on_block"), "beat_timeout": out.get("beat_timeout"),
                "reason": "",
            })
            self._status_t = time.monotonic()
        return out

    def stop(self, reason="用户停止"):
        try:
            self.daemon.post("/stop", {"reason": str(reason)}, timeout=6.0)
        except Exception as exc:  # noqa: BLE001
            print("[replay] 停止失败：%s" % exc, flush=True)
        self.refresh(0.5)
        return True

    def abort(self, reason="手动接管", takeover=True):
        path = "/takeover" if takeover else "/stop"
        try:
            self.daemon.post(path, {"reason": str(reason)},
                             timeout=(1.2 if takeover else 6.0))
        except Exception as exc:  # noqa: BLE001
            print("[replay] 接管/中止失败：%s" % exc, flush=True)
            return False
        with self._lock:
            self._status.update({"running": False, "state": "aborted",
                                 "reason": str(reason)})
            self._status_t = time.monotonic()
        return True

    def force_stop(self, reason="强制停止", brake=True):
        return self.abort(reason, takeover=False)

    def pause(self):
        try:
            out = self.daemon.post("/pause", {}, timeout=1.0)
            self.refresh(0.4)
            return bool(out.get("ok", True)), out.get("msg", "")
        except Exception as exc:  # noqa: BLE001
            return False, str(exc)

    def resume(self):
        try:
            out = self.daemon.post("/resume", {}, timeout=1.0)
            self.refresh(0.4)
            return bool(out.get("ok", True)), out.get("msg", "")
        except Exception as exc:  # noqa: BLE001
            return False, str(exc)

    def beat(self):
        try:
            out = self.daemon.post("/beat", {}, timeout=0.5)
            return bool(out.get("ok"))
        except Exception:  # noqa: BLE001
            return False

    def ensure(self):
        return self.daemon.ensure()


class BlackboxProxy:
    """网页 → blackboxd 的代理（状态/启停/标记/列表）。"""

    def __init__(self, daemon, data_dir=""):
        self.daemon = daemon
        self.data_dir = data_dir
        self._lock = threading.Lock()
        self._status = {"running": False, "online": False,
                        "available": False, "msg": "黑匣子服务未连接"}
        self._status_t = 0.0
        self._stop_poll = False
        threading.Thread(target=self._poll_loop, daemon=True).start()

    def _poll_loop(self):
        while not self._stop_poll:
            try:
                self.refresh(0.7)
            except Exception:  # noqa: BLE001
                pass
            time.sleep(1.0)

    def refresh(self, timeout=0.8):
        try:
            st = self.daemon.get("/status", timeout)
            st.pop("ok", None)
            st["online"] = True
            st["available"] = True
        except Exception as exc:  # noqa: BLE001
            st = {"running": False, "online": False, "available": False,
                  "error": str(exc), "msg": str(exc)}
        with self._lock:
            self._status = st
            self._status_t = time.monotonic()
        return st

    def status(self):
        with self._lock:
            st = dict(self._status)
            age = time.monotonic() - self._status_t
        if age > 3.0:
            st = self.refresh(0.5)
        return st

    def start(self, name="", hz=20, note=""):
        out = self.daemon.post("/start", {"name": name, "hz": hz,
                                          "note": note}, timeout=2.0)
        out.pop("ok", None)
        self.refresh(0.5)
        return out

    def stop(self):
        out = self.daemon.post("/stop", {}, timeout=6.0)
        out.pop("ok", None)
        self.refresh(0.5)
        return out

    def mark(self, label="", note=""):
        return self.daemon.post("/mark", {"label": label, "note": note},
                                timeout=1.0)

    def list(self):
        return self.daemon.get("/list", 1.5).get("items") or []

    def ensure(self):
        return self.daemon.ensure()


def record_autosave_loop():
    """录制到 300s / 手动停止后由这里兜底落盘（不在 20Hz 控制循环里做 IO）。"""
    while True:
        time.sleep(1.0)
        doc = None
        try:
            if REC is None or not REC.need_autosave():
                continue
            doc = REC.take_auto_doc(time.monotonic())
            if doc is None:
                continue
            if doc.get("blocks"):
                save_recording_doc(doc)
                REC.mark_saved(True, name=doc.get("name"))
                print("[rec] 到上限，已自动保存 %s" % doc.get("name"), flush=True)
            else:
                REC.mark_saved(False, "没有录到有效动作", name=doc.get("name"))
                print("[rec] 到上限，但没录到有效动作", flush=True)
        except Exception as exc:  # noqa: BLE001
            try:
                REC.mark_saved(False, str(exc),
                               name=(doc.get("name") if doc else None))
            except Exception:  # noqa: BLE001
                pass
            print("[rec] 自动保存失败：%s" % exc, flush=True)


LOC_HOLD_FILE = "/tmp/loc_hold"
LOC_HOLD_WANT = "/tmp/loc_hold_wanted"
# 自动全图重定位的运行时开关：文件在 = 关闭（默认开）。map_localizer 直接读它。
LOC_AUTO_OFF_FILE = "/tmp/loc_auto_off"


def loc_hold_apply(on):
    """定位保持/冻结：map_localizer.py 只认这个文件，所以统一状态之外还要真正写它。

    /tmp/loc_hold_wanted 是给“启动定位”命令看的：它启动时会先删 /tmp/loc_hold
    避免上次残留，但如果用户在运行开关里选了“保持”，要按 marker 再补回来。
    """
    try:
        if on:
            with open(LOC_HOLD_FILE, "w", encoding="utf-8") as fh:
                fh.write("hold\n")
            with open(LOC_HOLD_WANT, "w", encoding="utf-8") as fh:
                fh.write("hold\n")
        else:
            for p in (LOC_HOLD_FILE, LOC_HOLD_WANT):
                if os.path.exists(p):
                    os.remove(p)
    except OSError as exc:
        print("[loc] 写 %s 失败：%s" % (LOC_HOLD_FILE, exc), flush=True)
        return False, str(exc)
    return True, ""


def read_loc_status():
    """自带定位写的 /tmp/loc_status.json（1 Hz）+ 进程在不在。"""
    out = {"stale": True, "running": False}
    p = PROCESSES.get("loc")
    if p is not None:
        try:
            out["running"] = bool(p.running() or p.external_running())
        except Exception:  # noqa: BLE001
            out["running"] = False
    try:
        with open("/tmp/loc_status.json", "r", encoding="utf-8") as fh:
            d = json.load(fh)
        if isinstance(d, dict):
            out.update(d)
            out["stale"] = (time.time() - float(d.get("t", 0.0))) > 4.0
    except (OSError, ValueError):
        pass
    if not out["running"]:
        out["stale"] = True
    return out


def read_follow_status():
    alive = bool(FOLLOW is not None and FOLLOW.running())
    out = {"running": alive, "pid": (FOLLOW.proc.pid if alive else None), "stale": True}
    try:
        with open(FOLLOW_STATUS_FILE, "r", encoding="utf-8") as fh:
            d = json.load(fh)
        if isinstance(d, dict):
            out.update(d)
            out["stale"] = (time.time() - float(d.get("t", 0.0))) > 3.0
    except (OSError, ValueError):
        pass
    # 进程才是真相：文件里写着 running、进程早没了 → 别显示"运行中"
    out["running"] = bool(alive and not out.get("done"))
    if not out["running"]:
        out["pid"] = None
    return out


def read_preset_status():
    """参数预设状态（扫描 presets/ + 当前 nav yaml + nav 进程启动时刻）。"""
    if PRESETS is None:
        return {"available": False, "error": PRESETS_ERROR or "preset_apply.py 不可用"}
    try:
        st = PRESETS.status(CONFIG["workspace"])
        st["available"] = True
        return st
    except Exception as exc:  # noqa: BLE001
        return {"available": False, "error": str(exc)}


# ---------------------------------------------------------------------------
# 进程管理
# ---------------------------------------------------------------------------
class ManagedProcess:
    def __init__(self, key, label, cmd, desc="", sig=None):
        self.key = key
        self.label = label
        self.cmd = cmd
        self.desc = desc
        self.sig = sig
        self.proc = None
        self.started_at = 0.0
        self.exit_code = None
        self.logs = deque(maxlen=400)
        self.lock = threading.Lock()

    def _reader(self, proc):
        for line in iter(proc.stdout.readline, ""):
            self.logs.append(line.rstrip("\n"))
        try:
            proc.stdout.close()
        except Exception:  # noqa: BLE001
            pass

    def start(self):
        with self.lock:
            if self.proc and self.proc.poll() is None:
                return False, "已在运行"
            self.exit_code = None
            self.logs.clear()
            try:
                kwargs = dict(
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    stdin=subprocess.DEVNULL, text=True, bufsize=1,
                    cwd=CONFIG["workspace"],
                )
                if IS_POSIX:
                    kwargs["start_new_session"] = True
                self.proc = subprocess.Popen(self.cmd, **kwargs)
            except Exception as exc:  # noqa: BLE001
                return False, f"启动失败: {exc}"
            self.started_at = time.time()
            threading.Thread(target=self._reader, args=(self.proc,), daemon=True).start()
            return True, f"已启动 pid={self.proc.pid}"

    def stop(self):
        with self.lock:
            proc = self.proc
        if not proc or proc.poll() is not None:
            return False, "未在运行"
        try:
            if IS_POSIX:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            else:
                proc.send_signal(signal.CTRL_BREAK_EVENT)
        except Exception:  # noqa: BLE001
            proc.terminate()
        for _ in range(50):
            if proc.poll() is not None:
                break
            time.sleep(0.1)
        if proc.poll() is None:
            try:
                if IS_POSIX:
                    os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                else:
                    proc.terminate()
            except Exception:  # noqa: BLE001
                pass
            time.sleep(1.0)
        if proc.poll() is None:
            try:
                if IS_POSIX:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                else:
                    proc.kill()
            except Exception:  # noqa: BLE001
                pass
        return True, "已停止"

    def running(self):
        return bool(self.proc and self.proc.poll() is None)

    def external_running(self):
        """控制台没在管，但进程确实在跑（多半是重启网页服务之前启动的）。"""
        if self.running():
            return False
        return bool(self.sig) and proc_running(self.sig)

    def stop_external(self):
        """按进程名把"控制台管不到的"实例连同子进程一起杀掉。"""
        if not self.sig:
            return False, "没有识别特征，杀不了"
        me = os.getpid()
        targets = []
        for entry in os.listdir("/proc"):
            if not entry.isdigit() or int(entry) == me:
                continue
            try:
                with open(f"/proc/{entry}/cmdline", "rb") as fh:
                    cmd = fh.read().replace(b"\x00", b" ").decode("utf-8", "replace")
            except OSError:
                continue
            if self.sig in cmd and "racecar_web" not in cmd:
                targets.append(int(entry))
        if not targets:
            return False, "没找到在跑的外部进程"
        killed = 0
        for pid in targets:
            killed += len(kill_tree(pid))
        return True, f"已停止 {killed} 个进程（{self.sig}）"

    def status(self):
        running = self.running()
        if self.proc and not running and self.exit_code is None:
            self.exit_code = self.proc.returncode
        ext = self.external_running()
        return {
            "key": self.key, "label": self.label, "desc": self.desc,
            "running": running, "external": ext,
            "pid": self.proc.pid if running else None,
            "uptime": round(time.time() - self.started_at, 1) if running else 0,
            "exit_code": self.exit_code, "cmd": " ".join(self.cmd),
        }

    def tail(self, n=200):
        return list(self.logs)[-n:]


def action_signature(cmd):
    """从命令行里挑一个能识别这个动作的"特征串"（用来认领重启前启动的进程）。

    注意：`ros(...)` 的 cmd 是 ["bash","-lc","source ...; exec python3 -u /x/y.py --a b"]，
    整条 shell 串是一个 token。不能直接 basename 整串（会得到 "--status-file
    /tmp/loc_status.json" 的尾巴），要把串拆成词再找 .py/.sh。
    """
    words = []
    for tok in cmd:
        words.extend(str(tok).split())
    for ext in (".py", ".launch.py", ".sh"):
        for w in reversed(words):
            w = w.strip("'\"")
            if w.startswith("-") or not w.endswith(ext):
                continue
            base = os.path.basename(w)
            if base in ("bash", "sh", "python3", "python"):
                continue
            return base
    return None


def loc_action_cmd(ws, start=None):
    """自带定位的启动命令。start="x,y,yaw度"；None = 等 /initialpose（冷启动全图搜索）。"""
    mapdir = os.path.join(ws, "src/racecar/map")
    return ["bash", "-lc",
            'source /opt/ros/humble/setup.bash 2>/dev/null; '
            f'source "{ws}/install/setup.bash" 2>/dev/null; '
            'MAP="$(cat ' + os.path.join(ws, ACTIVE_MAP_FILE) + ' 2>/dev/null)"; '
            '[ -n "$MAP" ] || MAP=' + DEFAULT_MAP + '; '
            '[ -f "' + mapdir + '/$MAP.yaml" ] || MAP=' + DEFAULT_MAP + '; '
            'rm -f /tmp/loc_hold; '
            '[ -f /tmp/loc_hold_wanted ] && touch /tmp/loc_hold; '
            'exec python3 -u ' + os.path.join(ws, "src/racecar/scripts/map_localizer.py") +
            ' --map "' + mapdir + '/$MAP.yaml"'
            ' --start=' + (start or "none") +
            ' --rate 3.0 --status-file /tmp/loc_status.json'
            ' --freeze-flag /tmp/loc_hold']


def build_actions(ws):
    def sh(name, *args):
        return ["bash", os.path.join(ws, name), *args]

    def ros(inner):
        return ["bash", "-lc",
                "source /opt/ros/humble/setup.bash 2>/dev/null; "
                f'source "{ws}/install/setup.bash" 2>/dev/null; {inner}']

    entries = [
        ("car", "底盘+传感器 (car.sh)", sh("car.sh"), "启动底盘驱动、雷达、IMU、RF2O，供遥控使用"),
        ("nav", "RF2O 导航 (nav.sh)", sh("nav.sh"), "Run_car + Nav2，加载静态地图"),
        ("mapstatic", "加载当前地图 (map_server)",
         ["bash", "-lc",
          'MAP="$(cat %s/%s 2>/dev/null)"; [ -n "$MAP" ] || MAP=%s; '
          '[ -f "%s/src/racecar/map/$MAP.yaml" ] || MAP=%s; '
          'exec bash "%s/map_static.sh" "%s/src/racecar/map/$MAP.yaml"'
          % (ws, ACTIVE_MAP_FILE, DEFAULT_MAP, ws, DEFAULT_MAP, ws, ws)],
         "把当前地图（.active_map，默认 test_map）发到 /map，给地图页画图用（不导航）"),
        ("loc", "自带定位 (map_localizer)", loc_action_cmd(ws),
         "扫描匹配定位；启动后自动全图找位姿（也可在地图页点位置）；地图用当前地图"),
        ("nav_one", "单点导航 (nav_one.sh)", sh("nav_one.sh"), "Cartographer 里程计 + Nav2"),
        ("gmapping", "GMapping 建图", sh("gmapping.sh"), "RF2O + GMapping"),
        ("gmapping_rviz", "GMapping 建图 + RViz", sh("gmapping.sh", "--rviz"), "同上，带 rviz"),
        ("cartographer", "Cartographer 建图", sh("cartographer.sh"), "Cartographer 纯建图"),
        ("cartographer_rviz", "Cartographer 建图 + RViz", sh("cartographer.sh", "--rviz"), "同上，带 rviz"),
        ("explorer", "自主探索 (explorer.sh)", sh("explorer.sh", "--no-rviz"), "Cartographer + Nav2 一体化"),
        ("explorer_save", "自主探索 + 存图", sh("explorer.sh", "--save-map", "--no-rviz"), "退出时自动保存地图"),
        ("save_map", "保存地图 (save.sh)", sh("save.sh"),
         "固定存到 src/racecar/map/test_map；要另存名请用地图页「存为新图」"),
        ("go", "多点导航 go.py", ros("exec python3 -u " + os.path.join(ws, "src/racecar/scripts/go.py")),
         "按 out_test.csv 多点导航，含红绿灯停车"),
        ("go_one", "单点导航 go_one.py", ros("exec python3 -u " + os.path.join(ws, "src/racecar/scripts/go_one.py")),
         "按 out_test.csv 逐点导航"),
        ("traffic", "红绿灯识别", ros("exec python3 -u " + os.path.join(ws, "src/racecar/scripts/traffic_light_detector.py")),
         "发布 /road_perception（会占用摄像头；用网页「感知」页更省事）"),
        ("line_follow", "视觉巡线 (dual_color)", ros("exec python3 -u " + os.path.join(ws, "src/racecar/scripts/dual_color_line_follower.py")),
         "黄线双边巡线，任务二/三用；会占用摄像头"),
        ("crosswalk", "人行道识别 (person.py)", ros("exec python3 -u " + os.path.join(ws, "src/racecar/scripts/person.py")),
         "白色 A4 纸人行道检测；会占用摄像头"),
        ("viz_rviz", "可视化 · 真实 RViz2", sh("viz_rviz.sh"),
         "Xvfb + RViz2 + noVNC，浏览器里操作原版界面（只读）"),
        ("viz_foxglove", "可视化 · Foxglove 桥 (8765)", sh("viz_foxglove.sh"),
         "Lichtblick/Foxglove 连接；默认只读，浏览器发布需单独授权"),
        ("viz_rosbridge", "可视化 · Rosbridge (9090)", sh("viz_rosbridge.sh"),
         "兼容旧工具；必须先授权浏览器发布（10 分钟自动关）"),
    ]
    return {e[0]: ManagedProcess(*e, sig=action_signature(e[2])) for e in entries}


PROCESSES = {}


def _viz_action(key):
    p = PROCESSES.get(key)
    if p is None:
        return {"running": False, "external": False, "pid": None}
    return p.status()


def viz_state():
    """可视化入口的状态：给网页「可视化」页直接渲染。"""
    ip = local_ip()
    rviz_ok = bool(
        shutil.which("Xvfb") and shutil.which("x11vnc")
        and (os.path.exists("/opt/ros/humble/bin/rviz2") or shutil.which("rviz2"))
        and os.path.isdir("/usr/share/novnc"))
    fg_ok = os.path.exists(os.path.expanduser("~/foxglove_ws/install/setup.bash"))
    rb_ok = os.path.isdir("/opt/ros/humble/share/rosbridge_server")
    rv = _viz_action("viz_rviz")
    fg = _viz_action("viz_foxglove")
    rb = _viz_action("viz_rosbridge")
    vnc_host = ip or socket.gethostname()
    rv_running = bool(rv.get("running") or rv.get("external")
                      or proc_running("rviz2 -d"))
    fg_running = bool(fg.get("running") or fg.get("external")
                      or proc_running("lib/foxglove_bridge/foxglove_bridge"))
    rb_running = bool(rb.get("running") or rb.get("external")
                      or proc_running("rosbridge_websocket"))
    return {
        "ip": ip,
        "rviz": {
            "running": rv_running,
            "external": bool(rv.get("external")), "available": rviz_ok,
            "pid": rv.get("pid"), "port": 6080,
            "url": ("http://%s:6080/vnc.html?host=%s&port=5900"
                    "&autoconnect=1&resize=scale" % (vnc_host, vnc_host)),
        },
        "foxglove": {
            "running": fg_running,
            "external": bool(fg.get("external")), "available": fg_ok,
            "pid": fg.get("pid"), "port": 8765,
            "url": "ws://%s:8765" % vnc_host,
        },
        "rosbridge": {
            "running": rb_running,
            "external": bool(rb.get("external")), "available": rb_ok,
            "pid": rb.get("pid"), "port": 9090,
            "url": "ws://%s:9090" % vnc_host,
        },
        "publish": viz_publish_state(),
    }


VIZ_DIR = os.path.join(os.path.expanduser("~"), ".racecar-viz")


# ---------------------------------------------------------------------------
# 浏览器终端（2026-10-24 加）
#   xterm.js <--WebSocket--> racecar_web.py <--PTY--> tmux/bash
#
# 安全说明：终端 = 一个不需要密码的 shell（服务进程本身就是 bianbu），
# 会绕过网页安全锁和避障。所以默认关闭，必须在网页上手动授权；
# 授权时长可选（10 分钟 ~ 4 小时 / 手动关闭），到期只断开输入，
# 不杀 tmux 里的进程（避免跑车途中被强杀导致失控）。
#
# 多标签页：每个标签对应一个 tmux 会话（racecar-web / racecar-2 / ...），
# 互不干扰；WebSocket 用 ?session=<name> 指定。
# ---------------------------------------------------------------------------
TERM_QUICK_FILE = os.path.join(VIZ_DIR, "quickcmds.json")
TERM_AUDIT_FILE = os.path.join(VIZ_DIR, "term_audit.log")
# 整车重启后也保留授权（2026-10-29 改）：放 home，不再放 /tmp。
# 旧版本在 /tmp/racecar_term_auth.json，启动时做一次迁移。
TERM_AUTH_FILE = os.path.join(VIZ_DIR, "term_auth.json")
TERM_AUTH_LEGACY = "/tmp/racecar_term_auth.json"
TERM_SESSION = "racecar-web"
TERM_SESSION_RE = re.compile(r"^racecar-[a-z0-9][a-z0-9-]{0,23}$")
TERM_ASSETS = ("xterm.js", "xterm.css", "addon-fit.js")
TERM_MAX_CONNS = 8
TERM_MAX_SESSIONS = 8
TERM = {"allow": False, "until": 0.0, "sec": 3600.0, "forever": False,
        "lock": threading.Lock()}
TERM_CONNS = set()
TERM_CONNS_LOCK = threading.Lock()
_WS_GUID = b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

DEFAULT_QUICKCMDS = {
    "groups": [
        {"name": "状态", "items": [
            {"label": "话题列表", "cmd": "ros2 topic list"},
            {"label": "节点列表", "cmd": "ros2 node list"},
            {"label": "scan 频率", "cmd": "ros2 topic hz /scan"},
            {"label": "看 web.log", "cmd": "tail -n 80 ~/racecar/web.log"},
            {"label": "磁盘 / 内存", "cmd": "df -h ~; free -h"},
        ]},
        {"name": "导航 · 跑车", "items": [
            {"label": "启动底盘", "cmd": "bash ~/racecar/car.sh", "danger": True,
             "desc": "启动底盘驱动、雷达、IMU、RF2O"},
            {"label": "启动导航", "cmd": "bash ~/racecar/nav.sh", "danger": True,
             "desc": "Run_car + Nav2，车会自己动"},
        ]},
        {"name": "系统", "items": [
            {"label": "网络 / 端口", "cmd": "ip -brief addr; ss -ltn"},
            {"label": "负载前 8", "cmd": "uptime; ps -eo pcpu,pmem,args --sort=-pcpu | head -8"},
        ]},
    ]
}


def _term_fmt_left(left):
    left = max(0, int(left))
    if left >= 3600:
        return "%d:%02d:%02d" % (left // 3600, (left % 3600) // 60, left % 60)
    return "%02d:%02d" % (left // 60, left % 60)


def term_state():
    now = time.time()
    with TERM["lock"]:
        allow = bool(TERM["allow"]) and (TERM["forever"] or TERM["until"] > now)
        if TERM["allow"] and not allow:
            # 到期了，顺便把内存状态清掉（文件里留旧值没关系，启动时会再判断）
            TERM["allow"] = False
            TERM["forever"] = False
            TERM["until"] = 0.0
        forever = bool(TERM["forever"]) and allow
        left = 0.0 if forever else (max(0.0, TERM["until"] - now) if allow else 0.0)
        sec = 0.0 if forever else TERM["sec"]
    with TERM_CONNS_LOCK:
        conns = len(TERM_CONNS)
    return {
        "allow": allow,
        "forever": forever,
        "left": round(left, 1),
        "left_text": "手动关闭" if forever else _term_fmt_left(left),
        "sec": sec,
        "session": TERM_SESSION,
        "tmux": bool(shutil.which("tmux")),
        "available": bool(_PTY_OK),
        "user": os.environ.get("USER") or os.environ.get("LOGNAME") or "bianbu",
        "connections": conns,
        "max_connections": TERM_MAX_CONNS,
    }


def term_allowed():
    return term_state()["allow"]


def term_audit(text):
    """审计：只记连接/授权/快速命令，不记手敲的内容（避免把 sudo 密码写进去）。"""
    try:
        os.makedirs(VIZ_DIR, exist_ok=True)
        try:
            if os.path.getsize(TERM_AUDIT_FILE) > 2 * 1024 * 1024:
                for i in (2, 1):
                    src = TERM_AUDIT_FILE + (".%d" % i if i else "")
                    dst = TERM_AUDIT_FILE + ".%d" % (i + 1)
                    if os.path.exists(src):
                        os.replace(src, dst)
                os.replace(TERM_AUDIT_FILE, TERM_AUDIT_FILE + ".1")
        except OSError:
            pass
        with open(TERM_AUDIT_FILE, "a", encoding="utf-8") as fh:
            fh.write("%s %s\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), text))
    except OSError:
        pass


def term_log(msg, host=""):
    print("[term] %s%s" % (msg, ("（%s）" % host) if host else ""), flush=True)
    term_audit(("%s " % host if host else "") + msg)


def _term_save_auth():
    obj = {"allow": bool(TERM["allow"]), "until": float(TERM["until"]),
           "sec": float(TERM["sec"]), "forever": bool(TERM["forever"])}
    try:
        os.makedirs(VIZ_DIR, exist_ok=True)
        tmp = TERM_AUTH_FILE + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(obj, fh)
        os.replace(tmp, TERM_AUTH_FILE)
    except OSError:
        pass


def _term_load_auth():
    """授权跨 web 服务重启/整车重启保留（放 home）；兼容旧的 /tmp 文件。"""
    obj = None
    for path in (TERM_AUTH_FILE, TERM_AUTH_LEGACY):
        try:
            with open(path, "r", encoding="utf-8") as fh:
                obj = json.load(fh)
            break
        except (OSError, ValueError):
            continue
    if not isinstance(obj, dict) or not obj.get("allow"):
        return
    forever = bool(obj.get("forever"))
    try:
        until = float(obj.get("until") or 0)
    except (TypeError, ValueError):
        until = 0.0
    if forever or until > time.time():
        with TERM["lock"]:
            TERM["allow"] = True
            TERM["forever"] = forever
            TERM["until"] = 0.0 if forever else until
            try:
                TERM["sec"] = float(obj.get("sec") or 0) or 3600.0
            except (TypeError, ValueError):
                TERM["sec"] = 3600.0
        # 旧文件迁到新位置，下次不再依赖 /tmp
        if os.path.abspath(path) != os.path.abspath(TERM_AUTH_FILE):
            _term_save_auth()


_term_load_auth()


def _term_apply(allow, sec=None, forever=False):
    """只改 live 状态，不落盘到统一开关表。"""
    now = time.time()
    with TERM["lock"]:
        if allow:
            forever = bool(forever) or (sec is not None and float(sec) <= 0)
            if forever:
                TERM["forever"] = True
                TERM["until"] = 0.0
                TERM["sec"] = 0.0
            else:
                TERM["forever"] = False
                if sec:
                    TERM["sec"] = max(60.0, min(604800.0, float(sec)))
                elif not TERM["sec"]:
                    TERM["sec"] = 3600.0
                TERM["until"] = now + TERM["sec"]
            TERM["allow"] = True
        else:
            TERM["allow"] = False
            TERM["forever"] = False
            TERM["until"] = 0.0
        forever = bool(TERM["forever"])
        left = 0.0 if forever else (max(0.0, TERM["until"] - now) if allow else 0.0)
        sec_now = 0.0 if forever else TERM["sec"]
    return {"allow": bool(allow), "forever": forever, "left": round(left, 1),
            "left_text": "手动关闭" if forever else _term_fmt_left(left),
            "sec": sec_now}


def set_term_allow(allow, sec=None, forever=False, host="", persist=True):
    st = _term_apply(allow, sec, forever)
    _term_save_auth()
    term_log("终端授权 -> %s（%s）" % (
        "允许" if allow else "禁止",
        "手动关闭" if st["forever"] else _term_fmt_left(st["left"])), host)
    if persist:
        switch_remember("term", bool(allow),
                        lease=(0 if st["forever"] else st["left"]),
                        src=host)
    return st


def term_valid_session(name):
    return bool(TERM_SESSION_RE.match(name or ""))


def term_sessions():
    """列出我们自己的 tmux 会话（racecar-*）。"""
    tmux = shutil.which("tmux")
    if not tmux:
        return []
    try:
        r = subprocess.run(
            [tmux, "list-sessions", "-F",
             "#{session_name}\t#{session_attached}\t#{session_created}"
             "\t#{session_activity}\t#{pane_current_command}"],
            timeout=3, capture_output=True, text=True)
    except (OSError, subprocess.SubprocessError):
        return []
    if r.returncode != 0:
        return []
    out = []
    for line in (r.stdout or "").splitlines():
        parts = line.split("\t")
        if not parts or not term_valid_session(parts[0]):
            continue
        attached = 0
        created = 0
        activity = 0
        if len(parts) > 1:
            try:
                attached = int(parts[1])
            except ValueError:
                attached = 0
        if len(parts) > 2:
            try:
                created = int(parts[2])
            except ValueError:
                created = 0
        if len(parts) > 3:
            try:
                activity = int(parts[3])
            except ValueError:
                activity = 0
        out.append({"name": parts[0], "attached": attached,
                    "created": created, "activity": activity,
                    "current": (parts[4].strip() if len(parts) > 4 else "")})
    out.sort(key=lambda x: (x["created"] or 0, x["name"]))
    return out


def _qc_clean(obj):
    groups = []
    for g in (obj.get("groups") or [])[:12]:
        if not isinstance(g, dict):
            continue
        name = str(g.get("name") or "常用")[:30]
        items = []
        for it in (g.get("items") or [])[:40]:
            if not isinstance(it, dict):
                continue
            cmd = str(it.get("cmd") or "").strip()
            if not cmd:
                continue
            items.append({
                "label": str(it.get("label") or cmd)[:40],
                "cmd": cmd[:2000],
                "danger": bool(it.get("danger")),
                "desc": str(it.get("desc") or "")[:120],
            })
        if items:
            groups.append({"name": name, "items": items})
    return {"groups": groups}


def load_quickcmds():
    here = os.path.dirname(os.path.abspath(__file__))
    for path in (TERM_QUICK_FILE, os.path.join(here, "term_quickcmds.json")):
        try:
            with open(path, "r", encoding="utf-8") as fh:
                return _qc_clean(json.load(fh))
        except (OSError, ValueError):
            continue
    return _qc_clean(DEFAULT_QUICKCMDS)


def qc_is_danger(cmd):
    try:
        for group in load_quickcmds()["groups"]:
            for item in group["items"]:
                if item["cmd"] == cmd and item["danger"]:
                    return True
    except Exception:  # noqa: BLE001
        pass
    return False


def save_quickcmds(obj):
    clean = _qc_clean(obj if isinstance(obj, dict) else {})
    if not clean["groups"]:
        raise ValueError("至少要有一组命令")
    os.makedirs(VIZ_DIR, exist_ok=True)
    tmp = TERM_QUICK_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(clean, fh, ensure_ascii=False, indent=2)
    os.replace(tmp, TERM_QUICK_FILE)
    return clean


def ws_accept_key(key):
    return base64.b64encode(
        hashlib.sha1(key.encode("ascii", "ignore") + _WS_GUID).digest()
    ).decode("ascii")


def ws_frame(opcode, payload=b""):
    """服务端 -> 客户端（不掩码）。"""
    if isinstance(payload, str):
        payload = payload.encode("utf-8")
    n = len(payload)
    if n < 126:
        head = struct.pack("!BB", 0x80 | opcode, n)
    elif n < 65536:
        head = struct.pack("!BBH", 0x80 | opcode, 126, n)
    else:
        head = struct.pack("!BBQ", 0x80 | opcode, 127, n)
    return head + payload


def ws_parse_frames(buf):
    """从 bytearray 里取出完整的帧；不完整的留在 buf 里。
    返回 [(fin, opcode, payload), ...]。"""
    out = []
    while len(buf) >= 2:
        b1, b2 = buf[0], buf[1]
        ln = b2 & 0x7F
        off = 2
        if ln == 126:
            if len(buf) < 4:
                break
            ln = struct.unpack_from("!H", buf, 2)[0]
            off = 4
        elif ln == 127:
            if len(buf) < 10:
                break
            ln = struct.unpack_from("!Q", buf, 2)[0]
            off = 10
        if ln > (1 << 20):
            raise ValueError("WebSocket 帧太大（>1MB）")
        masked = bool(b2 & 0x80)
        need = off + (4 if masked else 0) + ln
        if len(buf) < need:
            break
        mask = bytes(buf[off:off + 4]) if masked else b""
        start = off + (4 if masked else 0)
        payload = bytes(buf[start:start + ln])
        del buf[:need]
        if masked:
            payload = bytes(c ^ mask[i & 3] for i, c in enumerate(payload))
        out.append((bool(b1 & 0x80), b1 & 0x0F, payload))
    return out


def term_kill_session(name=TERM_SESSION):
    if not term_valid_session(name):
        return False, "会话名不合法"
    tmux = shutil.which("tmux")
    if not tmux:
        return False, "没有 tmux"
    try:
        r = subprocess.run([tmux, "kill-session", "-t", name], timeout=5,
                           stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    except (OSError, subprocess.SubprocessError) as exc:
        return False, "结束会话失败：%s" % exc
    if r.returncode == 0:
        return True, "已结束会话 %s" % name
    return False, "没有这个会话（可能已经退出）"


def term_boot_script(cwd):
    return ("source /opt/ros/humble/setup.bash 2>/dev/null; "
            "source '%s/install/setup.bash' 2>/dev/null; exec bash -l" % cwd)


def term_style_session(tmux, name, retries=1):
    """只改这个会话的状态栏，不动用户自己的 tmux 全局配置。"""
    opts = (
        ("status-style", "bg=#1f2937 fg=#9aa4b2"),
        ("status-left", " #[bold]#S | "),
        ("status-left-length", "30"),
        ("status-right", " %H:%M "),
    )
    for _ in range(max(1, retries)):
        try:
            rc = 0
            for opt, val in opts:
                r = subprocess.run(
                    [tmux, "set-option", "-t", name, opt, val],
                    timeout=2, stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL)
                rc |= (r.returncode != 0)
            if rc == 0:
                return True
        except (OSError, subprocess.SubprocessError):
            pass
        time.sleep(0.1)
    return False


def term_new_session(cols=120, rows=32):
    """新建一个全新的 tmux 会话（不复用同名旧会话），返回 (name, msg)。"""
    tmux = shutil.which("tmux")
    if not tmux:
        return None, "没有 tmux，无法新建后台会话"
    try:
        cols = max(20, min(int(cols or 120), 400))
        rows = max(6, min(int(rows or 32), 200))
    except (TypeError, ValueError):
        cols, rows = 120, 32
    used = {s["name"] for s in term_sessions()}
    if len(used) >= TERM_MAX_SESSIONS:
        return None, "会话已有 %d 个（上限 %d），先在「会话管理」里结束不用的" % (
            len(used), TERM_MAX_SESSIONS)
    cwd = CONFIG.get("workspace") or os.path.expanduser("~")
    boot = term_boot_script(cwd)
    candidates = ["racecar-web"] + ["racecar-%d" % i for i in range(2, 100)]
    for name in candidates:
        if name in used:
            continue
        try:
            r = subprocess.run(
                [tmux, "-u", "new-session", "-d", "-s", name,
                 "-c", cwd, "-x", str(cols), "-y", str(rows),
                 "bash", "-lc", boot],
                timeout=5, stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE, text=True)
        except (OSError, subprocess.SubprocessError) as exc:
            return None, "新建会话失败：%s" % exc
        if r.returncode == 0:
            used.add(name)
            term_style_session(tmux, name)
            return name, "已新建会话 %s" % name
        # 可能刚好被别的浏览器抢先建了同名会话，换下一个名字再试
        used.add(name)
    return None, "新建会话失败：没有可用名字"


class TermSession:
    """一个 WebSocket 连接对应一个 PTY；tmux 让会话在刷新后还在。"""

    def __init__(self, name, cols=120, rows=32):
        if not _PTY_OK:
            raise RuntimeError("当前系统不支持 PTY")
        self.name = name
        self.closed = False
        self.lock = threading.Lock()
        self.cols = max(20, min(int(cols or 120), 400))
        self.rows = max(6, min(int(rows or 32), 200))
        self.master, slave = pty.openpty()
        self._set_size(slave, self.cols, self.rows)

        cwd = CONFIG.get("workspace") or os.path.expanduser("~")
        env = os.environ.copy()
        env["TERM"] = "xterm-256color"
        env["COLORTERM"] = "truecolor"
        env.setdefault("LANG", "C.UTF-8")
        self.tmux = bool(shutil.which("tmux"))
        if self.tmux:
            boot = term_boot_script(cwd)
            cmd = [shutil.which("tmux"), "-u", "new-session", "-A",
                   "-s", name, "-c", cwd,
                   "-x", str(self.cols), "-y", str(self.rows),
                   "bash", "-lc", boot]
        else:
            cmd = ["bash", "-l"]
        self.proc = subprocess.Popen(
            cmd, stdin=slave, stdout=slave, stderr=slave,
            start_new_session=True, cwd=cwd, env=env, close_fds=True)
        os.close(slave)
        if self.tmux:
            # 刚 Popen 时 tmux server 可能还没起来，失败就重试几次。
            term_style_session(shutil.which("tmux"), name, retries=12)

    @staticmethod
    def _set_size(fd, cols, rows):
        try:
            fcntl.ioctl(fd, termios.TIOCSWINSZ,
                        struct.pack("HHHH", rows, cols, 0, 0))
        except OSError:
            pass

    def read(self):
        return os.read(self.master, 65536)

    def write(self, data):
        if self.closed or not data:
            return
        with self.lock:
            try:
                os.write(self.master, data)
            except OSError:
                pass

    def resize(self, cols, rows):
        self.cols = max(20, min(int(cols or 120), 400))
        self.rows = max(6, min(int(rows or 32), 200))
        self._set_size(self.master, self.cols, self.rows)
        # Popen 是用 start_new_session 起的，没有控制终端，
        # 内核不会因为 winsize 变化自动发 SIGWINCH；手动通知 tmux/bash。
        try:
            os.killpg(os.getpgid(self.proc.pid), signal.SIGWINCH)
        except OSError:
            pass

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            os.close(self.master)
        except OSError:
            pass
        if self.tmux:
            # 只结束 tmux 客户端（detach）；tmux 里的进程继续跑
            try:
                self.proc.terminate()
                self.proc.wait(timeout=2)
            except (OSError, subprocess.TimeoutExpired):
                try:
                    self.proc.kill()
                except OSError:
                    pass
        else:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGTERM)
                time.sleep(0.3)
                os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
            except OSError:
                pass


# ---------------------------------------------------------------------------
# 传感器自愈：USB 重新枚举后，IMU 节点常常在 /dev/imu 出现前就退出了，
# 结果 Cartographer 一直等 IMU（日志刷 "Queue waiting for data: (0, imu)"），
# 地图永远出不来。这里做个小看门狗，自动把 IMU 节点拉起来。
# ---------------------------------------------------------------------------
SENSOR_PROCS = {}
PERCEPTION = None      # RoadPerception 实例（main() 里创建）
CAMERA = None          # CameraStream 实例（main() 里创建，供比赛流程让出摄像头）


# ---------------------------------------------------------------------------
# 比赛模式
#   一键按顺序拉起比赛用到的节点（只启动 + 等就绪，绝不碰底盘），
#   并在发车后锁死网页遥控——规则里"发车后手动遥控/切换程序"每次加罚 100s。
# ---------------------------------------------------------------------------
RACE = {
    "mode": False,        # 比赛模式：锁遥控
    "running": False,     # 流程是否在跑
    "task": None,
    "step": 0,
    "stop": False,
    "started_at": 0.0,
    "log": deque(maxlen=300),
}

# ---------------------------------------------------------------------------
# 摄像头「模拟识别」：遥控页按一下，所有设备的摄像头页叠加对应 HUD。
#   纯展示状态，不写 ROS、不碰真实感知；红灯/绿灯手动互斥，斑马线 5 秒自动过期。
#   kind: red / green / zebra / clear
# ---------------------------------------------------------------------------
SIM = {
    "light": None,          # None | red | green
    "zebra_until": 0.0,     # 礼让行人到期时间（time.time()）
    "point": None,          # 1..6：摄像头页叠加「路径点 N」，纯展示
    "seq": 0,
    "flash_seq": 0,         # 摄像头页按空格 → 遥控页三按钮闪两下
    "flash_at": 0.0,
    "src": None,
    "lock": threading.Lock(),
}
SIM_ZEBRA_SEC = 5.0


def sim_stage(kind, n=None, src=None, hold=False):
    """全屏演示用：把状态设成“只有这一个”，不做 toggle。kind: red/green/zebra/point/clear。"""
    kind = (kind or "").strip().lower()
    if kind not in ("red", "green", "zebra", "point", "clear"):
        return None
    now = time.time()
    with SIM["lock"]:
        SIM["light"] = None
        SIM["zebra_until"] = 0.0
        SIM["point"] = None
        if kind in ("red", "green"):
            SIM["light"] = kind
        elif kind == "zebra":
            # 全屏序列里的斑马线一直保持到下一次点击；普通按钮仍是 5 秒
            SIM["zebra_until"] = now + (3600.0 if hold else SIM_ZEBRA_SEC)
        elif kind == "point":
            try:
                num = int(n or 0)
            except (TypeError, ValueError):
                num = 0
            if num not in (1, 2, 3, 4, 5, 6):
                return None
            SIM["point"] = num
        SIM["seq"] += 1
        SIM["src"] = src
    st = sim_state()
    print("[sim] stage %s%s -> light=%s point=%s zebra=%s"
          % (kind, (" %s" % n if kind == "point" else ""),
             st.get("light"), st.get("point"), st.get("zebra")), flush=True)
    return st


# ---------------------------------------------------------------------------
# 路径点 1-6：遥控页隐藏按钮，按一下把「当前位置」记到对应槽位。
#   纯记录，不控车；落在 <workspace>/path_points.json，Web 重启不丢。
# ---------------------------------------------------------------------------
PATH_POINTS = {
    "items": {},
    "saved_at": 0.0,
    "path": None,
    "loaded": False,
    "lock": threading.Lock(),
}


def _path_points_file():
    ws = CONFIG.get("workspace") or os.path.expanduser("~/racecar")
    return os.path.join(ws, "path_points.json")


def _path_points_load():
    path = _path_points_file()
    with PATH_POINTS["lock"]:
        if PATH_POINTS["loaded"] and PATH_POINTS["path"] == path:
            return
        items = {}
        saved_at = 0.0
        try:
            with open(path, "r", encoding="utf-8") as fh:
                doc = json.load(fh)
            if isinstance(doc, dict):
                try:
                    saved_at = float(doc.get("saved_at") or 0.0)
                except (TypeError, ValueError):
                    saved_at = 0.0
                raw = doc.get("points") if isinstance(doc.get("points"), dict) else {}
                for k, v in raw.items():
                    k = str(k)
                    if k not in ("1", "2", "3", "4", "5", "6") or not isinstance(v, dict):
                        continue
                    try:
                        items[k] = {
                            "x": round(float(v["x"]), 4),
                            "y": round(float(v["y"]), 4),
                            "yaw": round(float(v.get("yaw") or 0.0), 5),
                            "yaw_deg": round(float(v.get("yaw_deg") or 0.0), 2),
                            "t": float(v.get("t") or 0.0),
                        }
                    except (KeyError, TypeError, ValueError):
                        continue
        except FileNotFoundError:
            pass
        except Exception as exc:  # noqa: BLE001
            print("[points] 读取 %s 失败：%s" % (path, exc), flush=True)
        PATH_POINTS["items"] = items
        PATH_POINTS["saved_at"] = saved_at
        PATH_POINTS["path"] = path
        PATH_POINTS["loaded"] = True


def _path_points_save_locked():
    path = _path_points_file()
    doc = {"version": 1, "saved_at": PATH_POINTS["saved_at"],
           "points": PATH_POINTS["items"]}
    try:
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(doc, fh, ensure_ascii=False, indent=2, sort_keys=True)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
    except OSError as exc:
        print("[points] 保存 %s 失败：%s" % (path, exc), flush=True)


def points_state():
    _path_points_load()
    with PATH_POINTS["lock"]:
        return {"ok": True,
                "points": {k: dict(v) for k, v in PATH_POINTS["items"].items()},
                "saved_at": PATH_POINTS["saved_at"]}


def current_point_pose(bridge_obj=None):
    """优先 TF 的 map→base_footprint，其次自带定位的 /tmp/loc_status.json。"""
    b = bridge_obj if bridge_obj is not None else BRIDGE
    if b is not None and getattr(b, "available", False):
        try:
            p = b.lookup_2d("map", "base_footprint")
            if p and len(p) >= 3:
                x, y, yaw = float(p[0]), float(p[1]), float(p[2])
                if all(math.isfinite(v) for v in (x, y, yaw)):
                    return x, y, yaw
        except Exception:  # noqa: BLE001
            pass
    ls = read_loc_status()
    try:
        if ls.get("x") is not None and not ls.get("stale"):
            return float(ls["x"]), float(ls["y"]), float(ls.get("yaw") or 0.0)
    except (TypeError, ValueError):
        pass
    return None


def mark_path_point(n, bridge_obj=None):
    pose = current_point_pose(bridge_obj)
    if pose is None:
        return None
    x, y, yaw = pose
    _path_points_load()
    with PATH_POINTS["lock"]:
        item = {"x": round(x, 4), "y": round(y, 4),
                "yaw": round(yaw, 5),
                "yaw_deg": round(math.degrees(yaw), 2),
                "t": round(time.time(), 1)}
        PATH_POINTS["items"][str(n)] = item
        PATH_POINTS["saved_at"] = time.time()
        _path_points_save_locked()
        points = {k: dict(v) for k, v in PATH_POINTS["items"].items()}
    print("[points] 标记 %s -> (%.3f, %.3f, %.1f°)"
          % (n, x, y, math.degrees(yaw)), flush=True)
    return {"ok": True, "n": int(n), "point": item, "points": points,
            "saved_at": PATH_POINTS["saved_at"]}


def clear_path_points(n=None):
    _path_points_load()
    with PATH_POINTS["lock"]:
        if n is None:
            PATH_POINTS["items"].clear()
        else:
            PATH_POINTS["items"].pop(str(n), None)
        PATH_POINTS["saved_at"] = time.time()
        _path_points_save_locked()
        points = {k: dict(v) for k, v in PATH_POINTS["items"].items()}
    return {"ok": True, "points": points, "saved_at": PATH_POINTS["saved_at"]}


def sim_state():
    now = time.time()
    with SIM["lock"]:
        left = max(0.0, float(SIM["zebra_until"]) - now)
        if SIM["zebra_until"] and left <= 0:
            SIM["zebra_until"] = 0.0
        return {
            "ok": True,
            "light": SIM["light"],
            "kind": ("zebra" if left > 0 else SIM["light"]),
            "point": SIM["point"],
            "zebra": left > 0,
            "zebra_left": round(left, 2),
            "zebra_sec": SIM_ZEBRA_SEC,
            "seq": SIM["seq"],
            "flash_seq": SIM["flash_seq"],
            "flash_at": SIM["flash_at"],
            "flash_age": (round(now - SIM["flash_at"], 2)
                          if SIM["flash_at"] else None),
        }


def sim_apply(kind, src=None, n=None):
    """切换模拟识别状态；返回最新状态。未知 kind 返回 None。"""
    kind = (kind or "").strip().lower()
    if kind not in ("red", "green", "zebra", "clear", "flash", "point"):
        return None
    now = time.time()
    with SIM["lock"]:
        if kind in ("red", "green"):
            # 手动切灯会取消正在倒计时的斑马线，避免两个效果叠在一起
            SIM["zebra_until"] = 0.0
            # 同一盏灯再点一次 = 取消；换另一盏 = 直接替换
            SIM["light"] = None if SIM["light"] == kind else kind
        elif kind == "zebra":
            # 临时覆盖红/绿灯，5 秒后自动恢复原来的灯
            SIM["zebra_until"] = now + SIM_ZEBRA_SEC
        elif kind == "point":
            # 纯展示：同一编号再按一次取消，按别的编号直接切换
            try:
                num = int(n or 0)
            except (TypeError, ValueError):
                num = 0
            SIM["point"] = None if (num == 0 or SIM["point"] == num) else num
        elif kind == "flash":
            # 只发一个“闪一下”事件，不改灯/斑马线状态
            SIM["flash_seq"] += 1
            SIM["flash_at"] = now
        else:
            SIM["light"] = None
            SIM["zebra_until"] = 0.0
            SIM["point"] = None
        SIM["seq"] += 1
        SIM["src"] = src
    st = sim_state()
    print("[sim] %s -> light=%s point=%s zebra=%s"
          % (kind, st.get("light"), st.get("point"), st.get("zebra")), flush=True)
    return st

# 服务端最近一次收到的遥控指令（排查"点了没反应"用：能立刻看出到底有没有发到服务端）
LAST_TELEOP = {"t": 0.0, "lin": None, "ang": None, "src": None, "kind": None}
TELEOP_LOG = deque(maxlen=40)      # 最近若干条遥控记录（带时间，方便看序列）
GUARD_LOG = deque(maxlen=200)      # 最近若干次"前方避障"采样（看雷达有没有看到你放的东西）
GUARD_EVENTS = deque(maxlen=80)    # 避障"拦下 / 放行"的状态变化事件（带当时的前方距离和点数）
DRIFT_SAMPLES = deque(maxlen=40)   # 直行自测样本：每次"手动直行一趟"记一条（微调值 → 偏航速率）

# ---------------------------------------------------------------------------
# 远程动作闸门 + 提醒弹窗（2026-10-15 撞墙/顶箱事故后加）
#   1) REMOTE_LOCK：凡是"会让车动"的指令，如果来自本机 127.0.0.1（也就是 ssh 进来
#      的助手），默认**一律拒绝**。必须在「设置 → 安全」打开「允许远程动作」才放行，而且：
#        · 只有非本机客户端（人在浏览器上）能点这个开关 —— 助手自己点不了；
#        · N 秒后自动失效，不会一直开着。
#   2) NOTICE：助手可以发一条"提醒"，网页会弹窗 + 响一声，用来叫醒人。
# ---------------------------------------------------------------------------
REMOTE_LOCK = {"allow": False, "until": 0.0, "sec": 300.0, "forever": False,
               "lock": threading.Lock()}
NOTICE = {"id": 0, "t": 0.0, "msg": "", "level": "info", "acked": True,
          "lock": threading.Lock()}


def remote_allowed():
    with REMOTE_LOCK["lock"]:
        return (bool(REMOTE_LOCK["allow"])
                and (bool(REMOTE_LOCK["forever"])
                     or time.time() < REMOTE_LOCK["until"]))


def remote_state():
    with REMOTE_LOCK["lock"]:
        forever = bool(REMOTE_LOCK["forever"])
        left = (0.0 if forever else
                (max(0.0, REMOTE_LOCK["until"] - time.time())
                 if REMOTE_LOCK["allow"] else 0.0))
        return {"allow": bool(REMOTE_LOCK["allow"]) and (forever or left > 0),
                "left": round(left, 1), "sec": REMOTE_LOCK["sec"],
                "forever": forever}


def _remote_apply(allow, sec=None, forever=False):
    """只改 live 状态，不落盘（落盘由 set_remote / SwitchStore 负责）。"""
    now = time.time()
    with REMOTE_LOCK["lock"]:
        if sec is not None:
            try:
                REMOTE_LOCK["sec"] = max(60.0, min(7200.0, float(sec)))
            except (TypeError, ValueError):
                pass
        REMOTE_LOCK["allow"] = bool(allow)
        REMOTE_LOCK["forever"] = bool(
            allow and (forever or (sec is not None and float(sec) <= 0)))
        if not allow:
            REMOTE_LOCK["until"] = 0.0
        elif REMOTE_LOCK["forever"]:
            REMOTE_LOCK["until"] = 0.0
        else:
            REMOTE_LOCK["until"] = now + REMOTE_LOCK["sec"]
    return remote_state()


def set_remote(allow, sec=None, forever=False, persist=True, src=None):
    st = _remote_apply(allow, sec, forever)
    left = max(0.0, REMOTE_LOCK["until"] - time.time()) if st["allow"] else 0.0
    print(f"[remote] 远程动作 -> {'允许' if allow else '禁止'}"
          f"（{'直到手动' if st['forever'] else '%.0fs' % left}）",
          flush=True)
    if persist:
        switch_remember("remote", bool(allow),
                        lease=(0 if st["forever"] else left),
                        src=src)
    return st


# ---------------------------------------------------------------------------
# 可视化（2026-10-24 加）
#   · RViz2 转发：Xvfb + rviz2 + x11vnc/noVNC，车端脚本 viz_rviz.sh
#   · Foxglove 桥（8765）：默认只读（client_topic_whitelist=[]）
#   · rosbridge（9090）：无法限制发布，必须先授权
#   「浏览器发布」和「允许远程动作」同一套路：只有浏览器能开、N 秒后自动失效；
#   到期后看门狗停掉 rosbridge，并把 foxglove 重启为只读。
# ---------------------------------------------------------------------------
VIZ_UNTIL_FILE = os.path.join(VIZ_DIR, "publish_until")
VIZ = {"sec": 600.0, "forever": False, "lock": threading.Lock()}


def _viz_read_until():
    try:
        with open(VIZ_UNTIL_FILE, "r", encoding="utf-8") as fh:
            return float((fh.read() or "0").strip())
    except (OSError, ValueError):
        return 0.0


def _viz_write_until(until):
    try:
        os.makedirs(VIZ_DIR, exist_ok=True)
        with open(VIZ_UNTIL_FILE, "w", encoding="utf-8") as fh:
            fh.write("%.0f\n" % until)
    except OSError as exc:
        print(f"[viz] 写发布授权文件失败：{exc}", flush=True)


def viz_publish_state():
    with VIZ["lock"]:
        until = _viz_read_until()
        forever = until < 0
        left = 0.0 if forever else max(0.0, until - time.time())
        return {"allow": forever or left > 0, "left": round(left, 1),
                "sec": VIZ["sec"], "forever": forever}


def viz_publish_allowed():
    return viz_publish_state()["allow"]


def _viz_apply(allow, sec=None, forever=False):
    """只改 live/文件状态，不落盘到统一开关表。"""
    with VIZ["lock"]:
        if sec is not None:
            try:
                VIZ["sec"] = max(30.0, min(1800.0, float(sec)))
            except (TypeError, ValueError):
                pass
        VIZ["forever"] = bool(
            allow and (forever or (sec is not None and float(sec) <= 0)))
        if not allow:
            until = 0.0
        elif VIZ["forever"]:
            until = -1.0
        else:
            until = time.time() + VIZ["sec"]
        _viz_write_until(until)
        left = 0.0 if until < 0 else max(0.0, until - time.time())
        print(f"[viz] 浏览器发布 -> {'允许' if allow else '禁止'}"
              f"（{'直到手动' if until < 0 else '%.0fs' % left}）", flush=True)
        return {"allow": bool(allow) and (until < 0 or left > 0),
                "left": round(left, 1), "sec": VIZ["sec"],
                "forever": bool(until < 0)}


def set_viz_publish(allow, sec=None, forever=False, persist=True, src=None):
    st = _viz_apply(allow, sec, forever)
    if persist:
        switch_remember("viz", bool(allow),
                        lease=(0 if st["forever"] else st["left"]),
                        src=src)
    return st


def viz_kill_leftovers(key):
    """脚本退出后补一刀：启动/停止过程中抢跑的子进程（尤其 ros2 launch）可能活下来。
    返回杀掉的特征数，方便接口告诉用户“已清理残留”。"""
    pats = {
        "viz_rosbridge": ("rosbridge_websocket", "ros2 launch rosbridge_server"),
        "viz_foxglove": ("lib/foxglove_bridge/foxglove_bridge",),
        "viz_rviz": ("Xvfb :99", "rviz2 -d", "x11vnc -display :99"),
    }
    killed = 0
    for pat in pats.get(key, ()):
        try:
            r = subprocess.run(["pkill", "-f", pat], timeout=5,
                               stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL)
            time.sleep(0.2)
            # rosbridge 会忽略 SIGTERM，补 SIGKILL
            r2 = subprocess.run(["pkill", "-9", "-f", pat], timeout=5,
                                stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL)
            if r.returncode == 0 or r2.returncode == 0:
                killed += 1
        except (OSError, subprocess.SubprocessError):
            pass
    return killed


def viz_late_cleanup(key, seconds=25.0):
    """ros2 launch 很慢：停止时子节点可能还没起来，过几秒才 bind 端口。
    后台盯一段时间，只要没有重新启动就把残留清掉。"""
    def run():
        end = time.time() + seconds
        while time.time() < end:
            time.sleep(2.0)
            p = PROCESSES.get(key)
            if p and (p.running() or p.external_running()):
                return
            viz_kill_leftovers(key)
    threading.Thread(target=run, daemon=True).start()


def viz_watchdog(interval=2.0):
    """授权到期后收掉发布能力：停 rosbridge；foxglove 只在发布模式下重启为只读。"""
    last = None
    while True:
        time.sleep(interval)
        try:
            if viz_publish_allowed():
                last = True
                continue
            if last is False:
                continue
            last = False
            p = PROCESSES.get("viz_rosbridge")
            if p and (p.running() or p.external_running()
                      or proc_running("rosbridge_websocket")):
                if p.running():
                    p.stop()
                elif p.external_running():
                    p.stop_external()
                viz_kill_leftovers("viz_rosbridge")
                viz_late_cleanup("viz_rosbridge")
                print("[viz] 发布授权已过期，停止 rosbridge", flush=True)
            p = PROCESSES.get("viz_foxglove")
            if p and (p.running() or p.external_running()
                      or proc_running("lib/foxglove_bridge/foxglove_bridge")):
                mode = ""
                try:
                    with open(os.path.join(VIZ_DIR, "foxglove_mode"),
                              "r", encoding="utf-8") as fh:
                        mode = fh.read().strip()
                except OSError:
                    pass
                if mode == "publish":
                    if p.running():
                        p.stop()
                    else:
                        p.stop_external()
                    time.sleep(0.5)
                    ok, msg = p.start()
                    print(f"[viz] 发布授权已过期，foxglove 重启为只读：{msg}",
                          flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f"[viz] 看门狗异常：{exc}", flush=True)


def push_notice(msg, level="info"):
    with NOTICE["lock"]:
        NOTICE["id"] += 1
        NOTICE["t"] = time.time()
        NOTICE["msg"] = str(msg)[:400]
        NOTICE["level"] = level
        NOTICE["acked"] = False
        print(f"[notice] #{NOTICE['id']} {NOTICE['msg']}", flush=True)
        return {"id": NOTICE["id"]}


def notice_state():
    with NOTICE["lock"]:
        return {"id": NOTICE["id"], "msg": NOTICE["msg"],
                "level": NOTICE["level"], "acked": NOTICE["acked"],
                "age": (round(time.time() - NOTICE["t"], 1) if NOTICE["t"] else None)}


def ack_notice():
    with NOTICE["lock"]:
        NOTICE["acked"] = True
        return {"ok": True, "id": NOTICE["id"]}


GUI_BUSY_UNTIL = 0.0


def _systemctl():
    for p in ("/usr/bin/systemctl", "/bin/systemctl"):
        if os.path.exists(p):
            return p
    return "systemctl"


def gui_state():
    """桌面图形界面在不在跑。active=None 表示查不到（不能当成"关着"）。"""
    try:
        r = subprocess.run([_systemctl(), "is-active", "graphical.target"],
                           stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                           timeout=4)
        txt = (r.stdout or b"").decode("utf-8", "replace").strip()
    except (OSError, subprocess.SubprocessError):
        txt = ""
    return {"active": (txt == "active") if txt else None,
            "state": txt or None,
            "busy": time.time() < GUI_BUSY_UNTIL}


def set_gui(on):
    """开关桌面：isolate graphical.target / multi-user.target。

    需要免密 sudo 规则（/etc/sudoers.d/racecar-gui，只放行这两条 isolate），
    否则 -n 会直接报 "a password is required"，这里把提示原样带回去。
    """
    global GUI_BUSY_UNTIL
    target = "graphical.target" if on else "multi-user.target"
    GUI_BUSY_UNTIL = time.time() + 10.0
    try:
        r = subprocess.run(["sudo", "-n", _systemctl(), "isolate", target],
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           timeout=45)
    except subprocess.TimeoutExpired:
        return False, "切换超时（可能正在切换，几秒后刷新看状态）"
    except OSError as exc:
        return False, "调用 systemctl 失败：%s" % exc
    if r.returncode != 0:
        err = (r.stderr or b"").decode("utf-8", "replace").strip()
        low = err.lower()
        if "password" in low or "no tty" in low or "not allowed" in low:
            return False, ("没有免密权限：先在车上放 sudoers 规则"
                           "（map_anno/racecar_gui.sudoers）")
        return False, ("切换失败：" + err[:160]) if err else "切换失败"
    print("[gui] isolate %s ok" % target)
    return True, ("桌面已开启（会重新吃 CPU）" if on else "桌面已关闭，省出 CPU/内存")


def drift_fit():
    """按微调值分组聚合（同组的 Δ航向求和 / Δ时长求和，等效于"多趟合并成一大趟"），
    再对聚合点做线性拟合，返回让偏航速率=0 的微调值。

    为什么要合并：安全锁限制单趟 ≤1.5s，单趟只有零点几度，噪声占比大；
    同一个微调值开 3~5 趟，把角度和时间都加起来，信噪比就好很多。
    """
    if not DRIFT_SAMPLES:
        return None
    groups = {}
    for s in DRIFT_SAMPLES:
        key = round(s["trim"] * 2.0) / 2.0      # 按 0.5° 归并
        g = groups.setdefault(key, {"trim": key, "dyaw": 0.0, "dur": 0.0,
                                    "travel": 0.0, "n": 0, "pwm": []})
        g["dyaw"] += s.get("dyaw", 0.0)
        g["dur"] += s.get("dur", 0.0)
        g["travel"] += s.get("travel", 0.0) or 0.0
        g["n"] += 1
        g["pwm"].append(s.get("pwm", 0))
    pts = []
    for k, g in sorted(groups.items()):
        if g["dur"] > 0.4:
            pts.append({"trim": k, "rate": g["dyaw"] / g["dur"],
                        "per_m": (round(g["dyaw"] / g["travel"], 1)
                                  if g["travel"] > 0.2 else None),
                        "travel": round(g["travel"], 2),
                        "n": g["n"], "dur": round(g["dur"], 1),
                        "pwm": (round(sum(g["pwm"]) / len(g["pwm"]))
                                if g["pwm"] else None)})
    base = {"n": len(DRIFT_SAMPLES), "groups": pts}
    if len(pts) < 2:
        base["msg"] = ("还需要「另一个微调值」的样本：把滑条拖到别的值"
                       "（比如 +2°）再开几趟，一共两个值就能算")
        return base
    xs = [p["trim"] for p in pts]
    spread = max(xs) - min(xs)
    base["spread"] = round(spread, 2)
    if spread < 0.4:
        base["msg"] = "两组样本的微调值差 <0.4° —— 请把微调拉开一点（例如 0° 和 +2°）"
        return base
    n = len(pts)
    sx = sum(xs)
    sy = sum(p["rate"] for p in pts)
    sxx = sum(x * x for x in xs)
    sxy = sum(p["trim"] * p["rate"] for p in pts)
    den = n * sxx - sx * sx
    if abs(den) < 1e-9:
        return base
    s = (n * sxy - sx * sy) / den
    k0 = (sy - s * sx) / n
    base.update({"k0": round(k0, 2), "s": round(s, 3)})
    if abs(s) < 0.05:
        base["msg"] = ("微调几乎不影响偏航速率 —— 更像机械问题"
                       "（左右轮不对称/后轴不正），改舵机中位救不回来")
        return base
    max_deg = (MM.TRIM_MAX_PWM * 0.09) if MM is not None else 14.94
    raw_sug = -k0 / s
    if not math.isfinite(raw_sug):
        return base
    sug = round(max(-max_deg, min(max_deg, raw_sug)), 2)
    sug_pwm = (max(1334, min(1666, MM.trim_deg_to_pwm(sug)))
               if MM is not None else int(round(1500.0 - sug * 2000.0 / 180.0)))
    base["suggest"] = sug
    base["suggest_pwm"] = sug_pwm
    base["suggest_offset_pwm"] = sug_pwm - 1500
    return base


def note_teleop(lin, ang, src, kind):
    rec = {"t": time.time(), "lin": lin, "ang": ang, "src": src, "kind": kind}
    LAST_TELEOP.update(rec)
    TELEOP_LOG.append(rec)
    return rec

RACE_SEQS = {
    "1": {
        "label": "任务一 · 雷达避障",
        "note": "先建好地图（或加载赛方给的静态图）再一键拉起；nav.sh 自带底盘+雷达",
        "steps": [
            ("action", "nav", 20, "RF2O + Nav2，加载静态地图做定位（自带底盘/雷达/IMU）"),
            ("perc_pub", None, 3, "网页端开始发布 /road_perception（红绿灯/人行道）"),
            ("action", "go", None, 3, "按 out_test.csv 跑点位（含红灯停 + 人行道停 3s）"),
        ],
    },
    "2": {
        "label": "任务二 · 视觉导航",
        "note": "巡线为主；需提前录数据集训模型 + 现场调巡线阈值",
        "steps": [
            ("action", "car", 10, "底盘 + 雷达 + IMU"),
            ("camera_off", None, 2, "让出摄像头给巡线脚本（一个设备只能被一个程序打开）"),
            ("action", "line_follow", None, 3, "黄线巡线：2 圈 + 人行道停 3s + 避挡板"),
        ],
    },
    "3": {
        "label": "任务三 · 灵动越障",
        "note": "⚠ 5–10cm 台阶是硬件门槛，没爬上去直接判失败，未改装不建议报名",
        "steps": [
            ("action", "car", 10, "底盘 + 雷达 + IMU"),
            ("warn", None, 0, "先确认车能上台阶；巡线 + 环岛逆时针逻辑与任务二相同"),
            ("camera_off", None, 2, "让出摄像头给巡线脚本"),
            ("action", "line_follow", None, 3, "巡线两圈"),
        ],
    },
}


# 这些动作的 launch 里都"自带底盘"（racecar_driver + lslidar + imu + 静态 TF），
# 彼此之间、以及与 car 之间都互斥：同时开会出现两套驱动抢 /scan、/car_cmd_vel。
CHASSIS_ACTIONS = ("nav", "nav_one", "gmapping", "gmapping_rviz",
                   "cartographer", "cartographer_rviz", "explorer", "explorer_save")

# 用进程名反查"底盘/建图 是不是已经在跑"——重启网页服务后控制台会忘记自己起过什么，
# 只靠 PROCESSES 会误判成"没在跑"，于是又叠一套。
EXTERNAL_COMPONENTS = (
    ("底盘驱动", "racecar_driver_node"),
    ("雷达驱动", "lslidar_driver_node"),
    ("IMU 节点", "publisher_imu_node"),
    ("RF2O 里程计", "rf2o_laser_odometry"),
    ("Cartographer", "cartographer_node"),
    ("GMapping", "slam_gmapping"),
    ("底盘启动脚本", "car.sh"),
    ("建图启动脚本", "cartographer.sh"),
    ("GMapping 启动脚本", "gmapping.sh"),
    ("导航启动脚本", "nav.sh"),
    ("探索启动脚本", "explorer.sh"),
)


def external_components(snap=None):
    """回报"现在真的在跑的组件"（含控制台管不到的）。"""
    snap = proc_snapshot() if snap is None else snap
    return [{"label": label, "pattern": pat}
            for label, pat in EXTERNAL_COMPONENTS
            if any(pat in cmd for _, cmd in snap)]


def _busy(p):
    return p is not None and (p.running() or p.external_running())


def action_conflict(key):
    """返回阻止启动的原因；None 表示可以启动。"""
    if key in CHASSIS_ACTIONS:
        for other in CHASSIS_ACTIONS:
            if other == key:
                continue
            p = PROCESSES.get(other)
            if _busy(p):
                return (f"「{p.label}」正在运行。这些动作都自带底盘，同时开会有两套驱动抢 "
                        f"/scan 和 /car_cmd_vel，先停掉它再启动本动作。")
        p = PROCESSES.get("car")
        if _busy(p):
            return "「底盘+传感器 (car.sh)」正在运行，而本动作自带底盘，会重复。先停掉 car。"
    elif key == "car":
        for other in CHASSIS_ACTIONS:
            p = PROCESSES.get(other)
            if _busy(p):
                return f"「{p.label}」正在运行（它自带底盘）。先停掉它，再单独启动 car。"
    return None


# 清理重复进程：不看谁先起的，一律清掉，随后只启动一套
CLEAN_PATTERNS = (
    "cartographer", "slam_gmapping", "gmapping", "slam_toolbox",
    "racecar_driver_node", "lslidar_driver_node", "publisher_imu_node",
    "rf2o_laser_odometry",
    "Run_cartographer_mapping", "Run_car.launch", "Run_nav", "Run_explorer",
    "car.sh", "cartographer.sh", "gmapping.sh", "nav.sh", "explorer.sh",
)


def cleanup_duplicates(dry=False):
    me = os.getpid()
    killed = []
    try:
        entries = os.listdir("/proc")
    except OSError:
        return killed
    for entry in entries:
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == me:
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as fh:
                cmdline = fh.read().replace(b"\x00", b" ").decode("utf-8", "replace").strip()
        except OSError:
            continue
        if not cmdline or "racecar_web" in cmdline:
            continue
        if any(pat in cmdline for pat in CLEAN_PATTERNS):
            killed.append({"pid": pid, "cmd": cmdline[:140]})
            if not dry:
                try:
                    os.kill(pid, signal.SIGKILL)
                except OSError:
                    pass
    return killed


def race_log(msg):
    line = f"[{time.strftime('%H:%M:%S')}] {msg}"
    RACE["log"].append(line)
    print(f"[race] {msg}")


def race_set_mode(on):
    """比赛模式总入口：HTTP 接口和开关恢复都走这里。"""
    on = bool(on)
    RACE["mode"] = on
    race_log("比赛模式 " + ("开启（遥控已锁）" if on else "关闭（遥控恢复）"))
    if on:
        # 开比赛模式就不要再让脚本/录制继续动
        try:
            if REPLAY is not None and REPLAY.running():
                REPLAY.abort("比赛模式开启", takeover=False)
        except Exception:  # noqa: BLE001
            pass
        try:
            if REC is not None and REC.running:
                if BRIDGE is not None:
                    BRIDGE.stop_command()
                time.sleep(0.35)
                doc = REC.stop(time.monotonic())
                if doc and doc.get("blocks"):
                    save_recording_doc(doc)
                    REC.mark_saved(True, name=doc.get("name"))
                race_log("比赛模式开启：已停止并保存录制")
        except Exception as exc:  # noqa: BLE001
            race_log("比赛模式开启时停录制失败：%s" % exc)
    return on


def race_run(task, dry=False, vehicle=None):
    seq = RACE_SEQS.get(task)
    if not seq:
        race_log(f"未知任务 {task}")
        RACE["running"] = False
        return
    RACE.update({"running": True, "task": task, "step": 0,
                 "started_at": time.time()})
    race_log(f"开始{'（预演，不真的启动）' if dry else ''}：{seq['label']} —— {seq['note']}")
    steps = seq["steps"]
    try:
        for i, (kind, key, wait, desc) in enumerate(steps, start=1):
            if RACE["stop"]:
                break
            RACE["step"] = i
            race_log(f"步骤 {i}/{len(steps)}：{desc}")
            if dry and kind in ("action", "perc_pub", "camera_off", "camera_on"):
                race_log("  （预演）只记录，不真的动手")
            elif kind == "action":
                proc = PROCESSES.get(key)
                if proc is None:
                    race_log(f"  没有这个动作：{key}")
                elif proc.running():
                    race_log(f"  {key} 已在运行，跳过")
                else:
                    ok, msg = vehicle.launch(proc.start) if vehicle else proc.start()
                    race_log(f"  {key}：{msg}")
            elif kind == "perc_pub":
                if PERCEPTION is not None:
                    tp = PROCESSES.get("traffic")
                    if tp is not None and tp.running():
                        tp.stop()
                        race_log("  已停掉出厂的「红绿灯识别」，避免两路发布者")
                    PERCEPTION.set_publish(True)
                    race_log("  网页端开始发布 /road_perception")
                else:
                    race_log("  感知不可用，跳过")
            elif kind == "camera_off":
                if CAMERA is not None:
                    race_log(f"  摄像头让出：{CAMERA.pause()}")
            elif kind == "camera_on":
                if CAMERA is not None:
                    CAMERA.resume()
                    race_log("  摄像头已恢复")
            elif kind == "warn":
                race_log(f"  ⚠ {desc}")
            for _ in range(int(max(0, wait) * 10)):
                if RACE["stop"]:
                    break
                time.sleep(0.1)
    except Exception as exc:  # noqa: BLE001
        race_log(f"出错：{exc}")
    race_log("流程结束" + ("（被中止）" if RACE["stop"] else "，可以发车了"))
    RACE["running"] = False


def kill_tree(pid):
    """杀一个进程连同它的所有子进程（外部进程没有进程组信息时用）。"""
    pids = [pid]
    try:
        out = subprocess.run(["ps", "-o", "pid=", "--ppid", str(pid)],
                             capture_output=True, text=True, timeout=5).stdout
        for line in out.split():
            if line.strip().isdigit():
                pids.extend(kill_tree(int(line)))
    except Exception:  # noqa: BLE001
        pass
    for p in pids:
        try:
            os.kill(p, signal.SIGKILL)
        except OSError:
            pass
    return pids


_PROC_CACHE = {"t": 0.0, "snap": None}
_PROC_LOCK = threading.Lock()
_KV_CACHE = {}
_KV_LOCK = threading.Lock()


def cached(key, ttl, fn):
    """很短的缓存：UI 每 2 秒问一次状态，没必要每次都把 /proc 和 DDS 图查一遍。"""
    now = time.time()
    with _KV_LOCK:
        hit = _KV_CACHE.get(key)
        if hit and now - hit[0] < ttl:
            return hit[1]
    val = fn()
    with _KV_LOCK:
        _KV_CACHE[key] = (time.time(), val)
    return val


def proc_snapshot(ttl=3.0):
    """一次扫完 /proc，缓存 1.5 秒。
    （之前每个状态请求要扫十几遍 /proc，一次 /api/status 要 6.5 秒，UI 直接卡死。）
    锁必须盖住整个扫描：否则并发来的 /api/status 会各自把 /proc 扫一遍，
    几十个线程一起抢 GIL（每个 open/read 都要放/抢一次），/api/status 会被拖到超时。
    现在同一时刻只有一个线程在扫，其余在锁上排队，扫完就能命中刚写的缓存。"""
    now = time.time()
    if _PROC_CACHE["snap"] is not None and now - _PROC_CACHE["t"] < ttl:
        return _PROC_CACHE["snap"]
    with _PROC_LOCK:
        now = time.time()
        if _PROC_CACHE["snap"] is not None and now - _PROC_CACHE["t"] < ttl:
            return _PROC_CACHE["snap"]
        me = os.getpid()
        snap = []
        try:
            entries = os.listdir("/proc")
        except OSError:
            entries = []
        for entry in entries:
            if not entry.isdigit() or int(entry) == me:
                continue
            try:
                with open(f"/proc/{entry}/cmdline", "rb") as fh:
                    cmd = fh.read().replace(b"\x00", b" ").decode("utf-8", "replace")
            except OSError:
                continue
            if cmd and "racecar_web" not in cmd:
                snap.append((int(entry), cmd))
        snap = tuple(snap)
        _PROC_CACHE["t"] = time.time()
        _PROC_CACHE["snap"] = snap
        return snap


def count_proc(pattern, snap=None):
    snap = proc_snapshot() if snap is None else snap
    return sum(1 for _, cmd in snap if pattern in cmd)


def proc_running(pattern, snap=None):
    return count_proc(pattern, snap) > 0


# ---------------------------------------------------------------------------
# 系统负载（只读 /proc；车上是 Linux，PC 上自动降级为 unsupported）
# ---------------------------------------------------------------------------
_SYS_OK = os.path.exists("/proc/stat") and hasattr(os, "statvfs")
_SYS_LOCK = threading.Lock()
_SYS_CPU = {"t": 0.0, "snap": None}     # 上一次 /proc/stat 快照（算 CPU% 用）
_TOP_LOCK = threading.Lock()
_TOP_CACHE = {"t": 0.0, "key": None, "data": None}
_USER_CACHE = {}
_SECRET_RE = re.compile(r"(?i)(-pw|--password|--pass|password=)(\s*)(\S+)")
_DISK_SKIP = {
    "proc", "sysfs", "devtmpfs", "devpts", "tmpfs", "ramfs", "cgroup", "cgroup2",
    "securityfs", "debugfs", "tracefs", "pstore", "bpf", "configfs", "fusectl",
    "hugetlbfs", "mqueue", "autofs", "nsfs", "rpc_pipefs", "squashfs", "binfmt_misc",
    "9p", "virtiofs",
}


def _read_text(path, default=""):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            return fh.read()
    except OSError:
        return default


def _read_cpu_times():
    """返回 (总 CPU, [每核])，单位 jiffies。"""
    agg, cores = None, []
    for line in _read_text("/proc/stat").splitlines():
        if not line.startswith("cpu"):
            continue
        parts = line.split()
        if len(parts) < 5:
            continue
        try:
            vals = [int(x) for x in parts[1:9]]
        except ValueError:
            continue
        idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
        item = {"total": sum(vals), "idle": idle}
        if parts[0] == "cpu":
            agg = item
        else:
            cores.append(item)
    return agg, cores


def _cpu_delta(prev, cur):
    if not prev or not cur:
        return None
    dt = cur["total"] - prev["total"]
    if dt <= 0:
        return None
    return round(max(0.0, min(100.0, (dt - (cur["idle"] - prev["idle"])) * 100.0 / dt)), 1)


def _sys_cpu_snapshot():
    """CPU% 要两次采样：3s 轮询直接用上次快照；页面刚打开（隔太久）补 0.2s。"""
    with _SYS_LOCK:
        now = time.time()
        cur = _read_cpu_times()
        prev, prev_t = _SYS_CPU.get("snap"), _SYS_CPU.get("t", 0.0)
        if prev is None or not (0.15 <= now - prev_t <= 10.0):
            time.sleep(0.2)
            prev = cur
            cur = _read_cpu_times()
            now = time.time()
        _SYS_CPU["snap"], _SYS_CPU["t"] = cur, now
        agg = _cpu_delta(prev[0], cur[0])
        cores = [_cpu_delta(a, b) for a, b in zip(prev[1], cur[1])]
        return agg, [c if c is not None else 0.0 for c in cores]


def _mem_info():
    kv = {}
    for line in _read_text("/proc/meminfo").splitlines():
        key, _, rest = line.partition(":")
        val = rest.strip().split()
        if val:
            try:
                kv[key] = int(val[0])
            except ValueError:
                pass
    total = kv.get("MemTotal", 0)
    avail = kv.get("MemAvailable", kv.get("MemFree", 0))
    used = max(0, total - avail)
    swap_total = kv.get("SwapTotal", 0)
    swap_free = kv.get("SwapFree", 0)

    def mb(kb):
        return round(kb / 1024.0, 0)

    return {
        "total_mb": mb(total), "used_mb": mb(used), "avail_mb": mb(avail),
        "free_mb": mb(kv.get("MemFree", 0)),
        "cache_mb": mb(kv.get("Cached", 0) + kv.get("SReclaimable", 0)),
        "buffers_mb": mb(kv.get("Buffers", 0)),
        "swap_total_mb": mb(swap_total), "swap_used_mb": mb(swap_total - swap_free),
        "pct": round(used * 100.0 / total, 1) if total else 0.0,
    }


def _unescape_mount(s):
    for raw, ch in (("\\040", " "), ("\\011", "\t"), ("\\012", "\n"), ("\\134", "\\")):
        s = s.replace(raw, ch)
    return s


def _disk_info():
    out, seen = [], set()
    for line in _read_text("/proc/mounts").splitlines():
        parts = line.split()
        if len(parts) < 3:
            continue
        mnt, fstype = _unescape_mount(parts[1]), parts[2]
        skip = (fstype in _DISK_SKIP or fstype.startswith("fuse.")
                or (fstype == "overlay" and mnt != "/")
                or not os.path.isdir(mnt))
        if skip:
            continue
        try:
            st = os.statvfs(mnt)
        except OSError:
            continue
        if st.f_blocks <= 0 or (st.f_frsize or st.f_bsize or 0) * st.f_blocks < 67108864:
            continue        # 小于 64MB 的多半是 snap/挂载镜像，不是给人看的存储
        key = getattr(st, "f_fsid", None) or (st.f_blocks, st.f_files, mnt)
        if key in seen:
            continue
        seen.add(key)
        frs = st.f_frsize or st.f_bsize or 4096
        used = (st.f_blocks - st.f_bfree) * frs
        avail = st.f_bavail * frs
        total = used + avail
        inode_pct = None
        if 0 < st.f_files < (1 << 40):
            inode_pct = round(min(100.0, max(0.0,
                (st.f_files - st.f_ffree) * 100.0 / st.f_files)), 1)
        out.append({
            "mount": mnt, "fs": fstype,
            "total_gb": round(total / 1073741824.0, 1),
            "used_gb": round(used / 1073741824.0, 1),
            "free_gb": round(avail / 1073741824.0, 1),
            "pct": round(used * 100.0 / total, 1) if total else 0.0,
            "inode_pct": inode_pct,
        })
    out.sort(key=lambda d: (d["mount"] != "/", d["mount"]))
    return out[:6]


def _thermal_info():
    zones = []
    for path in sorted(glob.glob("/sys/class/thermal/thermal_zone*")):
        name = _read_text(path + "/type").strip() or os.path.basename(path)
        raw = _read_text(path + "/temp").strip()
        try:
            c = round(int(raw) / 1000.0, 1)
        except ValueError:
            continue
        if c <= 0:
            continue
        zones.append({"name": name, "c": c})
    return {"max_c": max((z["c"] for z in zones), default=None), "zones": zones[:8]}


def _freq_info():
    out = []
    paths = sorted(glob.glob("/sys/devices/system/cpu/cpufreq/policy*"))
    if not paths:
        paths = sorted(glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq"))

    def mhz(path, name):
        raw = _read_text(os.path.join(path, name)).strip()
        try:
            return round(int(raw) / 1000.0)
        except ValueError:
            return None

    for path in paths:
        cur = mhz(path, "scaling_cur_freq")
        if cur is None:
            continue
        out.append({
            "cluster": os.path.basename(path),
            "cur_mhz": cur,
            "max_mhz": mhz(path, "scaling_max_freq"),
            "governor": _read_text(os.path.join(path, "scaling_governor")).strip(),
        })
    return out[:4]


def _psi_cpu():
    txt = _read_text("/proc/pressure/cpu")
    out = {}
    for part in txt.split():
        if "=" in part:
            k, v = part.split("=", 1)
            if k in ("avg10", "avg60", "avg300"):
                try:
                    out[k] = round(float(v), 1)
                except ValueError:
                    pass
    return out or None


def sys_info():
    """轻量概览：一次几毫秒，UI 每 3 秒问一次。"""
    if not _SYS_OK:
        return {"ok": False, "unsupported": True,
                "msg": "系统负载只在车端 Linux 上可用（本机没有 /proc）"}
    try:
        pct, cores = _sys_cpu_snapshot()
        load = _read_text("/proc/loadavg").split()
        tasks = load[3].split("/") if len(load) > 3 and "/" in load[3] else []
        up = _read_text("/proc/uptime").split()
        total_proc = sum(1 for e in os.listdir("/proc") if e.isdigit())
        return {
            "ok": True,
            "t": round(time.time(), 1),
            "cpu": {"pct": pct, "per_core": cores,
                    "nproc": os.cpu_count() or len(cores)},
            "load": [round(float(x), 2) for x in load[:3]] if len(load) >= 3 else [],
            "psi": _psi_cpu(),
            "mem": _mem_info(),
            "disk": _disk_info(),
            "thermal": _thermal_info(),
            "freq": _freq_info(),
            "uptime": round(float(up[0]), 1) if up else 0,
            "procs": {
                "total": total_proc,
                "threads": int(tasks[1]) if len(tasks) > 1 and tasks[1].isdigit() else None,
                "running": int(tasks[0]) if tasks and tasks[0].isdigit() else None,
            },
        }
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "msg": "读取系统信息失败：%s" % exc}


def _read_pid_stat(pid):
    """只取需要的字段；comm 里有空格/括号，所以从最后一个 ')' 往后切。"""
    try:
        with open("/proc/%d/stat" % pid, "rb") as fh:
            raw = fh.read()
    except OSError:
        return None
    lp, rp = raw.find(b"("), raw.rfind(b")")
    if lp < 0 or rp <= lp:
        return None
    try:
        parts = raw[rp + 2:].split()
        return {
            "comm": raw[lp + 1:rp].decode("utf-8", "replace"),
            "state": parts[0].decode("ascii", "replace"),
            "ticks": int(parts[11]) + int(parts[12]),   # utime + stime
            "threads": int(parts[17]),
            "start": int(parts[19]),
        }
    except (IndexError, ValueError):
        return None


def _pid_rss(pid, page_size):
    try:
        with open("/proc/%d/statm" % pid, "rb") as fh:
            return int(fh.read().split()[1]) * page_size
    except (OSError, IndexError, ValueError):
        return 0


def _mask_cmd(cmd):
    return _SECRET_RE.sub(lambda m: m.group(1) + m.group(2) + "***", cmd)


def _fmt_etime(sec):
    sec = int(max(0, sec))
    d, sec = divmod(sec, 86400)
    h, sec = divmod(sec, 3600)
    m, s = divmod(sec, 60)
    if d:
        return "%dd %02d:%02d" % (d, h, m)
    return "%02d:%02d:%02d" % (h, m, s)


def _user_of(pid):
    try:
        uid = os.stat("/proc/%d" % pid).st_uid
    except OSError:
        return "?"
    if pwd is None:
        return str(uid)
    if uid not in _USER_CACHE:
        try:
            _USER_CACHE[uid] = pwd.getpwuid(uid).pw_name
        except KeyError:
            _USER_CACHE[uid] = str(uid)
    return _USER_CACHE[uid]


def _proc_rows(sort="cpu", n=20, win=0.3):
    hz = os.sysconf("SC_CLK_TCK")
    page = os.sysconf("SC_PAGE_SIZE")
    up = _read_text("/proc/uptime").split()
    uptime = float(up[0]) if up else 0.0
    mem_total_kb = _mem_info()["total_mb"] * 1024.0 or 1.0

    # 每个 pid 都记下"第一次读到它的时刻"。服务端被别的 Python 线程抢 GIL 时
    # 两次采样实际会隔好几秒（车端实测 /proc 每 open 一次要等 20–30 ms），
    # 如果还按 sleep 的 0.3 s 去除，CPU% 会被放大十几到几十倍（1727%、4153%）。
    first = {}              # pid -> (stat, t_first)
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        st = _read_pid_stat(int(entry))
        if st:
            first[int(entry)] = (st, time.perf_counter())

    rss = {}
    if sort == "mem":       # 按内存排序必须知道所有进程的 RSS
        for pid in first:
            rss[pid] = _pid_rss(pid, page)

    time.sleep(win)

    rows = []
    wins = []
    for pid, (a, ta) in first.items():
        b = _read_pid_stat(pid)
        if not b:
            continue
        dt = max(0.05, time.perf_counter() - ta)   # 这个 pid 自己的真实窗口
        wins.append(dt)
        rows.append({
            "pid": pid, "comm": b["comm"], "state": b["state"],
            "threads": b["threads"], "start": b["start"],
            "cpu": max(0.0, (b["ticks"] - a["ticks"]) / float(hz) / dt * 100.0),
            "rss": rss.get(pid),
        })

    if sort == "mem":
        for r in rows:
            if r["rss"] is None:
                r["rss"] = 0
        rows.sort(key=lambda r: r["rss"], reverse=True)
    else:
        rows.sort(key=lambda r: r["cpu"], reverse=True)

    me = os.getpid()
    out = []
    for r in rows[:n]:
        pid = r["pid"]
        if r["rss"] is None:
            r["rss"] = _pid_rss(pid, page)
        try:
            with open("/proc/%d/cmdline" % pid, "rb") as fh:
                cmd = fh.read().replace(b"\x00", b" ").decode("utf-8", "replace").strip()
        except OSError:
            cmd = ""
        if not cmd:
            cmd = "[%s]" % r["comm"]
        cmd = _mask_cmd(cmd)
        if len(cmd) > 120:
            cmd = cmd[:117] + "..."
        out.append({
            "pid": pid, "user": _user_of(pid), "name": r["comm"], "cmd": cmd,
            "cpu": round(r["cpu"], 1),
            "mem_pct": round(r["rss"] * 100.0 / (mem_total_kb * 1024.0), 1),
            "rss_mb": round(r["rss"] / 1048576.0, 1),
            "state": r["state"], "threads": r["threads"],
            "etime": _fmt_etime(uptime - r["start"] / float(hz)),
            "self": pid == me,
        })
    return {"ok": True, "t": round(time.time(), 1),
            "win": round(sorted(wins)[len(wins) // 2], 2) if wins else round(win, 2),
            "sort": sort, "total": len(rows), "rows": out}


def proc_top(sort="cpu", n=20, win=0.3):
    """手动触发的 top。双采样 0.3s 拿瞬时 CPU%，加锁避免并发重复扫 /proc。"""
    if not _SYS_OK:
        return {"ok": False, "unsupported": True,
                "msg": "进程列表只在车端 Linux 上可用（本机没有 /proc）"}
    sort = "mem" if str(sort).lower() == "mem" else "cpu"
    try:
        n = max(5, min(100, int(n)))
        win = max(0.2, min(1.0, float(win)))
    except (TypeError, ValueError):
        n, win = 20, 0.3
    key = (sort, n, win)
    with _TOP_LOCK:
        if (_TOP_CACHE["data"] is not None and _TOP_CACHE["key"] == key
                and time.time() - _TOP_CACHE["t"] < 1.0):
            return _TOP_CACHE["data"]
        data = _proc_rows(sort, n, win)
        _TOP_CACHE.update(t=time.time(), key=key, data=data)
        return data


def duplicate_report(sensors, running_keys, snap=None):
    """只报"真的重复"；控制台不记得的情况归到 info，不当成重复。"""
    snap = proc_snapshot() if snap is None else snap
    warn, info = [], []
    if sensors.get("scan", 0) > 1:
        warn.append(f"/scan 有 {sensors['scan']} 个发布者（雷达驱动重复，数据会被交错读坏）")
    if sensors.get("map", 0) > 1:
        warn.append(f"/map 有 {sensors['map']} 个发布者（建图程序重复）")
    if sensors.get("imu", 0) > 1:
        warn.append(f"/IMU_data 有 {sensors['imu']} 个发布者（IMU 节点重复）")
    if proc_running("cartographer_node", snap) and proc_running("slam_gmapping", snap):
        warn.append("Cartographer 和 GMapping 同时在跑，两个都在发 /map")
    for label, pat in EXTERNAL_COMPONENTS:
        if pat.endswith(".sh"):
            c = count_proc(pat, snap)
            if c > 1:
                warn.append(f"{label} 跑了 {c} 个（{pat}）")
    if not running_keys:
        scripts = [label for label, pat in EXTERNAL_COMPONENTS
                   if pat.endswith(".sh") and proc_running(pat, snap)]
        if scripts:
            info.append("这些脚本正在跑，但控制台不记得（多半是重启网页之前启动的）："
                        + "、".join(scripts)
                        + "。对应卡片会显示「运行中（外部启动）」，可以直接用；"
                          "要重开就先点那张卡片的「停止」（会连子进程一起停）。")
    return {"warn": warn, "info": info}


def spawn_imu_node():
    p = SENSOR_PROCS.get("imu")
    if p and p.poll() is None:
        return False, "IMU 节点已在运行"
    if proc_running("publisher_imu_node"):
        return False, "已经有 IMU 节点进程在跑了（不用再起）"
    try:
        log = open("/tmp/imu_node.log", "ab")
        proc = subprocess.Popen(
            ["ros2", "run", "imu_get", "publisher_imu_node"],
            stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
            start_new_session=True, cwd=CONFIG["workspace"])
        SENSOR_PROCS["imu"] = proc
        return True, f"已启动 IMU 节点 pid={proc.pid}"
    except Exception as exc:  # noqa: BLE001
        return False, f"启动失败: {exc}"


def release_standalone_imu():
    """Signal only our own repair process; callers decide when to recheck."""
    proc = SENSOR_PROCS.get('imu')
    if proc and proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        return True
    return False


def sensor_watchdog(bridge, interval=15.0):
    time.sleep(8)
    last_spawn = 0.0
    while True:
        try:
            node = getattr(bridge, "node", None)
            vm = getattr(bridge, 'vehicle', None)
            # Every chassis launch owns its IMU. Only repair a running stack.
            if (node is not None and vm and vm.mode == 'idle' and os.path.exists('/dev/imu')
                    and proc_running('racecar_driver_node')):
                if (node.count_publishers("/IMU_data") == 0
                        and not proc_running("publisher_imu_node")
                        and (time.time() - last_spawn) > 30):
                    # 再确认一次，避开"底盘正在启动、IMU 节点还没起来"的窗口，
                    # 否则会和 car.sh 自己起的 IMU 节点撞成两个
                    time.sleep(10)
                    if (node.count_publishers("/IMU_data") == 0
                            and not proc_running("publisher_imu_node")):
                        with vm.lock:
                            if vm.transition or vm.mode != 'idle' or not proc_running('racecar_driver_node'):
                                continue
                            ok, msg = spawn_imu_node()
                        last_spawn = time.time()
                        print(f"[watchdog] /dev/imu 在但 /IMU_data 没有发布者 → {msg}")
                        time.sleep(5)
        except Exception as exc:  # noqa: BLE001
            print(f"[watchdog] 检查失败: {exc}")
        time.sleep(interval)


# ---------------------------------------------------------------------------
# 局域网发现
# ---------------------------------------------------------------------------
def beacon_payload():
    return {
        "type": "racecar", "name": socket.gethostname(), "ip": local_ip(),
        "web_port": CONFIG["http_port"], "ssh_port": CONFIG["ssh_port"],
        "ts": int(time.time()),
    }


def discovery_responder(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    try:
        sock.bind(("", port))
    except OSError as exc:
        print(f"[discovery] 绑定 UDP {port} 失败: {exc}")
        return
    while True:
        try:
            data, addr = sock.recvfrom(1024)
        except OSError:
            break
        if data.startswith(b"RACECAR_DISCOVER"):
            try:
                sock.sendto(json.dumps(beacon_payload()).encode(), addr)
            except OSError:
                pass


def discovery_broadcaster(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    while True:
        try:
            sock.sendto(json.dumps(beacon_payload()).encode(), ("255.255.255.255", port))
        except OSError:
            pass
        time.sleep(2.0)


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------
FALLBACK_HTML = "<!doctype html><meta charset=utf-8><body style='font-family:system-ui;padding:40px'>" \
    "<h2>racecar_ui.html 未找到</h2><p>请把 racecar_ui.html 放到 racecar_web.py 同目录。</p>"


def make_handler(camera, bridge):
    vehicle = VehicleManager(sys.modules[__name__], camera, bridge)
    if isinstance(bridge, RosBridge):
        bridge.vehicle = vehicle

    class Handler(BaseHTTPRequestHandler):
        manager = vehicle
        protocol_version = "HTTP/1.1"

        def log_message(self, *args):
            return

        def end_headers(self):
            # 本地控制台（pc/local_console.py）是跨源直连车端的：
            # 状态/地图/日志要能读，MJPEG 和 PNG 由 <img> 加载不受影响。
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, X-Drive-Client, X-Drive-Seq")
            self.send_header("Access-Control-Max-Age", "600")
            if self.headers.get("Access-Control-Request-Private-Network") == "true":
                self.send_header("Access-Control-Allow-Private-Network", "true")
            super().end_headers()

        def do_OPTIONS(self):
            # 预检：本地页面访问局域网地址时浏览器会先问一句
            self.send_response(204)
            self.send_header("Content-Length", "0")
            self.end_headers()

        def _send(self, code, body, ctype="application/json; charset=utf-8",
                  cache="no-store", gzip_ok=False):
            if isinstance(body, str):
                body = body.encode("utf-8")
            use_gzip = bool(
                gzip_ok and len(body) >= 1024
                and "gzip" in (self.headers.get("Accept-Encoding") or "").lower())
            if use_gzip:
                # 车机 Wi-Fi 实测 283KB 要 4~5 秒，gzip 后 ~70KB，
                # 页面/终端第一次打开快很多。
                body = gzip.compress(body, 6)
            self.send_response(code)
            if use_gzip:
                self.send_header("Content-Encoding", "gzip")
                self.send_header("Vary", "Accept-Encoding")
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", cache)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code=200):
            self._send(code, json.dumps(obj, ensure_ascii=False))

        def _gate(self, moving, what="动作"):
            """会让车动的指令：来自本机(127.0.0.1 = ssh 进来的助手)且未获授权 → 拒绝。"""
            if not moving:
                return False
            host = self.client_address[0]
            if host not in ("127.0.0.1", "::1"):
                return False              # 人在浏览器/遥控页上，放行
            if remote_allowed():
                return False
            print(f"[remote] 拒绝远程{what}（来自 {host}，未授权）", flush=True)
            self._json(
                {"ok": False, "remote_blocked": True,
                 "msg": "远程动作未授权：请在「设置 → 安全」打开「允许远程动作」再让我动"
                        "（只有你在浏览器上能开，且会自动失效）"}, 403)
            return True

        def _q(self):
            if "?" not in self.path:
                return {}
            out = {}
            for kv in self.path.split("?", 1)[1].split("&"):
                if "=" in kv:
                    k, v = kv.split("=", 1)
                    # 前端用 encodeURIComponent；中文录制名/路径必须解回来，
                    # 否则会被当成 %E6%8E... 这种字符串存成文件名。
                    out[urllib.parse.unquote(k)] = urllib.parse.unquote(v)
            return out

        def _driver(self):
            client = self.headers.get('X-Drive-Client', '')
            suffix = ':' + client if re.fullmatch(r'[a-zA-Z0-9_-]{1,40}', client) else ''
            return self.client_address[0] + suffix

        def _release_drive(self):
            seq = self.headers.get('X-Drive-Seq')
            if not seq and vehicle.mode in ('preparing', 'ready', 'starting', 'running'):
                vehicle.stop('已收到旧版停车请求；请确认实车停车')
            else:
                try:
                    if not vehicle.release(self._driver(), seq):
                        return self._json({'ok': True, 'ignored': True})
                except ValueError as exc:
                    return self._json({'ok': False, 'msg': str(exc)}, 409)
            note_teleop(1500.0, 90.0, self.client_address[0], 'stop')
            if not seq and REPLAY is not None and REPLAY.running():
                REPLAY.abort('手动停车', takeover=False)
            return self._json({'ok': True, 'lock': bridge.lock_state() if hasattr(bridge, 'lock_state') else None})

        # ---- 浏览器终端 ----
        def _origin_ok(self):
            """挡掉别的网站偷偷调终端接口（CSRF）。本地控制台/车端页面放行。"""
            origin = self.headers.get("Origin")
            if not origin:
                return True
            try:
                host = urllib.parse.urlsplit(origin).hostname
            except ValueError:
                return False
            if not host:
                return False
            if host in ("127.0.0.1", "localhost", "::1"):
                return True
            if host == local_ip():
                return True
            return host == (self.headers.get("Host") or "").split(":")[0].strip("[]")

        def _json_body(self, limit=200000):
            try:
                n = int(self.headers.get("Content-Length") or 0)
            except ValueError:
                return None
            if n <= 0 or n > limit:
                return None
            try:
                return json.loads(self.rfile.read(n).decode("utf-8"))
            except (OSError, ValueError, UnicodeDecodeError):
                return None

        def _refresh_replay(self):
            """关键闸门前刷新一次常驻回放状态，避免 0.5s 缓存造成误判。"""
            if REPLAY is not None and getattr(REPLAY, "is_daemon", False):
                try:
                    REPLAY.refresh(0.5)
                except Exception:  # noqa: BLE001
                    pass

        def _ws_send(self, opcode, payload=b""):
            if getattr(self, "_ws_closed", False):
                return
            try:
                self.connection.sendall(ws_frame(opcode, payload))
            except OSError:
                # 发送失败（慢客户端/断网）就不要继续假装连接还在：
                # 立刻关掉，循环下一轮会退出，释放连接名额。
                self._ws_closed = True
                try:
                    self.connection.close()
                except OSError:
                    pass

        def _ws_input(self, sess, opcode, payload):
            if opcode == 0x1:
                try:
                    msg = json.loads(payload.decode("utf-8"))
                except (ValueError, UnicodeDecodeError):
                    return
                if not isinstance(msg, dict):
                    return
                kind = msg.get("t")
                if kind == "resize":
                    try:
                        sess.resize(int(msg.get("cols") or 120),
                                    int(msg.get("rows") or 32))
                    except (TypeError, ValueError):
                        pass
                elif kind == "quick":
                    cmd = str(msg.get("cmd") or "")[:2000].replace("\r", "").strip()
                    if not cmd:
                        return
                    host = self.client_address[0]
                    if qc_is_danger(cmd) and msg.get("confirm") != "确认":
                        self._ws_send(0x1, json.dumps(
                            {"t": "denied", "msg": "危险命令需要确认"},
                            ensure_ascii=False))
                        return
                    term_log("快速命令：%s" % cmd, host)
                    sess.write((cmd + "\r").encode("utf-8"))
                return
            if opcode == 0x2:
                sess.write(payload)

        def _ws_loop(self, sess, host):
            sock = self.connection
            sock.settimeout(0.5)
            buf = bytearray()
            frag = None
            last_ping = time.time()
            last_rx = time.time()
            self._ws_closed = False
            try:
                while True:
                    if self._ws_closed:
                        break
                    if not term_allowed():
                        self._ws_send(0x1, json.dumps(
                            {"t": "expired", "msg": "终端授权到期"},
                            ensure_ascii=False))
                        break
                    if time.time() - last_rx > 180:
                        # 浏览器会回 pong；3 分钟什么都没有 = 掉线/休眠，
                        # 主动收掉，避免占着 8 个连接名额。
                        self._ws_send(0x8, struct.pack("!H", 1001))
                        break
                    try:
                        r, _, _ = select.select([sock, sess.master], [], [], 0.5)
                    except (OSError, ValueError):
                        break
                    if sess.master in r:
                        try:
                            data = sess.read()
                        except OSError:
                            break
                        if not data:
                            break
                        self._ws_send(0x2, data)
                    if sock in r:
                        try:
                            chunk = sock.recv(65536)
                        except socket.timeout:
                            chunk = None
                        except OSError:
                            break
                        if chunk == b"":
                            break
                        if chunk:
                            buf.extend(chunk)
                            last_rx = time.time()
                        for fin, op, payload in ws_parse_frames(buf):
                            if op == 0x8:
                                self._ws_send(0x8, payload[:2])
                                return
                            if op == 0x9:
                                self._ws_send(0xA, payload)
                                continue
                            if op == 0xA:
                                continue
                            if op == 0x0 and frag is not None:
                                fop, parts = frag
                                parts.append(payload)
                                if fin:
                                    frag = None
                                    self._ws_input(sess, fop, b"".join(parts))
                                continue
                            if not fin:
                                frag = (op, [payload])
                                continue
                            self._ws_input(sess, op, payload)
                    now = time.time()
                    if now - last_ping > 25:
                        last_ping = now
                        self._ws_send(0x9, b"")
            finally:
                try:
                    self._ws_send(0x8, struct.pack("!H", 1000))
                except Exception:  # noqa: BLE001
                    pass

        def _term_ws(self):
            state = term_state()
            if not state["allow"]:
                return self._json(
                    {"ok": False, "msg": "终端未授权（请重新开启）"}, 403)
            if not state["available"]:
                return self._json({"ok": False, "msg": "车端缺少 pty 支持"}, 503)
            key = self.headers.get("Sec-WebSocket-Key", "")
            if not key or "websocket" not in (self.headers.get("Upgrade") or "").lower():
                return self._json({"ok": False, "msg": "不是 WebSocket 请求"}, 400)
            if not self._origin_ok():
                return self._json({"ok": False, "msg": "来源不被信任"}, 403)
            with TERM_CONNS_LOCK:
                if len(TERM_CONNS) >= TERM_MAX_CONNS:
                    return self._json(
                        {"ok": False, "msg": "终端连接数已满（%d）" % TERM_MAX_CONNS}, 429)
            host = self.client_address[0]
            q = self._q()
            sess_name = q.get("session") or TERM_SESSION
            if not term_valid_session(sess_name):
                return self._json({"ok": False, "msg": "会话名不合法"}, 400)
            try:
                cols = int(q.get("cols") or 120)
                rows = int(q.get("rows") or 32)
            except ValueError:
                cols, rows = 120, 32
            try:
                sess = TermSession(sess_name, cols, rows)
            except Exception as exc:  # noqa: BLE001
                return self._json({"ok": False, "msg": "启动终端失败：%s" % exc}, 500)

            cid = id(self)
            with TERM_CONNS_LOCK:
                TERM_CONNS.add(cid)
            try:
                self.send_response(101)
                self.send_header("Upgrade", "websocket")
                self.send_header("Connection", "Upgrade")
                self.send_header("Sec-WebSocket-Accept", ws_accept_key(key))
                self.end_headers()
                self.wfile.flush()
                self.close_connection = True
                term_log("终端已连接（%s · %s）" % (
                    sess_name, "tmux" if sess.tmux else "bash"), host)
                self._ws_loop(sess, host)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as exc:  # noqa: BLE001
                print("[term] 连接异常：%s" % exc, flush=True)
            finally:
                sess.close()
                with TERM_CONNS_LOCK:
                    TERM_CONNS.discard(cid)
                term_log("终端已断开（%s）" % sess_name, host)

        def _send_term_asset(self, name):
            if name not in TERM_ASSETS:
                return self._send(404, b"not found", "text/plain")
            here = os.path.dirname(os.path.abspath(__file__))
            try:
                with open(os.path.join(here, "term_assets", name), "rb") as fh:
                    data = fh.read()
            except OSError:
                return self._send(404, b"not found", "text/plain")
            ctype = ("application/javascript; charset=utf-8"
                     if name.endswith(".js") else "text/css; charset=utf-8")
            return self._send(200, data, ctype,
                              cache="public, max-age=86400", gzip_ok=True)

        def _sensors(self):
            node = getattr(bridge, "node", None)

            def probe():
                out = {"imu_device": os.path.exists("/dev/imu")}
                for name, topic in (("imu", "/IMU_data"), ("scan", "/scan"), ("map", "/map")):
                    try:
                        out[name] = int(node.count_publishers(topic)) if node else -1
                    except Exception:  # noqa: BLE001
                        out[name] = -1
                return out

            if node is None:
                return probe()
            return cached("sensors", 1.5, probe)

        def _training_state(self):
            # One read per snapshot. Gather live lock, scan and IMU data last, after
            # process discovery and any calls to the recording/replay services.
            return {
                "boot_id": _boot_id(),
                "driver_ready": bool(bridge and bridge.available and bridge.subscribers() > 0),
                "safety": bool(bridge and getattr(bridge, "safety", False)),
                "max_move_seconds": CONFIG.get("max_move_seconds", 0),
                "reverse_boost": CONFIG.get("reverse_boost", 0),
                "follow": read_follow_status(),
                "loc": read_loc_status(),
                "actions": [p.status() for p in PROCESSES.values()],
                "rec": (dict(REC.status(), available=True,
                             dir=recordings_dir())
                        if REC is not None else
                        {"available": False, "running": False,
                         "error": TR_ERROR or "录制模块未初始化"}),
                "replay": (dict(REPLAY.status(light=True),
                                available=bool(getattr(REPLAY, "online", True)))
                           if REPLAY is not None else
                           {"available": False, "running": False, "state": "idle",
                            "error": TR_ERROR or "回放模块未初始化"}),
                "remote": remote_state(),
                "steer_limits": steer_limits(),
                "steer_center": steer_center_snapshot(bridge),
                "steer_return": steer_return_snapshot(bridge),
                "steer_trim": (bridge.steer_trim if bridge and bridge.available else steer_center_snapshot(bridge)["deg"]),
                "near": (NEARFIELD.status() if NEARFIELD is not None else None),
                "lock": (bridge.lock_state() if bridge and bridge.available else None),
                "guard": (bridge.guard_status() if bridge and bridge.available else None),
                "drift": (bridge.drift_status() if bridge and bridge.available else None),
                "race": {"mode": bool(RACE["mode"]), "running": bool(RACE["running"])},
            }

        def _status_obj(self):
            sens = self._sensors()
            running_keys = [p.key for p in PROCESSES.values() if p.running()]
            snap = proc_snapshot()
            training = self._training_state()
            return {
                **training,
                'vehicle': vehicle.snapshot(),
                "hostname": socket.gethostname(),
                "version": UI_VERSION,
                "ip": local_ip(),
                "web_port": CONFIG["http_port"],
                "ssh_port": CONFIG["ssh_port"],
                "workspace": CONFIG["workspace"],
                "uptime": time.time() - CONFIG["started_at"],
                "started_at": CONFIG.get("started_at", 0),
                "camera": bool(camera and camera.available),
                "teleop": bool(bridge and bridge.available),
                "map_ready": bool(bridge and bridge.has_map()),
                "gui": cached("gui", 3.0, gui_state),
                "presets": cached("presets", 2.0, read_preset_status),
                "sensors": sens,
                "problems": duplicate_report(sens, running_keys, snap),
                "external": external_components(snap),
                "notice": notice_state(),
                "nav_steer_comp": cached("nav_steer_comp", 1.0, read_nav_comp),
                "guard_yaw": (bridge.guard_yaw_offset if bridge and bridge.available else 0.0),
                "guard_recent": [{**g, "age": round(time.time() - g["t"], 1)}
                                 for g in list(GUARD_LOG)[-120:]],
                "guard_events": [{**e, "age": round(time.time() - e["t"], 1)}
                                 for e in list(GUARD_EVENTS)[-30:]],
                "teleop_last": ({**LAST_TELEOP,
                                 "age": round(time.time() - LAST_TELEOP["t"], 1)}
                                if LAST_TELEOP["t"] else None),
                "teleop_recent": [{**r, "age": round(time.time() - r["t"], 1)}
                                  for r in list(TELEOP_LOG)[-12:]],
                "teleop_topic": CONFIG["teleop_topic"],
                "blackbox": ({**BLACKBOX.status(),
                              "prefs": load_blackbox_prefs()}
                             if BLACKBOX is not None else
                             {"available": False, "running": False,
                              "online": False, "msg": "黑匣子未初始化",
                              "prefs": load_blackbox_prefs()}),
                "camera_paused": bool(camera and getattr(camera, "paused", False)),
                "race": {
                    **training["race"],
                    "task": RACE["task"],
                    "step": RACE["step"],
                    "total": len(RACE_SEQS.get(RACE["task"] or "", {}).get("steps", []) or []),
                    "elapsed": (round(time.time() - RACE["started_at"], 1)
                                if RACE["started_at"] else 0),
                    "log": list(RACE["log"])[-14:],
                    "tasks": {k: {"label": v["label"], "note": v["note"]}
                              for k, v in RACE_SEQS.items()},
                },
                "viz": viz_state(),
                "term": term_state(),
                "sim": sim_state(),
                "points": points_state(),
                "switches": switch_snapshot(),
                "switches_startup": list(SWITCHES_STARTUP_RESTORED),
            }

        def _nav_state_obj(self):
            """单点导航/自动定位卡片用：一次拿全（只读，不触发任何动作）。"""
            alive = bool(bridge and bridge.available)
            sens = self._sensors() if alive else {}
            st = (bridge.nav_state() if alive else
                  {"state": "idle", "active": False, "message": "ROS 不可用"})
            navp = PROCESSES.get("nav")
            locp = PROCESSES.get("loc")
            carp = PROCESSES.get("car")
            return {
                "ok": True,
                "ros": alive,
                "nav_running": bool(navp and (navp.running()
                                              or navp.external_running())),
                "car_running": bool(carp and (carp.running()
                                              or carp.external_running())),
                "loc_running": bool(locp and (locp.running()
                                              or locp.external_running())),
                "driver_ready": bool(alive and bridge.subscribers() > 0),
                "scan": int(sens.get("scan", 0) or 0),
                "relay_running": cached("relay_run", 2.0,
                                        lambda: proc_running("relay.py")),
                "action_server": bool(alive and bridge.nav_ready()),
                "goal": st,
                "loc": read_loc_status(),
                "map_ready": bool(alive and bridge.has_map()),
                "steer_comp": cached("nav_steer_comp", 1.0, read_nav_comp),
            }

        def do_GET(self):
            path = self.path.split("?", 1)[0]

            if path in ("/", "/index.html"):
                return self._send_ui()
            if path == "/favicon.ico":
                ui_dir = os.path.dirname(CONFIG.get("ui_file") or os.path.abspath(__file__))
                try:
                    with open(os.path.join(ui_dir, "favicon.ico"), "rb") as fh:
                        data = fh.read()
                except OSError:
                    return self._send(204, b"", "image/x-icon")
                return self._send(200, data, "image/x-icon")
            if path == '/api/vehicle':
                return self._json(vehicle.snapshot())
            if path == '/api/vehicle/runs':
                try:
                    return self._json(vehicle.task.runs.listing())
                except (OSError, ValueError) as exc:
                    return self._json(dict(ok=False, msg=str(exc)), 409)
            if path == '/api/vehicle/run.zip':
                try:
                    if vehicle.task.alive():
                        raise ValueError('请等任务结束后再下载')
                    return vehicle.task.runs.download(self._q().get('name'), self)
                except ValueError as exc:
                    return self._json(dict(ok=False, msg=str(exc)), 409)
                except OSError:
                    self.close_connection = True
                    return
            if path == '/api/vehicle/course':
                try:
                    import cv2
                    version = vehicle.store.versions()['current']
                    folder, field = vehicle.store.verify(version)
                    speed = 'fast' if self._q().get('speed') == 'fast' else 'safe'
                    plan = json.loads((folder / f'plan_{speed}.json').read_text(encoding='utf-8'))
                    meta = _parse_map_yaml((folder / (field + '.yaml')).read_text(encoding='utf-8'))
                    img = cv2.imread(str(folder / (field + '.pgm')), cv2.IMREAD_GRAYSCALE)
                    png = cv2.imencode('.png', img)[1]
                    return self._json(dict(ok=True, version=version, meta=meta,
                                           track=[p[1:3] for p in plan['track']],
                                           png=base64.b64encode(png).decode('ascii')))
                except Exception as exc:
                    return self._json({'ok': False, 'msg': str(exc)}, 409)
            if path == "/api/ping":
                # 轻量握手：本地控制台连接/切换车辆时只问这个，不拉整份 status
                return self._json({
                    "ok": True,
                    "hostname": socket.gethostname(),
                    "ip": local_ip(),
                    "web_port": CONFIG["http_port"],
                    "ssh_port": CONFIG["ssh_port"],
                    "version": UI_VERSION,
                    "uptime": round(time.time() - CONFIG["started_at"], 1),
                })
            if path == "/local/health":
                # 本地控制台用它识别“我在本地版”；车端明确回 mode=car，
                # 这样车端页面启动时不会先吃一个 404。
                return self._json({"ok": True, "mode": "car", "version": UI_VERSION})
            if path == "/api/status":
                if self._q().get("scope") == "training":
                    return self._json(self._training_state())
                return self._json(self._status_obj())
            if path == "/api/sim":
                return self._json(sim_state())
            if path == "/api/points":
                return self._json(points_state())
            if path == "/api/nav/state":
                return self._json(self._nav_state_obj())
            if path == "/api/switches":
                return self._json({"ok": True,
                                   "switches": switch_snapshot(),
                                   "startup": list(SWITCHES_STARTUP_RESTORED)})
            if path == "/api/term/state":
                return self._json({"ok": True, **term_state()})
            if path == "/api/term/quickcmds":
                return self._json({"ok": True, **load_quickcmds()})
            if path == "/api/term/sessions":
                return self._json({"ok": True, "sessions": term_sessions()})
            if path.startswith("/term-assets/"):
                return self._send_term_asset(path.rsplit("/", 1)[-1])
            if path == "/ws/term":
                return self._term_ws()
            if path == "/api/logs":
                p = PROCESSES.get(self._q().get("key", ""))
                return self._json({"lines": p.tail() if p else []})
            if path == "/api/routes":
                return self._json({"ok": True, "routes": list_routes(),
                                   "default": os.path.basename(default_route())})
            if path == "/api/follow/preflight":
                ok, msg, info = follow_preflight(self._q(), bridge)
                return self._json({"ok": ok, "msg": msg, "preflight": info})
            if path == "/api/route/project":
                q = self._q()
                try:
                    x = float(q["x"])
                    y = float(q["y"])
                except (KeyError, ValueError):
                    return self._json({"ok": False, "msg": "要 x,y"}, 400)
                try:
                    return self._json({"ok": True,
                                       **route_projection(x, y, q.get("csv") or None)})
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(exc)}, 409)
            if path == "/api/follow/status":
                st = read_follow_status()
                st["log"] = FOLLOW.tail(30) if FOLLOW else []
                return self._json({"ok": True, **st})
            # ---- 录制 / 回放 ----
            if path == "/api/record/status":
                if REC is None:
                    return self._json({"ok": False, "available": False,
                                       "msg": TR_ERROR or "录制模块不可用"}, 503)
                return self._json({"ok": True, "available": True, **REC.status()})
            if path == "/api/recordings":
                return self._json({"ok": True, "dir": recordings_dir(),
                                   "items": list_recording_docs()})
            if path == "/api/recording":
                try:
                    doc = load_recording_doc(self._q().get("name", ""))
                except FileNotFoundError:
                    return self._json({"ok": False, "msg": "没有这个录制"}, 404)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(exc)}, 409)
                # 编辑器直接吃这份动作表；先清洗一遍，别把 null/坏段丢给前端
                if TR is not None:
                    try:
                        cleaned, _vw, err = TR.validate_blocks(
                            doc.get("blocks") or [])
                        if err:
                            doc["blocks"] = []
                            doc.setdefault("warnings", []).append(
                                "录制动作表损坏：%s" % err)
                        else:
                            doc["blocks"] = cleaned
                            for w in _vw:
                                if w not in doc["warnings"]:
                                    doc["warnings"].append(w)
                    except Exception as exc:  # noqa: BLE001
                        doc["blocks"] = []
                        doc.setdefault("warnings", []).append(
                            "录制动作表读不了：%s" % exc)
                    # 旧录制没有 seg：按 raw 推算，让提示里也能出现恢复按钮
                    if not isinstance(doc.get("seg"), dict) and doc.get("raw"):
                        try:
                            _b, _sw = TR.segment(doc["raw"])
                            doc["seg"] = TR.seg_meta(_sw)
                            if doc.get("edited"):
                                doc["seg"]["custom"] = True
                        except Exception:  # noqa: BLE001
                            pass
                return self._json({"ok": True, "recording": doc})
            if path == "/api/recording/download":
                try:
                    fp, clean = recording_path(self._q().get("name", ""))
                    with open(fp, "rb") as fh:
                        data = fh.read()
                except FileNotFoundError:
                    return self._send(404, b"no recording", "text/plain")
                except Exception as exc:  # noqa: BLE001
                    return self._send(409, str(exc).encode(), "text/plain")
                ascii_name = re.sub(r"[^A-Za-z0-9_.-]+", "_", clean) or "recording"
                quoted = urllib.parse.quote((clean + ".json").encode("utf-8"))
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header(
                    "Content-Disposition",
                    'attachment; filename="%s.json"; filename*=UTF-8\'\'%s'
                    % (ascii_name, quoted))
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)
                return
            if path == "/api/replay/status":
                if REPLAY is None:
                    return self._json({"ok": False, "available": False,
                                       "msg": TR_ERROR or "回放模块不可用"}, 503)
                return self._json({"ok": True, "available": True, **REPLAY.status()})
            if path == "/api/replay/preflight":
                p = replay_preflight(self._q(), bridge)
                return self._json({**p, "ok": p["doc_ok"], "dry": True})
            # ---- 黑匣子（常驻 blackboxd） ----
            if path == "/api/blackbox/status":
                if BLACKBOX is None:
                    return self._json({"ok": False, "available": False,
                                       "online": False,
                                       "msg": "黑匣子模块未初始化"}, 503)
                return self._json({"ok": True, **BLACKBOX.status(),
                                   "prefs": load_blackbox_prefs()})
            if path == "/api/blackbox/prefs":
                return self._json({"ok": True, **load_blackbox_prefs()})
            if path == "/api/blackbox/list":
                if BLACKBOX is None:
                    return self._json({"ok": False, "msg": "黑匣子模块未初始化",
                                       "items": []}, 503)
                try:
                    items = BLACKBOX.list()
                except DaemonError as exc:
                    return self._json({"ok": False, "msg": str(exc),
                                       "items": []}, 503)
                st = BLACKBOX.status()
                return self._json({"ok": True,
                                   "dir": st.get("dir") or blackbox_dir(),
                                   "items": items})
            if path == "/api/blackbox/download":
                name = os.path.basename(self._q().get("name", ""))
                if not re.match(r"^bb_[^/\\\x00]+\.(csv|json)$", name):
                    return self._send(404, b"bad name", "text/plain")
                st = BLACKBOX.status() if BLACKBOX is not None else {}
                bb_dir = st.get("dir") or blackbox_dir()
                fp = os.path.join(bb_dir, name)
                try:
                    fh = open(fp, "rb")
                    size = os.path.getsize(fp)
                except OSError:
                    return self._send(404, b"no file", "text/plain")
                ctype = ("text/csv; charset=utf-8" if name.endswith(".csv")
                         else "application/json; charset=utf-8")
                ascii_name = re.sub(r"[^A-Za-z0-9_.-]+", "_", name) or "blackbox"
                quoted = urllib.parse.quote(name.encode("utf-8"))
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header(
                    "Content-Disposition",
                    'attachment; filename="%s"; filename*=UTF-8\'\'%s'
                    % (ascii_name, quoted))
                self.send_header("Content-Length", str(size))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        chunk = fh.read(64 * 1024)
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    fh.close()
                return
            if path == "/api/follow.csv":
                try:
                    with open(FOLLOW_LOG_CSV, "rb") as fh:
                        data = fh.read()
                except OSError:
                    return self._send(404, b"no csv", "text/plain")
                return self._send(200, data, "text/csv")
            # ---- 参数预设 ----
            if path == "/api/presets":
                return self._json(cached("presets_api", 1.0, read_preset_status))
            if path == "/api/presets/diff":
                if PRESETS is None:
                    return self._json({"ok": False, "msg": PRESETS_ERROR or "预设模块不可用"}, 503)
                try:
                    return self._json(PRESETS.diff_preset(
                        CONFIG["workspace"], self._q().get("id", "")))
                except PRESETS.PresetError as exc:
                    return self._json({"ok": False, "msg": exc.msg}, exc.code)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": "读取差异失败：%s" % exc}, 500)
            if path == "/api/trim":
                sc = steer_center_snapshot(bridge)
                return self._json({"ok": True,
                                   "steer_trim": sc["deg"],
                                   "steer_center": sc})
            if path == "/api/return_comp":
                return self._json({"ok": True,
                                   "steer_return": steer_return_snapshot(bridge)})
            if path == "/api/steer_limits":
                sc = steer_center_snapshot(bridge)
                lo, hi = steer_ang_range(sc["deg"])
                return self._json({"ok": True, "limits": steer_limits(),
                                   "ang_min": lo, "ang_max": hi,
                                   "center_ang": sc["center_ang"],
                                   "effective_left_deg": sc["effective_left_deg"],
                                   "effective_right_deg": sc["effective_right_deg"]})
            if path == "/api/nav_steer_comp":
                return self._json({"ok": True, **read_nav_comp()})
            if path == "/api/offsets":
                return self._json({"ok": True,
                                   "off": (dict(bridge.off) if bridge else None),
                                   "cal": (dict(bridge.off_cal) if bridge else None)})
            if path == "/api/near":
                return self._json({"ok": True,
                                   "near": (NEARFIELD.status()
                                            if NEARFIELD is not None else None)})
            if path == "/api/teleop/stop":
                return self._release_drive()
            if path == "/api/map_meta":
                return self._json(self._map_meta())
            if path == "/api/maps":
                return self._json(maps_state(bridge))
            if path == "/api/perception":
                return self._json(self._perception_obj())
            if path == "/api/sys":
                # 轻量概览：/proc 读几个文件，缓存 1s 挡住多标签页
                return self._json(cached("sys", 1.0, sys_info))
            if path == "/api/top":
                # 手动刷新才调：0.3s 双采样，别放进 3s 轮询
                q = self._q()
                return self._json(proc_top(q.get("sort", "cpu"),
                                           q.get("n", 20), q.get("win", 0.3)))
            if path == "/api/map.png":
                return self._map_png()
            if path == "/api/map/file":
                return self._map_file()
            if path == "/api/scan.png":
                return self._scan_png()
            if path == "/stream.mjpg":
                return self._stream()
            return self._send(404, b"not found", "text/plain")

        def _send_ui(self):
            ui = CONFIG.get("ui_file")
            try:
                with open(ui, "r", encoding="utf-8") as fh:
                    return self._send(200, fh.read(), "text/html; charset=utf-8",
                                      gzip_ok=True)
            except OSError:
                return self._send(200, FALLBACK_HTML, "text/html; charset=utf-8",
                                  gzip_ok=True)

        def _perception_obj(self):
            """感知状态：网页端识别结果 + 话题上实际在发的内容。"""
            if PERCEPTION is None:
                return {"ok": False, "reason": "感知不可用（缺少 cv2/numpy 或摄像头未开）"}
            obj = PERCEPTION.status()
            obj["ok"] = True
            tp = PROCESSES.get("traffic")
            obj["traffic_action"] = bool(tp and tp.running())
            obj["road_publishers"] = bridge.pub_count("/road_perception") if bridge else -1
            road, t = (bridge.road_status() if bridge else (None, 0.0))
            obj["topic"] = road
            obj["topic_age"] = round(time.time() - t, 2) if road else None
            return obj

        def _map_meta(self):
            if not bridge or not bridge.available:
                return {"ok": False, "reason": "ROS 不可用"}
            snap = bridge.map_snapshot()
            if not snap:
                return {"ok": False, "reason": "还没有地图数据"}
            info = {
                "ok": True, "width": snap["width"], "height": snap["height"],
                "resolution": snap["resolution"],
                "origin_x": round(snap.get("origin_x", 0.0), 3),
                "origin_y": round(snap.get("origin_y", 0.0), 3),
                "size_x": round(snap["width"] * snap["resolution"], 2),
                "size_y": round(snap["height"] * snap["resolution"], 2),
                "age": round(time.time() - bridge._map_time, 1),
            }
            # 渲染用的缩放（render_map 里同一套公式）：前端点图换算要用
            scale = min(1.0, CONFIG["map_max_px"] / float(max(snap["height"], snap["width"])))
            info["scale"] = round(scale, 5)
            info["px_w"] = max(1, int(snap["width"] * scale))
            info["px_h"] = max(1, int(snap["height"] * scale))
            try:
                info["routes"] = list_routes()
                info["route"] = os.path.basename(default_route())
            except Exception:  # noqa: BLE001
                pass
            pose = bridge.lookup_2d("map", "base_footprint")
            if pose:
                info["robot_x"] = round(pose[0], 2)
                info["robot_y"] = round(pose[1], 2)
                info["robot_yaw"] = round(math.degrees(pose[2]), 1)
                try:
                    info["proj"] = route_projection(pose[0], pose[1])
                except Exception:  # noqa: BLE001
                    pass
            info["active"] = read_active_map()
            info["live"] = (bridge.pub_count("/map") if bridge else -1)
            info["slam"] = slam_running_keys()
            return info

        def _scan_png(self):
            if not bridge or not bridge.available:
                return self._send(503, b"ros unavailable", "text/plain")
            q = self._q()
            try:
                view = float(q.get("m", "3") or 3)
            except ValueError:
                view = 3.0
            try:
                png, meta = render_scan(bridge, view)
            except Exception as exc:  # noqa: BLE001
                return self._send(500, f"render error: {exc}".encode(), "text/plain")
            if png is None:
                return self._send(404, str(meta).encode(), "text/plain")
            return self._send(200, png, "image/png")

        def _map_png(self):
            if not bridge or not bridge.available:
                return self._send(503, b"ros unavailable", "text/plain")
            q = self._q()
            try:
                png, meta = render_map(
                    bridge,
                    want_laser=q.get("laser", "1") != "0",
                    want_plan=q.get("plan", "1") != "0",
                    want_robot=q.get("robot", "1") != "0",
                )
            except Exception as exc:  # noqa: BLE001
                return self._send(500, f"render error: {exc}".encode(), "text/plain")
            if png is None:
                return self._send(404, b"no map", "text/plain")
            return self._send(200, png, "image/png")

        def _map_file(self):
            """下载已存地图文件（pgm/yaml），给 PC 标注工具用。"""
            q = self._q()
            try:
                name = sanitize_map_name(q.get("name") or "")
            except ValueError as exc:
                return self._send(400, str(exc).encode("utf-8"), "text/plain")
            ext = (q.get("ext") or "pgm").lower()
            if ext not in ("pgm", "yaml"):
                return self._send(400, b"ext must be pgm or yaml", "text/plain")
            pgm, yml = map_files(name)
            fn = pgm if ext == "pgm" else yml
            try:
                with open(fn, "rb") as fh:
                    body = fh.read()
            except OSError:
                return self._send(404, b"no such map file", "text/plain")
            ctype = ("image/x-portable-graymap" if ext == "pgm"
                     else "text/yaml; charset=utf-8")
            quoted = urllib.parse.quote(name + "." + ext, safe="")
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Disposition",
                             'attachment; filename="%s.%s"; filename*=UTF-8\'\'%s'
                             % (name.encode("ascii", "replace").decode("ascii"), ext, quoted))
            self.end_headers()
            self.wfile.write(body)

        def _stream(self):
            if not camera or not camera.enabled:
                return self._send(503, b"camera unavailable", "text/plain")
            want_perc = self._q().get("perc") == "1"
            camera.acquire()
            if want_perc and PERCEPTION is not None:
                PERCEPTION.watch(1)
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            interval = 1.0 / CONFIG["display_fps"]
            last_seq, next_t = -1, 0.0
            try:
                while True:
                    seq, _ = camera.latest()
                    now = time.monotonic()
                    if seq == last_seq or now < next_t:
                        time.sleep(0.005)
                        continue
                    data = None
                    if want_perc and PERCEPTION is not None:
                        data = PERCEPTION.jpeg()
                    if data is None:
                        data = camera.jpeg()
                    if data is None:
                        time.sleep(0.02)
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(data)}\r\n\r\n".encode("ascii"))
                    self.wfile.write(data)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
                    last_seq, next_t = seq, now + interval
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                if want_perc and PERCEPTION is not None:
                    PERCEPTION.watch(-1)
                camera.release()
            return

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            if path == '/api/teleop/stop':
                return self._release_drive()
            q = self._q()
            try:
                if path == '/api/map/slam' and q.get('guided') == '1':
                    if not self._origin_ok():
                        return self._json({'ok': False, 'msg': '来源不被信任'}, 403)
                    self._refresh_replay()
                if path.startswith('/api/vehicle/'):
                    action = path[len('/api/vehicle/'):]
                    if action != 'stop' and not self._origin_ok():
                        return self._json({'ok': False, 'msg': '来源不被信任'}, 403)
                    if self._gate(action in ('prepare', 'start'), '正式比赛'):
                        return
                    if action in ('prepare', 'reset', 'hold_map'):
                        self._refresh_replay()
                    extra = vehicle.action(action, q, self._driver())
                    return self._json({**vehicle.snapshot(), **(extra or {})})
                if path in ('/api/race/stop', '/api/follow/stop', '/api/nav/cancel', '/api/replay/stop', '/api/brake') and vehicle.mode != 'idle':
                    vehicle.stop('已请求停车，请确认实车停车')
                    return self._json(vehicle.snapshot())
                if path.startswith('/api/stop/') and vehicle.mode == 'stopped':
                    return self._handle_post(path)
                with vehicle.request(path, q):
                    return self._handle_post(path)
            except OSError as exc:
                self.close_connection = True
                return self._json({'ok': False, 'msg': str(exc)}, 409)
            except (ValueError, RuntimeError, KeyError) as exc:
                return self._json({'ok': False, 'msg': str(exc)}, 409)

        def _handle_post(self, path):
            if path == "/api/sim":
                # 纯展示状态：不控车，但也不要让随便一个网页跨站改它
                if not self._origin_ok():
                    return self._json({"ok": False, "msg": "来源不被信任"}, 403)
                kind = (self._q().get("kind") or "").strip().lower()
                n = self._q().get("n")
                if kind == "point":
                    try:
                        pn = int(n or 0)
                    except ValueError:
                        pn = -1
                    if pn not in (0, 1, 2, 3, 4, 5, 6):
                        return self._json({"ok": False, "msg": "n 只能是 1~6"}, 400)
                st = sim_apply(kind, src=self.client_address[0], n=n)
                if st is None:
                    return self._json({"ok": False, "msg": "kind 只能是 red / green / zebra / clear / flash / point"}, 400)
                return self._json(st)
            if path == "/api/sim/stage":
                if not self._origin_ok():
                    return self._json({"ok": False, "msg": "来源不被信任"}, 403)
                q = self._q()
                kind = (q.get("kind") or "").strip().lower()
                st = sim_stage(kind, n=q.get("n"), src=self.client_address[0],
                               hold=(q.get("hold") in ("1", "true", "on")))
                if st is None:
                    return self._json({"ok": False, "msg": "stage 参数不对"}, 400)
                return self._json(st)
            if path in ("/api/points/mark", "/api/points/clear"):
                if not self._origin_ok():
                    return self._json({"ok": False, "msg": "来源不被信任"}, 403)
                q = self._q()
                if path == "/api/points/clear":
                    all_pts = q.get("all") in ("1", "true", "on")
                    n = None
                    if not all_pts:
                        try:
                            n = int(q.get("n") or 0)
                        except ValueError:
                            n = 0
                        if n not in (1, 2, 3, 4, 5, 6):
                            return self._json({"ok": False, "msg": "n 只能是 1~6，或传 all=1"}, 400)
                    return self._json(clear_path_points(n))
                try:
                    n = int(q.get("n") or 0)
                except ValueError:
                    n = 0
                if n not in (1, 2, 3, 4, 5, 6):
                    return self._json({"ok": False, "msg": "n 只能是 1~6"}, 400)
                st = mark_path_point(n, bridge)
                if st is None:
                    return self._json({"ok": False,
                                       "msg": "没有可用位姿：先启动定位（或 Nav2/地图）"}, 409)
                return self._json(st)
            # 比赛模式：发车后遥控=人为干预（每次 +100s），服务端直接锁死
            if RACE["mode"] and path in ("/api/teleop", "/api/jog"):
                return self._json(
                    {"ok": False, "msg": "比赛模式已开启：遥控被锁死，防止被判人为干预"}, 403)
            if path == "/api/race/mode":
                q = self._q()
                on = q.get("on", "1") not in ("0", "false", "off")
                self._refresh_replay()
                race_set_mode(on)
                try:
                    lease = float(q["sec"]) if q.get("sec") else None
                except ValueError:
                    lease = None
                switch_remember("race", on, lease=lease,
                                src=self.client_address[0])
                return self._json({"ok": True, "mode": RACE["mode"]})
            if path == "/api/race/start":
                q = self._q()
                # 比赛流程会让车自己跑，所以同样要过"远程动作闸门"
                r = self._gate(q.get("dry", "0") != "1", "比赛流程")
                if r:
                    return r
                task = q.get("task", "1")
                dry = q.get("dry", "0") == "1"
                self._refresh_replay()
                if REPLAY is not None and REPLAY.running():
                    return self._json({"ok": False, "msg": "正在回放，先停回放"}, 409)
                if REC is not None and REC.running:
                    return self._json({"ok": False, "msg": "正在录制，先停止录制"}, 409)
                if RACE["running"]:
                    return self._json({"ok": False, "msg": "流程正在跑"}, 409)
                if task not in RACE_SEQS:
                    return self._json({"ok": False, "msg": "未知任务"}, 404)
                def begin_race():
                    RACE["log"].clear()
                    RACE.update(running=True, stop=False)
                    threading.Thread(target=race_run, args=(task, dry, vehicle), daemon=True).start()
                vehicle.launch(begin_race)
                return self._json({"ok": True, "task": task, "dry": dry})
            if path == "/api/race/stop":
                RACE["stop"] = True
                race_log("收到中止指令，当前步骤跑完就停")
                return self._json({"ok": True})
            # ---- 参数预设 ----
            if path.startswith("/api/presets/"):
                if PRESETS is None:
                    return self._json({"ok": False,
                                       "msg": PRESETS_ERROR or "预设模块不可用"}, 503)
                q = self._q()
                ws = CONFIG["workspace"]
                try:
                    if path == "/api/presets/apply":
                        return self._json(PRESETS.apply_preset(
                            ws, q.get("id", ""), dry=q.get("dry") == "1"))
                    if path == "/api/presets/restart":
                        r = self._gate(True, "重启导航")
                        if r:
                            return r
                        proc = PROCESSES.get("nav")
                        if proc is None:
                            return self._json({"ok": False, "msg": "没有 nav 动作"}, 404)
                        stopped = []
                        if proc.running():
                            proc.stop()
                            stopped.append("nav")
                        elif proc.external_running():
                            proc.stop_external()
                            stopped.append("nav(external)")
                        car = PROCESSES.get("car")
                        if car is not None and car.running():
                            car.stop()
                            stopped.append("car")
                        time.sleep(1.0)
                        ok, msg = vehicle.launch(proc.start)
                        return self._json({
                            "ok": ok, "stopped": stopped,
                            "msg": ("nav.sh 已启动，约 40-45 s 后就绪" if ok else msg)})
                    if path == "/api/presets/create":
                        return self._json(PRESETS.create_preset(
                            ws, q.get("label", ""), q.get("from", "current")))
                    if path == "/api/presets/update":
                        return self._json(PRESETS.update_preset(ws, q.get("id", "")))
                    if path == "/api/presets/rename":
                        return self._json(PRESETS.rename_preset(
                            ws, q.get("id", ""), q.get("label"), q.get("note")))
                    if path == "/api/presets/delete":
                        return self._json(PRESETS.delete_preset(ws, q.get("id", "")))
                    if path == "/api/presets/rollback":
                        return self._json(PRESETS.rollback(ws))
                    if path == "/api/presets/fix_launch":
                        r = self._gate(True, "修改启动文件")
                        if r:
                            return r
                        return self._json(PRESETS.fix_launch(
                            ws, dry=q.get("dry") == "1"))
                except PRESETS.PresetError as exc:
                    return self._json({"ok": False, "msg": exc.msg}, exc.code)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": "预设操作失败：%s" % exc}, 500)
                return self._json({"ok": False, "msg": "未知预设操作"}, 404)
            # ---- 录制 / 回放 ----
            if path == "/api/record/start":
                if REC is None:
                    return self._json({"ok": False, "msg": TR_ERROR or "录制模块不可用"}, 503)
                if REC.running:
                    return self._json({"ok": False, "msg": "已经在录制"}, 409)
                self._refresh_replay()
                if REPLAY is not None and REPLAY.running():
                    return self._json({"ok": False, "msg": "正在回放，先停回放"}, 409)
                if RACE["mode"] or RACE.get("running"):
                    return self._json(
                        {"ok": False, "msg": "比赛模式/比赛流程在跑，不能录制"}, 403)
                if not (bridge and bridge.available):
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                if bridge.subscribers() <= 0:
                    return self._json(
                        {"ok": False, "msg": "底盘驱动没在跑（/teleop_cmd_vel 没有订阅者）"}, 409)
                conflicts = motion_conflicts()
                if conflicts:
                    return self._json(
                        {"ok": False,
                         "msg": "正在跑：%s —— 先停掉再录制" % "、".join(conflicts)}, 409)
                # 上一次到上限自动停但后台还没落盘：先把它保存掉，别被新录制覆盖
                if REC.auto_stopped:
                    try:
                        old_doc = REC.take_auto_doc(time.monotonic())
                        if old_doc:
                            if old_doc.get("blocks"):
                                save_recording_doc(old_doc)
                            REC.mark_saved(True, name=old_doc.get("name"))
                    except Exception as exc:  # noqa: BLE001
                        print("[rec] 保存上一个录制失败：%s" % exc, flush=True)
                name = unique_recording_name(self._q().get("name") or "")
                # 预保存可能花了一点时间；再确认一次，避免双击/并发把别人
                # 正在进行的录制用 stop_command 打断
                if REC.running:
                    return self._json({"ok": False, "msg": "已经在录制"}, 409)
                # 从静止开始，避免第一段是半截动作
                bridge.stop_command()
                time.sleep(0.35)
                try:
                    REC.start(name, time.monotonic(), {
                        "steer_trim": bridge.steer_trim,
                        "cmd_timeout": CONFIG.get("cmd_timeout"),
                        "safety": bool(bridge.safety),
                        "max_move_seconds": CONFIG.get("max_move_seconds"),
                        "reverse_boost": CONFIG.get("reverse_boost"),
                        "guard": bool(bridge.guard),
                    })
                except RuntimeError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 409)
                print("[rec] 开始录制 %s（安全锁=%s）"
                      % (name, "开" if bridge.safety else "关"), flush=True)
                return self._json({
                    "ok": True, "name": name,
                    "safety": bool(bridge.safety),
                    "max_sec": round(REC.max_sec, 1),
                    "warning": ("安全锁开着：连续动作超过 %.1fs 会被自动切断，"
                                "长动作请先关安全锁" % CONFIG.get("max_move_seconds", 1.5))
                               if bridge.safety else "",
                })
            if path == "/api/record/stop":
                if REC is None:
                    return self._json({"ok": False, "msg": TR_ERROR or "录制模块不可用"}, 503)
                if not REC.running and not REC.auto_stopped:
                    if REC.last_saved:
                        return self._json({"ok": True, "auto": True,
                                           "name": REC.last_saved,
                                           "msg": "已自动保存（到录制上限）"})
                    return self._json({"ok": False, "msg": "没在录制"}, 409)
                was_auto = bool(REC.auto_stopped)
                if bridge:
                    bridge.stop_command()
                time.sleep(0.40)
                doc = REC.stop(time.monotonic())
                if not doc or not doc.get("blocks"):
                    REC.mark_saved(False, "没有录到有效动作")
                    return self._json({"ok": False, "auto": was_auto,
                                       "msg": "没录到有效动作（全在中位）"}, 409)
                name = save_recording_doc(doc)
                REC.mark_saved(True, name=doc.get("name"))
                print("[rec] 保存 %s：%.1fs / %d 段%s"
                      % (name, doc.get("duration", 0), len(doc["blocks"]),
                         "（到上限自动停）" if was_auto else ""), flush=True)
                return self._json({
                    "ok": True, "name": name, "auto": was_auto,
                    "duration": doc.get("duration"),
                    "blocks": len(doc["blocks"]),
                    "seg": doc.get("seg"),
                    "warnings": list(doc.get("warnings") or []),
                    "events": list(doc.get("events") or [])[-20:],
                })
            if path == "/api/recording/save":
                if TR is None:
                    return self._json({"ok": False, "msg": TR_ERROR or "录制模块不可用"}, 503)
                if REPLAY is not None and REPLAY.running():
                    return self._json({"ok": False, "msg": "回放中不能保存编辑"}, 409)
                name = self._q().get("name", "")
                body = self._json_body(limit=2000000)
                if not isinstance(body, dict):
                    return self._json({"ok": False, "msg": "要 JSON body"}, 400)
                try:
                    doc = load_recording_doc(name)
                except FileNotFoundError:
                    return self._json({"ok": False, "msg": "没有这个录制"}, 404)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(exc)}, 409)
                blocks, warns, err = TR.validate_blocks(body.get("blocks"))
                if err:
                    return self._json({"ok": False, "msg": err}, 400)
                doc["blocks"] = blocks
                doc["notes"] = str(body.get("notes", ""))[:2000]
                doc["edited"] = True
                # 手动编辑后动作表已不对应 raw 的任一自动分段结果，
                # 不再提供「恢复/取消恢复抖动剔除」（仍可用「恢复原始分段」）。
                if isinstance(doc.get("seg"), dict):
                    doc["seg"]["custom"] = True
                doc["edited_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
                doc["edited_duration"] = TR.blocks_total(blocks,
                                                          include_first_gap=False)
                old = [str(w) for w in (doc.get("warnings") or [])
                       if not str(w).startswith("已修正")
                       and not str(w).startswith("录制动作表")]
                doc["warnings"] = old + [w for w in warns if w not in old]
                name = save_recording_doc(doc)
                return self._json({"ok": True, "name": name, "blocks": blocks,
                                   "warnings": list(doc.get("warnings") or []),
                                   "duration": doc["edited_duration"]})
            if path == "/api/recording/prefs":
                # 「剔除抖动」只是回放时的偏好：不动 blocks，也不重新分段。
                # 只有老录制（动作表本来就是过滤过的）在关掉剔除时才补全一次。
                if TR is None:
                    return self._json({"ok": False, "msg": TR_ERROR or "录制模块不可用"}, 503)
                if REPLAY is not None and REPLAY.running():
                    return self._json({"ok": False, "msg": "回放中不能改"}, 409)
                q = self._q()
                name = sanitize_recording_name(q.get("name"))
                try:
                    doc = load_recording_doc(name)
                except FileNotFoundError:
                    return self._json({"ok": False, "msg": "没有这个录制"}, 404)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(exc)}, 409)
                seg = doc.get("seg") if isinstance(doc.get("seg"), dict) else {}
                if "drop_jitter" in q:
                    drop = q["drop_jitter"] not in ("0", "false", "off", "no")
                    doc["drop_jitter"] = drop
                    seg["drop_jitter"] = drop
                    legacy = (not drop and doc.get("raw")
                              and seg.get("blocks_mode") != "full"
                              and not seg.get("custom"))
                    if legacy:
                        try:
                            full, _fw = TR.segment(doc["raw"], min_action=0.0,
                                                   min_pause=0.0)
                        except Exception as exc:  # noqa: BLE001
                            return self._json({"ok": False, "msg": str(exc)}, 409)
                        if full and len(full) <= TR.MAX_BLOCKS:
                            doc["blocks"] = full
                            seg["blocks_mode"] = "full"
                            seg["keep_short"] = True
                            seg["glitch"] = 0
                            seg["short_pause"] = 0
                            doc["edited_duration"] = TR.blocks_total(
                                full, include_first_gap=False)
                            old = [str(w) for w in (doc.get("warnings") or [])
                                   if not TR.is_stale_warning(w)]
                            doc["warnings"] = (old
                                               + TR.block_warnings(full))
                    elif legacy:
                        seg["note"] = ("动作表是手动编辑过的，切到「不剔除」"
                                       "也不会恢复原始抖动；需要恢复请点"
                                       "「从原始采样重建」")
                    doc["seg"] = seg
                if "notes" in q:
                    doc["notes"] = str(q["notes"])[:2000]
                save_recording_doc(doc)
                return self._json({
                    "ok": True, "name": doc.get("name") or name,
                    "drop_jitter": bool(doc.get("drop_jitter", True)),
                    "blocks": doc.get("blocks") or [],
                    "seg": doc.get("seg"),
                    "warnings": list(doc.get("warnings") or []),
                    "duration": doc.get("edited_duration"),
                })
            if path == "/api/recording/resegment":
                if TR is None:
                    return self._json({"ok": False, "msg": TR_ERROR or "录制模块不可用"}, 503)
                if REPLAY is not None and REPLAY.running():
                    return self._json({"ok": False, "msg": "回放中不能改分段"}, 409)
                try:
                    doc = load_recording_doc(self._q().get("name", ""))
                except FileNotFoundError:
                    return self._json({"ok": False, "msg": "没有这个录制"}, 404)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(exc)}, 409)
                if not doc.get("raw"):
                    return self._json({"ok": False, "msg": "这个录制没有 raw 数据"}, 409)
                keep_q = str(self._q().get("keep_short", "")).strip().lower()
                if keep_q in ("1", "true", "yes", "on"):
                    keep = True
                elif keep_q in ("0", "false", "no", "off"):
                    keep = False
                else:
                    # 没传参数 = 沿用当前开关状态（「恢复原始分段」不应该偷偷重置）
                    seg0 = doc.get("seg") if isinstance(doc.get("seg"), dict) else {}
                    keep = bool(seg0.get("keep_short"))
                if keep:
                    # 先按默认阈值跑一遍，拿到「会剔除多少」用于提示和开关副标题；
                    # 再用 0 阈值完全保留抖动/短停顿。
                    _filtered, filt_warn = TR.segment(doc["raw"])
                    blocks, seg_warn = TR.segment(doc["raw"],
                                                  min_action=0.0,
                                                  min_pause=0.0)
                    seg_warn["glitch"] = filt_warn.get("glitch", 0)
                    seg_warn["short_pause"] = filt_warn.get("short_pause", 0)
                else:
                    blocks, seg_warn = TR.segment(doc["raw"])
                if not blocks:
                    return self._json({"ok": False, "msg": "重新分段后没有动作"}, 409)
                if len(blocks) > TR.MAX_BLOCKS:
                    return self._json(
                        {"ok": False,
                         "msg": ("保留碎片后动作太多（%d > %d）。"
                                 "请缩短录制，或保持「剔除抖动」开启"
                                 % (len(blocks), TR.MAX_BLOCKS))}, 409)
                doc["blocks"] = blocks
                doc["seg"] = TR.seg_meta(seg_warn, keep)
                doc["seg"]["blocks_mode"] = "full" if keep else "filtered"
                doc.setdefault("drop_jitter", True)
                doc["edited"] = False
                doc["resegmented_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
                doc["edited_duration"] = TR.blocks_total(blocks,
                                                          include_first_gap=False)
                # 分段提示整体重建；录制期间的事件提示保留
                stale = [str(w) for w in (doc.get("warnings") or [])
                         if not TR.is_stale_warning(w)]
                doc["warnings"] = (TR.segment_warnings(seg_warn, keep)
                                   + TR.event_warnings(doc.get("events"))
                                   + TR.block_warnings(blocks)
                                   + stale)
                name = save_recording_doc(doc)
                return self._json({"ok": True, "name": name, "blocks": blocks,
                                   "seg": doc["seg"],
                                   "warnings": list(doc.get("warnings") or []),
                                   "duration": doc["edited_duration"]})
            if path == "/api/recording/delete":
                name = sanitize_recording_name(self._q().get("name", ""))
                if REPLAY is not None and REPLAY.running():
                    try:
                        if str(REPLAY.status().get("name") or "") == name:
                            return self._json(
                                {"ok": False, "msg": "这个录制正在回放，先停车"}, 409)
                    except Exception:  # noqa: BLE001
                        pass
                try:
                    fp, _ = recording_path(name)
                    os.remove(fp)
                except FileNotFoundError:
                    return self._json({"ok": False, "msg": "没有这个录制"}, 404)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(exc)}, 409)
                if REC is not None and getattr(REC, "last_saved", "") == name:
                    REC.last_saved = ""
                print("[rec] 删除 %s" % name, flush=True)
                return self._json({"ok": True, "name": name})
            if path == "/api/replay/plan":
                # 草稿时间线：编辑中的动作表还没保存也能精确预览
                body = self._json_body(limit=2000000)
                if not isinstance(body, dict):
                    return self._json({"ok": False, "msg": "要 JSON body：{blocks: [...]}"}, 400)
                p = replay_plan(self._q(), body.get("blocks"))
                return self._json({**p, "dry": True})
            if path == "/api/replay/preflight":
                p = replay_preflight(self._q(), bridge)
                # 试算不要求硬件就绪：ok 只反映录制/时间线能不能跑
                return self._json({**p, "ok": p["doc_ok"], "dry": True})
            if path == "/api/replay/start":
                q = self._q()
                dry = q.get("dry", "0") == "1"
                r = self._gate(not dry, "回放")
                if r:
                    return r
                if REPLAY is None:
                    return self._json({"ok": False, "msg": TR_ERROR or "回放模块不可用"}, 503)
                if getattr(REPLAY, "is_daemon", False):
                    REPLAY.refresh()
                if REPLAY.running():
                    return self._json({"ok": False, "msg": "已经在回放"}, 409)
                p = replay_preflight(q, bridge)
                if dry:
                    return self._json({**p, "ok": p["doc_ok"], "dry": True})
                forced = False
                if not p["ok"]:
                    # 预检不是强制的：硬件检查没过时允许显式 force=1 跳过，
                    # 但动作表本身坏了/有程序抢底盘仍然拒绝。
                    if (q.get("force", "0") == "1" and p.get("doc_ok")
                            and not p.get("conflicts")):
                        forced = True
                        p["forced"] = True
                        p["warnings"].append(
                            "已跳过硬件预检（%s）—— 由操作者确认过风险"
                            % (p.get("hw_msg") or p.get("msg") or "未知"))
                        p["msg"] = "已跳过预检：" + (p.get("hw_msg") or "")
                    else:
                        return self._json({"ok": False, "msg": p["msg"],
                                           "preflight": p}, 409)
                try:
                    doc = load_recording_doc(q.get("name", ""))
                    blocks, _w, err = TR.validate_blocks(doc.get("blocks") or [])
                    if err:
                        raise ValueError(err)
                    if p.get("drop_jitter"):
                        blocks = TR.filter_jitter(blocks)
                    summary = vehicle.replay_launch(REPLAY.start,
                        blocks, p["from"], p["to"], p["scale"],
                        q.get("on_block", "pause"),
                        q.get("beat", "15" if getattr(REPLAY, "is_daemon", False) else "3"),
                        q.get("include_gap") == "1", name=doc.get("name") or "",
                        forced=forced,
                        drop_jitter=bool(p.get("drop_jitter")))
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(exc)}, 409)
                print("[replay] 启动：%s 第 %d-%d 段 %.1fs（遇障=%s 断线=%s%s）"
                      % (doc.get("name"), p["from"], p["to"], summary["total"],
                         summary["on_block"],
                         ("关" if summary["beat_timeout"] <= 0
                          else "%.0fs" % summary["beat_timeout"]),
                         "，已跳过预检" if forced else ""), flush=True)
                maybe_blackbox_autostart("replay")
                return self._json({"ok": True, "preflight": p, **summary})
            if path == "/api/replay/stop":
                if REPLAY is None:
                    return self._json({"ok": False, "msg": TR_ERROR or "回放模块不可用"}, 503)
                REPLAY.stop("用户停止")
                if bridge:
                    bridge.stop_command()
                return self._json({"ok": True, **REPLAY.status(light=True)})
            if path == "/api/replay/pause":
                if REPLAY is None:
                    return self._json({"ok": False, "msg": TR_ERROR or "回放模块不可用"}, 503)
                ok, msg = REPLAY.pause()
                return self._json({"ok": ok, "msg": msg, **REPLAY.status(light=True)})
            if path == "/api/replay/resume":
                # resume 会让车重新动起来，和发车一样过远程闸门
                r = self._gate(True, "继续回放")
                if r:
                    return r
                if REPLAY is None:
                    return self._json({"ok": False, "msg": TR_ERROR or "回放模块不可用"}, 503)
                ok, msg = vehicle.replay_launch(REPLAY.resume)
                return self._json({"ok": ok, "msg": msg, **REPLAY.status(light=True)})
            if path == "/api/replay/beat":
                if REPLAY is None:
                    return self._json({"ok": False, "msg": TR_ERROR or "回放模块不可用"}, 503)
                ok = REPLAY.beat()
                return self._json({"ok": ok,
                                   **REPLAY.status(light=True)})
            # ---- 黑匣子（只读记录，不经过 _gate，不检查运动冲突） ----
            if path == "/api/blackbox/prefs":
                q = self._q()
                d = {}
                if "auto" in q:
                    d["auto"] = q.get("auto") not in ("0", "false", "off", "no", "")
                if "triggers" in q:
                    d["triggers"] = q.get("triggers")
                return self._json({"ok": True, **save_blackbox_prefs(d)})
            if path == "/api/blackbox/start":
                if BLACKBOX is None:
                    return self._json({"ok": False, "msg": "黑匣子模块未初始化"}, 503)
                q = self._q()
                try:
                    hz = float(q.get("hz", "20") or 20)
                except ValueError:
                    hz = 20.0
                try:
                    out = BLACKBOX.start(q.get("name", ""), hz,
                                         q.get("note", ""))
                except DaemonError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 503)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(exc)}, 409)
                return self._json({"ok": True, **out})
            if path == "/api/blackbox/stop":
                if BLACKBOX is None:
                    return self._json({"ok": False, "msg": "黑匣子模块未初始化"}, 503)
                try:
                    out = BLACKBOX.stop()
                except DaemonError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 503)
                return self._json({"ok": True, **out})
            if path == "/api/blackbox/mark":
                if BLACKBOX is None:
                    return self._json({"ok": False, "msg": "黑匣子模块未初始化"}, 503)
                q = self._q()
                try:
                    BLACKBOX.mark(q.get("label", ""), q.get("note", ""))
                except DaemonError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 503)
                return self._json({"ok": True})
            if path == "/api/blackbox/delete":
                name = os.path.basename(self._q().get("name", ""))
                if not re.match(r"^bb_[^/\\\x00]+\.(csv|json)$", name):
                    return self._json({"ok": False, "msg": "文件名不合法"}, 400)
                st = BLACKBOX.status() if BLACKBOX is not None else {}
                bb_dir = st.get("dir") or blackbox_dir()
                removed = []
                for fn in (name, re.sub(r"\.(csv|json)$", "", name) + ".json",
                           re.sub(r"\.(csv|json)$", "", name) + ".csv"):
                    fp = os.path.join(bb_dir, os.path.basename(fn))
                    try:
                        os.remove(fp)
                        removed.append(os.path.basename(fp))
                    except OSError:
                        pass
                if not removed:
                    return self._json({"ok": False, "msg": "没有这个文件"}, 404)
                return self._json({"ok": True, "removed": sorted(set(removed))})
            if path in ("/api/blackbox/service/start",
                        "/api/blackbox/service/restart"):
                if BLACKBOX is None:
                    return self._json({"ok": False, "msg": "黑匣子模块未初始化"}, 503)
                try:
                    if path.endswith("restart"):
                        ok, msg = BLACKBOX.daemon.restart()
                    else:
                        ok, msg = BLACKBOX.ensure()
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(exc)}, 503)
                st = BLACKBOX.refresh(0.8)
                return self._json({"ok": ok, "msg": msg, **st})
            if path in ("/api/replay/service/start",
                        "/api/replay/service/restart"):
                if REPLAY is None or not getattr(REPLAY, "is_daemon", False):
                    return self._json({"ok": False,
                                       "msg": "当前不是常驻回放模式"}, 409)
                try:
                    if path.endswith("restart"):
                        if REPLAY.running():
                            REPLAY.stop("重启回放服务")
                        ok, msg = REPLAY.daemon.restart()
                    else:
                        ok, msg = REPLAY.ensure()
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(exc)}, 503)
                st = REPLAY.refresh(0.8)
                return self._json({"ok": ok, "msg": msg, **st})
            if path == "/api/camera":
                if camera is None:
                    return self._json({"ok": False, "msg": "摄像头未启用"}, 503)
                q = self._q()
                on = q.get("on", "1") not in ("0", "false", "off")
                if on:
                    camera.resume()
                    race_log("摄像头已恢复")
                else:
                    ok = camera.pause()
                    race_log(f"摄像头已让出（设备关闭={ok}）")
                try:
                    lease = float(q["sec"]) if q.get("sec") else None
                except ValueError:
                    lease = None
                switch_remember("camera", on, lease=lease,
                                src=self.client_address[0])
                return self._json({"ok": True, "camera_on": on, "released": (not on)})
            if path == "/api/gui":
                q = self._q()
                on = q.get("on", "1") not in ("0", "false", "off")
                ok, msg = set_gui(on)
                if ok:
                    try:
                        lease = float(q["sec"]) if q.get("sec") else None
                    except ValueError:
                        lease = None
                    switch_remember("gui", on, lease=lease,
                                    src=self.client_address[0])
                return self._json({"ok": ok, "msg": msg, "gui_on": on,
                                   "gui": gui_state()})
            if path == "/api/pose":
                q = self._q()
                try:
                    x = float(q["x"])
                    y = float(q["y"])
                    yaw = math.radians(float(q["yaw"]))
                except (KeyError, ValueError):
                    return self._json({"ok": False, "msg": "要 x,y,yaw（度）"}, 400)
                if not bridge or not bridge.available:
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                if bridge.pose_subscribers() == 0:
                    return self._json(
                        {"ok": False,
                         "msg": "定位没在跑（/initialpose 没有订阅者）—— 先点「启动定位」"}, 409)
                n = bridge.publish_initial_pose(x, y, yaw)
                time.sleep(1.6)
                pose = bridge.lookup_2d("map", "base_footprint")
                proj = None
                if pose:
                    try:
                        proj = route_projection(pose[0], pose[1])
                    except Exception:  # noqa: BLE001
                        proj = None
                return self._json(
                    {"ok": n > 0, "sent": n,
                     "pose": ({"x": round(pose[0], 3), "y": round(pose[1], 3),
                               "yaw": round(math.degrees(pose[2]), 1)} if pose else None),
                     "proj": proj})
            if path == "/api/loc/hold":
                # 现场把摆放往旧图上对时用：锁住 map→base，不让扫描匹配/里程计漂移改位姿。
                # 只写/删一个开关文件，map_localizer 自己读；不涉及运动指令。
                q = self._q()
                on = q.get("on", "1") not in ("0", "false", "off")
                ok, err = loc_hold_apply(on)
                if not ok:
                    return self._json({"ok": False, "msg": "写 %s 失败: %s"
                                       % (LOC_HOLD_FILE, err)}, 500)
                try:
                    lease = float(q["sec"]) if q.get("sec") else None
                except ValueError:
                    lease = None
                switch_remember("loc_hold", on, lease=lease,
                                src=self.client_address[0])
                st = read_loc_status()
                return self._json({"ok": True, "frozen": on,
                                   "running": bool(st.get("running"))})
            if path == "/api/loc/relocalize":
                # 全图重定位：同步等结果（全图搜索车上 1~3 s），把服务返回原样给前端
                if not bridge or not bridge.available:
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                st = read_loc_status()
                if not st.get("running"):
                    return self._json({"ok": False, "msg": "定位没在跑，先点「启动定位」"}, 409)
                if st.get("frozen"):
                    return self._json({"ok": False, "msg": "定位已冻结（锁定位姿），先解除锁定"}, 409)
                g = bridge.nav_state()
                if g.get("active"):
                    return self._json({"ok": False,
                                       "msg": "导航目标在跑，先「停车」再重定位"}, 409)
                ok, msg = bridge.relocalize_call()
                after = read_loc_status()
                return self._json({"ok": ok, "msg": msg, "loc": after},
                                  200 if ok else 409)
            if path == "/api/loc/auto":
                # 运行时开关自动全图重定位（map_localizer 认 /tmp/loc_auto_off）
                on = self._q().get("on", "1") not in ("0", "false", "off")
                try:
                    if on:
                        if os.path.exists(LOC_AUTO_OFF_FILE):
                            os.remove(LOC_AUTO_OFF_FILE)
                    else:
                        with open(LOC_AUTO_OFF_FILE, "w", encoding="utf-8") as fh:
                            fh.write("off\n")
                except OSError as exc:
                    return self._json({"ok": False, "msg": "写 %s 失败：%s"
                                       % (LOC_AUTO_OFF_FILE, exc)}, 500)
                return self._json({"ok": True, "auto": on})
            if path == "/api/nav/goal":
                q = self._q()
                try:
                    x = float(q["x"])
                    y = float(q["y"])
                    yaw = math.radians(float(q.get("yaw") or 0.0))
                except (KeyError, ValueError):
                    return self._json({"ok": False,
                                       "msg": "要 x,y[,yaw]（yaw 单位：度）"}, 400)
                if not (math.isfinite(x) and math.isfinite(y)
                        and math.isfinite(yaw)):
                    return self._json({"ok": False, "msg": "坐标不是有效数字"}, 400)
                if q.get("safe") != "1":
                    return self._json(
                        {"ok": False, "need_confirm": True,
                         "msg": "发车前请勾选「场地无人 / 急停在手」"}, 409)
                r = self._gate(True, "发送导航目标")
                if r:
                    return r
                if not bridge or not bridge.available:
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                if not bridge.nav_ready():
                    return self._json(
                        {"ok": False,
                         "msg": "Nav2 还没就绪（/navigate_to_pose 没有 action server）"
                                "—— 等「一键启动」到第 ② 步"}, 409)
                st = read_loc_status()
                if not st.get("running"):
                    return self._json(
                        {"ok": False, "msg": "定位没在跑，先点「启动定位」"}, 409)
                if st.get("waiting"):
                    return self._json(
                        {"ok": False, "msg": "定位还在等初始位姿 —— 先「全图重定位」"}, 409)
                if st.get("stale"):
                    return self._json(
                        {"ok": False,
                         "msg": "定位状态超过 4 s 没更新（节点卡了？）"}, 409)
                score = float(st.get("score") or 9.9)
                good = float(st.get("good") or 0.0)
                if score > 0.10 or good < 0.50:
                    return self._json(
                        {"ok": False, "loc_score": score, "loc_good": good,
                         "msg": "定位不够可信（score %.3f / good %.0f%%）"
                                " —— 先点「全图重定位」" % (score, good * 100)}, 409)
                sc_all = float(st.get("all") or 0.0)
                if sc_all > 0.45:
                    return self._json(
                        {"ok": False, "loc_all": sc_all,
                         "msg": "定位已经偏了（全部点平均 %.2f m > 0.45）"
                                " —— 先点「全图重定位」，别发车" % sc_all}, 409)
                pose = bridge.lookup_2d("map", "base_footprint")
                if pose:
                    d = math.hypot(x - pose[0], y - pose[1])
                    if d < 0.25:
                        return self._json(
                            {"ok": False, "dist": round(d, 2),
                             "msg": "目标离车只有 %.2f m，太近（<0.25 m）" % d}, 409)
                    if d > 8.0:
                        return self._json(
                            {"ok": False, "dist": round(d, 2),
                             "msg": "目标离车 %.1f m，太远（>8 m）" % d}, 409)
                free = bridge.map_free_at(x, y)
                if free is False:
                    return self._json(
                        {"ok": False,
                         "msg": "目标点在地图上不是可通行区域（墙里/未知区）"}, 409)
                sc = steer_center_snapshot(bridge)
                probe = sc.get("driver_probe") or {}
                live_scale = probe.get("navigation_steering_scale")
                cfg_scale, _p, _l = read_tuning_meta()
                if live_scale and cfg_scale and cfg_scale > 0:
                    if abs(float(live_scale) - float(cfg_scale)) / float(cfg_scale) > 0.10:
                        return self._json(
                            {"ok": False,
                             "msg": "驱动实际转向增益与 tuning.json 不一致（%.0f vs %.0f），请先重启底盘/Nav2"
                                    % (float(live_scale), float(cfg_scale))}, 409)
                if abs(int(sc.get("offset_pwm") or 0)) > 111 and q.get("confirm_extended") != "1":
                    return self._json(
                        {"ok": False, "extended_trim": True,
                         "msg": "当前中位补偿 %+d µs 已超过 ±111 µs（有效转弯半径缩减），"
                                "请先完成路线复核或带 confirm_extended=1 确认发车"
                                % int(sc.get("offset_pwm") or 0)}, 409)
                ok, msg = vehicle.launch(bridge.send_nav_goal, x, y, yaw)
                print("[nav] 网页目标 (%.2f, %.2f, %.0f°): %s"
                      % (x, y, math.degrees(yaw), msg), flush=True)
                return self._json({"ok": ok, "msg": msg,
                                   "goal": bridge.nav_state()},
                                  200 if ok else 409)
            if path == "/api/nav/cancel":
                r = self._gate(True, "取消导航目标")
                if r:
                    return r
                if not bridge or not bridge.available:
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                ok, msg = bridge.cancel_nav_goal("网页停车")
                return self._json({"ok": True, "msg": msg,
                                   "goal": bridge.nav_state()})
            if path == "/api/follow/start":
                q = self._q()
                dry = q.get("dry", "0") == "1"
                r = self._gate(not dry, "循迹发车")
                if r:
                    return r
                if FOLLOW is None:
                    return self._json({"ok": False, "msg": "循迹没初始化"}, 503)
                if FOLLOW is not None and FOLLOW.running():
                    return self._json({"ok": False, "msg": "已经在跑，先停车"}, 409)
                self._refresh_replay()
                if REPLAY is not None and REPLAY.running():
                    return self._json({"ok": False, "msg": "正在回放，先停回放"}, 409)
                if REC is not None and REC.running:
                    return self._json({"ok": False, "msg": "正在录制，先停止录制"}, 409)
                ok, msg, info = follow_preflight(q, bridge)
                if not ok:
                    return self._json({"ok": False, "msg": msg, "preflight": info}, 409)
                try:
                    os.remove(FOLLOW_STATUS_FILE)
                except OSError:
                    pass
                FOLLOW.cmd = follow_cmd(q)
                started, smsg = vehicle.launch(FOLLOW.start)
                if started:
                    maybe_blackbox_autostart("nav")
                return self._json({"ok": started, "msg": smsg, "preflight": info,
                                   "cmd": " ".join(FOLLOW.cmd)})
            if path == "/api/follow/stop":
                stopped, msg = (FOLLOW.stop() if FOLLOW is not None else (False, "没在跑"))
                # 控制台管不到的实例（run_task1 / 手工跑的）也一起停；
                # 新旧两个节点都杀，避免旧 path_follower 还在往 /car_cmd_vel 发速度。
                try:
                    subprocess.run(["pkill", "-f", "waypoint_follower.py"], timeout=5)
                except Exception:  # noqa: BLE001
                    pass
                try:
                    subprocess.run(["pkill", "-f", "path_follower.py"], timeout=5)
                except Exception:  # noqa: BLE001
                    pass
                time.sleep(0.3)
                n0 = bridge.stop_cmd(12) if bridge else 0
                return self._json({"ok": True, "msg": msg, "zeros": n0,
                                   "running": bool(FOLLOW and FOLLOW.running())})
            if path == "/api/map/save":
                q = self._q()
                try:
                    name = sanitize_map_name(q.get("name") or default_map_name())
                except ValueError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 400)
                overwrite = q.get("overwrite", "0") in ("1", "true", "yes")
                set_active = q.get("set_active", "0") in ("1", "true", "yes")
                if bridge is None or not bridge.available:
                    return self._json({"ok": False, "msg": "ROS 不可用，存不了图"}, 503)
                pubs = bridge.pub_count("/map")
                if q.get('hold') and (vehicle.mode != 'saving' or pubs != 1 or not slam_running_keys()):
                    return self._json({'ok': False, 'msg': '存图锁失效或 /map 发布者异常'}, 409)
                if pubs < 0:
                    return self._json({"ok": False, "msg": "读不到 /map 状态"}, 503)
                if pubs == 0:
                    return self._json(
                        {"ok": False, "msg": "没有程序在发布 /map —— 先「GMapping 建图」再存",
                         "live": 0}, 409)
                age = (time.time() - bridge._map_time) if bridge._map_time else None
                if age is None or age > 30.0:
                    return self._json(
                        {"ok": False,
                         "msg": "地图数据不新鲜（%s）—— 等建图刷新一下再存"
                                % ("还没收到" if age is None else "%.1f s 没更新" % age)}, 409)
                if map_exists(name) and not overwrite:
                    return self._json(
                        {"ok": False, "exists": True,
                         "msg": "已经有一张「%s」了；要覆盖请勾「覆盖同名」" % name}, 409)
                with _MAP_SAVE_LOCK:
                    if map_exists(name) and not overwrite:
                        return self._json({'ok': False, 'msg': '地图重名，请换一个名称'}, 409)
                    res = save_map_as(name)
                if not res["ok"]:
                    return self._json(
                        {**res, "ok": False,
                         "msg": "保存失败（map_saver_cli 返回 %s）" % res["rc"]}, 500)
                if set_active:
                    try:
                        write_active_map(name)
                    except OSError as exc:
                        return self._json(
                            {**res, "ok": False,
                             "msg": "图存好了，但写当前地图失败：%s" % exc}, 500)
                live_slam = bool(slam_running_keys())
                if q.get('hold'):
                    res['checksums'] = {}
                    for filename in map_files(name):
                        with open(filename, 'rb') as saved:
                            res['checksums'][filename.rsplit('.', 1)[-1]] = hashlib.sha256(saved.read()).hexdigest()
                msg = "已保存 %s（%.1f KB）" % (name, (res["map"] or {}).get("pgm_bytes", 0) / 1024.0)
                return self._json({
                    **res,
                    "ok": True, "msg": msg, "name": name, "set_active": set_active,
                    "active": read_active_map(), "maps": list_saved_maps(),
                    "warning": ("" if live_slam else
                                "当前没有建图程序在跑，存下来的是 /map 的当前快照"),
                })
            if path == "/api/map/activate":
                q = self._q()
                try:
                    name = sanitize_map_name(q.get("name") or "")
                except ValueError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 400)
                if not map_exists(name):
                    return self._json({"ok": False, "msg": "车上没有这张图：%s" % name}, 404)
                slam = slam_running_keys()
                if slam:
                    return self._json(
                        {"ok": False, "slam": slam,
                         "msg": "建图还在跑（%s）—— 先「停止建图」，否则两个 /map 会打架"
                                % "、".join(slam)}, 409)
                if FOLLOW is not None and FOLLOW.running():
                    return self._json({"ok": False, "msg": "循迹还在跑，先停车再换图"}, 409)
                loc_was = action_live("loc")
                stopped = []
                for key in ("loc", "mapstatic"):
                    if action_live(key):
                        if q.get('guided') == '1':
                            _ok, _msg = PROCESSES[key].stop()
                        else:
                            _ok, _msg = stop_action(key)
                        if action_live(key):
                            return self._json(
                                {"ok": False,
                                 "msg": "停不掉「%s」（%s）—— 先手动停掉再换图" % (key, _msg)},
                                409)
                        stopped.append(key)
                try:
                    write_active_map(name)
                except OSError as exc:
                    return self._json(
                        {"ok": False, "msg": "写当前地图失败：%s" % exc}, 500)
                started = []
                p_static = PROCESSES.get("mapstatic")
                if p_static is not None:
                    # 显式把 yaml 传给脚本：就算车上还是旧版 map_static.sh（写死
                    # test_map）也能加载选中的图。启动后把 cmd 还原，免得以后
                    # 从动作卡「加载当前地图」时还惦记着这张旧图。
                    old_cmd = p_static.cmd
                    p_static.cmd = ["bash",
                                    os.path.join(CONFIG["workspace"], "map_static.sh"),
                                    map_files(name)[1]]
                    try:
                        _ok, s_msg = vehicle.launch(p_static.start)
                    finally:
                        p_static.cmd = old_cmd
                else:
                    _ok, s_msg = False, "没这个动作"
                if _ok:
                    started.append("mapstatic")
                loc_msg = ""
                if loc_was:
                    _ok, loc_msg = (vehicle.launch(PROCESSES["loc"].start)
                                    if PROCESSES.get("loc") else (False, "没这个动作"))
                    if _ok:
                        started.append("loc")
                return self._json({
                    "ok": ("mapstatic" in started),
                    "msg": "当前地图已切成 %s" % name,
                    "active": name, "stopped": stopped, "started": started,
                    "need_pose": bool(loc_was), "loc_msg": loc_msg,
                    "mapstatic_msg": s_msg,
                    "maps": list_saved_maps(),
                })
            if path == "/api/map/delete":
                q = self._q()
                try:
                    name = sanitize_map_name(q.get("name") or "")
                except ValueError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 400)
                try:
                    moved = delete_map_files(name)
                except ValueError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 409)
                except FileNotFoundError:
                    return self._json({"ok": False, "msg": "车上没有这张图：%s" % name}, 404)
                return self._json(
                    {"ok": True, "msg": "已删除 %s（挪到 map/.trash/，可反悔）" % name,
                     "moved": moved, "active": read_active_map(),
                     "maps": list_saved_maps()})
            if path == "/api/map/slam":
                q = self._q()
                if q.get('hold') and vehicle.mode != 'saving':
                    return self._json({'ok': False, 'msg': '存图锁已失效，请检查地图'}, 409)
                engine = (q.get("engine") or "gmapping").strip()
                on = q.get("on", "1") not in ("0", "false", "off")
                if engine not in SLAM_ACTION_KEYS:
                    return self._json({"ok": False, "msg": "未知建图引擎：%s" % engine}, 400)
                if not on:
                    stopped, failed = [], []
                    for key in vehicle.mapping() + ['explorer', 'explorer_save']:
                        if action_live(key):
                            _ok, _msg = stop_action(key)
                            proc_snapshot(ttl=0)
                            if action_live(key):
                                failed.append(key)
                            else:
                                stopped.append(key)
                    if failed:
                        return self._json(
                            {"ok": False, "stopped": stopped, "failed": failed,
                             "msg": "这些没停下来：%s（先手动停）" % "、".join(failed)}, 409)
                    return self._json(
                        {"ok": True, "msg": ("已停止建图" if stopped else "建图没在跑"),
                         "stopped": stopped})
                if FOLLOW is not None and FOLLOW.running():
                    return self._json({"ok": False, "msg": "循迹还在跑，先停车再建图"}, 409)
                p = PROCESSES.get(engine)
                if p is None:
                    return self._json({"ok": False, "msg": "车上没有 %s 这个动作" % engine}, 404)
                if p.running():
                    return self._json({"ok": True, "msg": "已经在建图", "already": True,
                                       "engine": engine})
                if p.external_running():
                    return self._json(
                        {"ok": False, "conflict": True,
                         "msg": "「%s」已经在跑（控制台不记得），先点它的「停止」" % p.label}, 409)
                why = action_conflict(engine)
                if why:
                    return self._json({"ok": False, "conflict": True, "msg": why}, 409)
                stopped = []
                for key in ("loc", "mapstatic"):
                    if action_live(key):
                        _ok, _msg = stop_action(key)
                        proc_snapshot(ttl=0)
                        if action_live(key):
                            return self._json(
                                {"ok": False,
                                 "msg": "停不掉「%s」（%s）—— 先手动停掉再建图" % (key, _msg)},
                                409)
                        stopped.append(key)
                ok, msg = vehicle.start_map(p, q.get('guided') == '1')
                return self._json({"ok": ok, "msg": msg, "engine": engine,
                                   "stopped": stopped})
            if path.startswith("/api/start/"):
                key = path.rsplit("/", 1)[-1]
                p = PROCESSES.get(key)
                if not p:
                    return self._json({"ok": False, "msg": "未知动作"}, 404)
                if key == "viz_rosbridge" and not viz_publish_allowed():
                    return self._json(
                        {"ok": False,
                         "msg": "Rosbridge 允许浏览器发布任意话题；请先在「可视化」页"
                                "打开「浏览器发布」（10 分钟自动失效）"}, 409)
                if key in ("nav", "nav_one", "go", "go_one", "line_follow",
                           "explorer", "explorer_save"):
                    self._refresh_replay()
                    if REPLAY is not None and REPLAY.running():
                        return self._json(
                            {"ok": False, "msg": "正在回放，先停回放再启动"}, 409)
                    if REC is not None and REC.running:
                        return self._json(
                            {"ok": False, "msg": "正在录制，先停止录制再启动"}, 409)
                if key.startswith("viz_"):
                    viz_kill_leftovers(key)
                if p.external_running():
                    return self._json({"ok": False, "conflict": True, "msg":
                                       f"「{p.label}」已经在跑（外部启动的，控制台不记得）。"
                                       f"要重开先点这张卡片的「停止」，或点「清理重复进程」。"}, 409)
                why = action_conflict(p.key)
                if why and self._q().get("force") != "1":
                    return self._json({"ok": False, "msg": why, "conflict": True}, 409)
                # 建图会同时发 /map 和 map→odom；和「加载地图 / 定位」抢同一个槽位，
                # 从动作卡启动时也拦一下（地图页的建图按钮会自动停掉它们）。
                if key in SLAM_ACTION_KEYS and (action_live("loc") or action_live("mapstatic")):
                    return self._json(
                        {"ok": False, "conflict": True,
                         "msg": "先停掉「加载当前地图」和「启动定位」再建图，否则两个 /map、"
                                "两个 map→odom 会打架。也可以直接用地图页的建图按钮（会自动停）。"},
                        409)
                if key in ("loc", "mapstatic") and slam_running_keys():
                    return self._json(
                        {"ok": False, "conflict": True,
                         "msg": "建图还在跑（%s）—— 先「停止建图」再启动它。"
                                % "、".join(slam_running_keys())}, 409)
                if key == "loc":
                    # 可选：?start=x,y,yaw（度）——底盘重启后沿用旧位姿重启，避免 odom 归零把位姿带偏
                    start = (self._q().get("start") or "").strip()
                    if start:
                        try:
                            vals = start.split(",")
                            if len(vals) != 3:
                                raise ValueError
                            [float(v) for v in vals]
                        except ValueError:
                            return self._json({"ok": False,
                                               "msg": "start 要 x,y,yaw（度），例如 1.53,-1.21,-91.7"}, 400)
                    p.cmd = loc_action_cmd(CONFIG["workspace"], start or None)
                ok, msg = vehicle.launch(p.start)
                if ok and key in ("nav", "nav_one", "go", "go_one",
                                  "line_follow", "explorer", "explorer_save"):
                    maybe_blackbox_autostart("nav")
                return self._json({"ok": ok, "msg": msg})
            if path == "/api/cleanup":
                self._refresh_replay()
                if REPLAY is not None and REPLAY.running():
                    return self._json(
                        {"ok": False, "msg": "正在回放：先停回放再清理进程"}, 409)
                dry = self._q().get("dry", "0") == "1"
                killed = cleanup_duplicates(dry=dry)
                for k in killed:
                    print(f"[cleanup] kill pid={k['pid']} {k['cmd']}")
                return self._json({"ok": True, "dry": dry,
                                   "count": len(killed), "killed": killed})
            if path.startswith("/api/stop/"):
                key = path.rsplit("/", 1)[-1]
                p = PROCESSES.get(key)
                if not p:
                    return self._json({"ok": False, "msg": "未知动作"}, 404)
                if p.external_running():
                    ok, msg = p.stop_external()
                else:
                    ok, msg = p.stop()
                killed = 0
                if key.startswith("viz_"):
                    killed = viz_kill_leftovers(key)
                    viz_late_cleanup(key)
                if killed and not ok:
                    ok, msg = True, f"已清理残留进程（{killed} 个特征）"
                return self._json({"ok": ok, "msg": msg})
            if path == "/api/fix_sensor":
                name = self._q().get("name", "imu")
                if name != "imu":
                    return self._json({"ok": False, "msg": "未知传感器"}, 404)
                ok, msg = vehicle.launch(spawn_imu_node)
                return self._json({"ok": ok, "msg": msg})
            if path == "/api/perception/params":
                if PERCEPTION is None:
                    return self._json({"ok": False, "msg": "感知不可用"}, 503)
                q = self._q()
                if q.get("reset") == "1":
                    PERCEPTION.params = dict(RoadPerception.DEFAULTS)
                    return self._json({"ok": True, "params": dict(PERCEPTION.params)})
                return self._json({"ok": True, "params": PERCEPTION.set_params(q)})
            if path == "/api/perception/pub":
                if PERCEPTION is None:
                    return self._json({"ok": False, "msg": "感知不可用"}, 503)
                q = self._q()
                on = q.get("on", "1") not in ("0", "false", "off")
                if on and camera is not None and getattr(camera, "paused", False):
                    return self._json(
                        {"ok": False,
                         "msg": "摄像头已让出，先恢复摄像头再发布 /road_perception"}, 409)
                msg = ""
                if on:
                    tp = PROCESSES.get("traffic")
                    if tp is not None and tp.running():
                        tp.stop()
                        msg = "已停掉出厂的「红绿灯识别」进程（避免两路发布者打架）。"
                PERCEPTION.set_publish(on)
                try:
                    lease = float(q["sec"]) if q.get("sec") else None
                except ValueError:
                    lease = None
                switch_remember("perc_pub", on, lease=lease,
                                src=self.client_address[0])
                if not msg:
                    msg = "网页端开始发布 /road_perception" if on else "已停止发布 /road_perception"
                return self._json({"ok": True, "publish": on, "msg": msg})
            if path == "/api/perception/reset":
                if PERCEPTION is None:
                    return self._json({"ok": False, "msg": "感知不可用"}, 503)
                PERCEPTION.reset_latch()
                return self._json({"ok": True, "msg": "人行道锁定已复位"})
            if path == "/api/guard":
                if not (bridge and bridge.available):
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                q = self._q()
                try:
                    # 空值一律当"没传"（前端状态没回来时输入框可能是空的）
                    dist = float(q["dist"]) if q.get("dist") else None
                    angle = float(q["angle"]) if q.get("angle") else None
                except ValueError:
                    return self._json({"ok": False, "msg": "参数错误"}, 400)
                on = None if "on" not in q else (q["on"] not in ("0", "false", "off"))
                brake = None if "brake" not in q else (q["brake"] not in ("0", "false", "off"))
                try:
                    bpwm = float(q["brake_pwm"]) if q.get("brake_pwm") else None
                    bsec = float(q["brake_sec"]) if q.get("brake_sec") else None
                    lease = float(q["sec"]) if q.get("sec") else None
                except ValueError:
                    return self._json({"ok": False, "msg": "参数错误"}, 400)
                r = bridge.set_guard(
                    on=on, dist=dist, angle=angle,
                    brake=brake, brake_pwm=bpwm, brake_sec=bsec)
                # 回放中改避障/刹车，要立刻同步给 replayd，否则它还用旧阈值
                if (REPLAY is not None and getattr(REPLAY, "is_daemon", False)
                        and REPLAY.running()):
                    try:
                        REPLAY.set_config()
                    except Exception:  # noqa: BLE001
                        pass
                src = self.client_address[0]
                if on is not None:
                    switch_remember("guard", on, lease=lease, src=src,
                                    meta={"dist": r["dist"], "angle": r["angle"]})
                elif dist is not None or angle is not None:
                    switch_remember("guard", r["on"], lease=None, src=src,
                                    meta={"dist": r["dist"], "angle": r["angle"]})
                if brake is not None:
                    switch_remember("brake", brake, lease=lease, src=src,
                                    meta={"brake_pwm": r["brake_pwm"],
                                          "brake_sec": r["brake_sec"]})
                elif bpwm is not None or bsec is not None:
                    switch_remember("brake", r["brake"], lease=None, src=src,
                                    meta={"brake_pwm": r["brake_pwm"],
                                          "brake_sec": r["brake_sec"]})
                return self._json({"ok": True, **r})
            if path == "/api/brake":
                r = self._gate(True, "刹车")
                if r:
                    return r
                if not (bridge and bridge.available):
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                q = self._q()
                try:
                    sec = float(q["sec"]) if "sec" in q else None
                    pwm = float(q["pwm"]) if "pwm" in q else None
                except ValueError:
                    return self._json({"ok": False, "msg": "参数错误"}, 400)
                if ((sec is not None and not 0 <= sec <= 1.5) or
                        (pwm is not None and not math.isfinite(pwm))):
                    return self._json({'ok': False, 'msg': '刹车参数无效'}, 400)
                def brake():
                    bridge.stop_command()
                    return bridge.brake_now(sec, pwm)
                out = vehicle.command(self._driver(), self.headers.get('X-Drive-Seq'),
                                      sec if sec is not None else getattr(bridge, 'brake_sec', .3), brake)
                return self._json({'ok': True, **out})
            if path == "/api/drift/clear":
                if not (bridge and bridge.available):
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                return self._json(bridge.clear_drift())
            if path == "/api/guard_yaw":
                deg = self._q().get("deg", "0")
                if bridge and bridge.available:
                    val = bridge.set_guard_yaw(deg)
                    if (REPLAY is not None
                            and getattr(REPLAY, "is_daemon", False)
                            and REPLAY.running()):
                        try:
                            REPLAY.set_config()
                        except Exception:  # noqa: BLE001
                            pass
                    return self._json({"ok": True, "guard_yaw": val})
                return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
            if path == "/api/trim":
                q = self._q()
                pwm = q.get("pwm") if "pwm" in q else None
                off_pwm = q.get("offset_pwm") if "offset_pwm" in q else None
                deg = q.get("deg") if "deg" in q else None
                ptype = q.get("pwm_type") if "pwm_type" in q else None
                try:
                    if bridge and hasattr(bridge, "set_steer_center"):
                        saved = bridge.set_steer_center(
                            deg=deg, pwm=pwm, offset_pwm=off_pwm, pwm_type=ptype)
                    elif MM is not None:
                        cur, _ = read_steer_center_from_disk()
                        cand = MM.parse_steer_center_update(
                            pwm=pwm, offset_pwm=off_pwm, deg=deg, pwm_type=ptype, cur=cur)
                        saved = MM.save_steer_center(steer_center_file(), cand)
                        if bridge is not None and hasattr(bridge, "set_trim"):
                            bridge.set_trim(saved["deg"])
                    else:
                        raise ValueError("中位模块不可用")
                except ValueError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 400)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": "保存失败：%s" % exc}, 500)
                # 改 trim 会立刻改变正在回放的舵角，算人为干预；同时同步配置给空闲回放服务
                if REPLAY is not None:
                    try:
                        if REPLAY.running():
                            REPLAY.abort("改直行微调", takeover=False)
                        if getattr(REPLAY, "is_daemon", False) and REPLAY.online:
                            REPLAY.set_config()
                    except Exception:  # noqa: BLE001
                        pass
                with _KV_LOCK:
                    _KV_CACHE.pop("nav_steer_comp", None)
                sc = steer_center_snapshot(bridge)
                return self._json({"ok": True, "steer_trim": saved["deg"],
                                   "steer_center": sc})
            if path == "/api/return_comp":
                q = self._q()
                kw = {}
                if "on" in q or "enabled" in q:
                    kw["enabled"] = q.get("on") if "on" in q else q.get("enabled")
                if "pwm" in q or "kick_pwm" in q:
                    kw["kick_pwm"] = q.get("pwm") if "pwm" in q else q.get("kick_pwm")
                if "move_sec" in q:
                    kw["move_sec"] = q.get("move_sec")
                if "stop_sec" in q:
                    kw["stop_sec"] = q.get("stop_sec")
                if "min_turn_deg" in q:
                    kw["min_turn_deg"] = q.get("min_turn_deg")
                if "reverse_servo_pwm" in q:
                    kw["reverse_servo_pwm"] = q.get("reverse_servo_pwm")
                try:
                    if bridge and hasattr(bridge, "set_steer_return"):
                        bridge.set_steer_return(**kw)
                    elif MM is not None and hasattr(MM, "save_steer_return"):
                        cur, _ = read_steer_return_from_disk()
                        cur.update({k: v for k, v in kw.items() if v is not None})
                        MM.save_steer_return(steer_return_file(), cur)
                    else:
                        raise ValueError("回正补偿模块不可用")
                except ValueError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 400)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": "保存失败：%s" % exc}, 500)
                if (REPLAY is not None and getattr(REPLAY, "is_daemon", False)
                        and REPLAY.online):
                    try:
                        REPLAY.set_config()
                    except Exception:  # noqa: BLE001
                        pass
                return self._json({"ok": True,
                                   "steer_return": steer_return_snapshot(bridge)})
            if path == "/api/trim/probe_driver":
                if PRESETS is None or not hasattr(PRESETS, "probe_driver_params"):
                    return self._json({"ok": False, "msg": "preset_apply.py 不可用"}, 503)
                try:
                    res = PRESETS.probe_driver_params(CONFIG["workspace"], save=True)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": "探查驱动失败：%s" % exc}, 500)
                if bridge is not None and hasattr(bridge, "_driver_probe"):
                    with bridge._lock:
                        bridge._driver_probe = dict(res)
                    if res.get("type") in ("integer", "double"):
                        bridge._load_steer_center()
                return self._json({**res, "steer_center": steer_center_snapshot(bridge)})
            if path == "/api/steer/preview":
                r = self._gate(True, "舵机中位预览")
                if r:
                    return r
                if RACE.get("mode") or RACE.get("running"):
                    return self._json({"ok": False, "msg": "比赛流程运行中，禁止预览"}, 409)
                self._refresh_replay()
                if REPLAY is not None and REPLAY.running():
                    return self._json({"ok": False, "msg": "正在回放动作，禁止预览"}, 409)
                if FOLLOW is not None and FOLLOW.running():
                    return self._json({"ok": False, "msg": "正在循迹，禁止预览"}, 409)
                if REC is not None and REC.running:
                    return self._json({"ok": False, "msg": "正在录制，禁止预览"}, 409)
                if bridge and hasattr(bridge, "nav_state") and bridge.nav_state().get("active"):
                    return self._json({"ok": False, "msg": "单点导航执行中，禁止预览"}, 409)
                if not (bridge and bridge.available):
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                if not hasattr(bridge, "start_steer_preview"):
                    return self._json({"ok": False, "msg": "预览接口不可用"}, 503)
                q = self._q()
                vals = [k for k in ("pwm", "offset_pwm", "deg") if k in q]
                if len(vals) != 1:
                    return self._json({"ok": False, "msg": "请传 pwm / offset_pwm / deg 中的一个"}, 400)
                try:
                    if "pwm" in q:
                        pwm_v = (MM._parse_strict_int(q["pwm"], "pwm")
                                 if MM is not None else int(q["pwm"]))
                    elif "offset_pwm" in q:
                        off_v = (MM._parse_strict_int(q["offset_pwm"], "offset_pwm")
                                 if MM is not None else int(q["offset_pwm"]))
                        pwm_v = 1500 + off_v
                    else:
                        d_v = (MM._parse_strict_float(q["deg"], "deg")
                               if MM is not None else float(q["deg"]))
                        if abs(d_v) > 36.0:
                            raise ValueError("deg 超出 ±36°")
                        pwm_v = int(round(1500.0 - d_v * 2000.0 / 180.0))
                    sec_v = (MM._parse_strict_float(q.get("sec", 0.8), "sec")
                             if MM is not None else float(q.get("sec", 0.8)))
                    out = vehicle.command(self._driver(), self.headers.get('X-Drive-Seq'), min(2., sec_v),
                                          lambda: bridge.start_steer_preview(pwm_v, sec=sec_v), preview=True)
                    return self._json({"ok": True, **out})
                except ValueError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 400)
                except RuntimeError as exc:
                    return self._json({"ok": False, "msg": str(exc)}, 409)
            if path == "/api/steer/preview/stop":
                vehicle.end_preview(self._driver())
                return self._json({"ok": True})
            if path == "/api/steer_limits":
                q = self._q()
                lim = set_steer_limits(q.get("left"), q.get("right"))
                sc = steer_center_snapshot(bridge)
                lo, hi = steer_ang_range(sc["deg"])
                if (REPLAY is not None and getattr(REPLAY, "is_daemon", False)
                        and REPLAY.online):
                    try:
                        REPLAY.set_config()
                    except Exception:  # noqa: BLE001
                        pass
                return self._json({"ok": True, "limits": lim,
                                   "ang_min": lo, "ang_max": hi,
                                   "center_ang": sc["center_ang"],
                                   "effective_left_deg": sc["effective_left_deg"],
                                   "effective_right_deg": sc["effective_right_deg"]})
            if path == "/api/nav_steer_comp":
                if NSC is None:
                    return self._json(
                        {"ok": False,
                         "msg": "nav_steer_comp.py 未部署：%s" % (NSC_ERROR or "")}, 503)
                q = self._q()
                cur, _ = NSC.load_config(nav_comp_file())
                raw = dict(cur)
                if "enabled" in q:
                    raw["enabled"] = str(q["enabled"]).strip().lower() not in (
                        "0", "false", "off", "no", "")
                for key, qk in (("left_pwm_per_rad_s", "left"),
                                ("right_pwm_per_rad_s", "right"),
                                ("left_max_pwm", "left_max"),
                                ("right_max_pwm", "right_max"),
                                ("center_offset_pwm", "center")):
                    if qk in q:
                        raw[key] = q[qk]
                try:
                    norm = NSC.normalize(raw)
                    neutral_pwm = int(steer_center_snapshot(bridge)["neutral_servo_pwm"])
                    if neutral_pwm != 1500 and abs(float(norm.get("center_offset_pwm", 0.0))) > 1e-6:
                        return self._json(
                            {"ok": False,
                             "msg": "已设置统一中位补偿（neutral_servo_pwm=%d），"
                                    "Nav2 center_offset_pwm 必须为 0，避免双重补偿" % neutral_pwm},
                            400)
                    cfg = NSC.save_config(nav_comp_file(), norm)
                except Exception as exc:  # noqa: BLE001
                    return self._json({"ok": False, "msg": "配置无效：%s" % exc}, 400)
                with _KV_LOCK:
                    _KV_CACHE.pop("nav_steer_comp", None)
                print("[navcomp] web 更新 -> %s" % json.dumps(cfg, ensure_ascii=False),
                      flush=True)
                return self._json({"ok": True, "comp": read_nav_comp()})
            if path == "/api/safety":
                q = self._q()
                on = q.get("on", "1") not in ("0", "false", "off")
                lease = None
                if "lease" in q or "sec" in q:
                    try:
                        lease = float(q.get("lease", q.get("sec")))
                    except (TypeError, ValueError):
                        lease = None
                if bridge and bridge.available:
                    bridge.set_safety(on, self.client_address[0], lease_sec=lease)
                    try:
                        lk = bridge.lock_state()
                    except Exception:  # noqa: BLE001
                        lk = {}
                    effective = float(lk.get("lease_sec") or 0)
                    switch_remember("safety", on,
                                    lease=(0 if on else effective),
                                    src=self.client_address[0])
                    print(f"[safety] 安全锁 -> {'开' if on else '关'}"
                          + ("" if on or not effective else "（%d 分钟后自动上锁）"
                             % int(effective // 60))
                          + f"（来自 {self.client_address[0]}）",
                          flush=True)
                    return self._json({"ok": True, "safety": on,
                                       "lease_left": lk.get("lease_left"),
                                       "lease_sec": effective,
                                       "manual": bool(lk.get("manual"))})
                return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
            if path == "/api/jog":
                r = self._gate(True, "点动")
                if r:
                    return r
                q = self._q()
                if not (bridge and bridge.available):
                    return self._json({"ok": False, "msg": "遥控不可用"}, 503)
                try:
                    ms = int(q.get("ms", 600))
                    spd = float(q.get("spd", 40))
                except ValueError:
                    return self._json({"ok": False, "msg": "参数错误"}, 400)
                ms = max(100, min(2000, ms))
                lin = 1500.0 + (spd if q.get("dir", "fwd") == "fwd" else -spd)
                if not math.isfinite(lin):
                    raise ValueError('点动速度无效')
                def jog():
                    note_teleop(lin, 90.0, self.client_address[0], 'jog')
                    if hasattr(bridge, 'note_client_ip'):
                        bridge.note_client_ip(self.client_address[0])
                    if hasattr(bridge, 'jog_command'):
                        bridge.jog_command(lin, 90.0, ms / 1000.0)
                    else:
                        bridge.set_command(lin, 90.0)
                        threading.Timer(ms / 1000.0, bridge.stop_command).start()
                vehicle.command(self._driver(), self.headers.get('X-Drive-Seq'), ms / 1000.0, jog)
                return self._json({"ok": True, "ms": ms, "lin": lin})
            if path == "/api/offsets":
                q = self._q()
                if not (bridge and bridge.available):
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                vals = {
                    "front": q.get("front", q.get("f")),
                    "rear": q.get("rear", q.get("r")),
                    "left": q.get("left", q.get("l")),
                    "right": q.get("right", q.get("b")),
                }
                off = bridge.set_offsets(vals)
                if (REPLAY is not None and getattr(REPLAY, "is_daemon", False)
                        and REPLAY.running()):
                    try:
                        REPLAY.set_config()
                    except Exception:  # noqa: BLE001
                        pass
                return self._json({"ok": True, "off": off})
            if path == "/api/offsets/cal":
                if not (bridge and bridge.available):
                    return self._json({"ok": False, "msg": "ROS 不可用"}, 503)
                side = self._q().get("side", "front")
                actual = self._q().get("actual", "0")
                val, err = bridge.cal_offset(side, actual)
                if err:
                    return self._json({"ok": False, "msg": err}, 400)
                return self._json({"ok": True, "side": side, "off": val,
                                   "off_all": dict(bridge.off)})
            if path == "/api/near":
                if NEARFIELD is None:
                    return self._json({"ok": False, "msg": "摄像头不可用"}, 503)
                q = self._q()
                if q.get("learn") in ("1", "true"):
                    n = NEARFIELD.learn()
                    return self._json({"ok": True, "learning": n,
                                       "near": NEARFIELD.status()})
                en = q.get("enable")
                thr = q.get("thr")
                if en is not None or thr is not None:
                    st = NEARFIELD.set_cfg(
                        enable=(None if en is None
                                else en not in ("0", "false", "off")),
                        thr=(None if thr in (None, "") else thr))
                    if en is not None:
                        try:
                            lease = float(q["sec"]) if q.get("sec") else None
                        except ValueError:
                            lease = None
                        switch_remember("near", st.get("enable"), lease=lease,
                                        src=self.client_address[0],
                                        meta={"thr": st.get("thr")})
                    elif thr is not None:
                        switch_remember("near", st.get("enable"), lease=None,
                                        src=self.client_address[0],
                                        meta={"thr": st.get("thr")})
                    return self._json({"ok": True, "near": st})
                return self._json({"ok": True, "near": NEARFIELD.status()})
            if path == "/api/notice":
                q = self._q()
                # _q() 已经做过 URL 解码；这里不要再 unquote 一次
                return self._json(push_notice(
                    q.get("msg", ""),
                    q.get("level", "info")))
            if path == "/api/notice/ack":
                return self._json(ack_notice())
            if path == "/api/switches":
                if SWITCHES is None:
                    return self._json({"ok": False, "msg": "运行开关未初始化"}, 503)
                q = self._q()
                host = self.client_address[0]
                if q.get("reset") in ("1", "true", "on"):
                    snap = SWITCHES.reset_all()
                    return self._json({"ok": True, "switches": snap})
                name = q.get("name", "")
                if name not in SWITCH_DEFAULTS:
                    return self._json({"ok": False, "msg": "未知开关"}, 400)
                if name in ("remote", "viz", "term"):
                    if not self._origin_ok():
                        return self._json({"ok": False, "msg": "来源不被信任"}, 403)
                    if host in ("127.0.0.1", "::1"):
                        return self._json(
                            {"ok": False,
                             "msg": "这个开关只能人在浏览器上点"}, 403)
                if "on" not in q:
                    return self._json({"ok": False, "msg": "缺少 on"}, 400)
                on = q.get("on") not in ("0", "false", "off")
                try:
                    lease = float(q["sec"]) if "sec" in q else None
                except ValueError:
                    return self._json({"ok": False, "msg": "sec 不是数字"}, 400)
                meta = {}
                try:
                    if name == "guard":
                        for k in ("dist", "angle"):
                            if q.get(k):
                                meta[k] = float(q[k])
                        if not meta and bridge is not None:
                            meta = {"dist": bridge.guard_dist,
                                    "angle": bridge.guard_angle}
                    elif name == "brake":
                        if q.get("brake_pwm"):
                            meta["brake_pwm"] = float(q["brake_pwm"])
                        if q.get("brake_sec"):
                            meta["brake_sec"] = float(q["brake_sec"])
                        if not meta and bridge is not None:
                            meta = {"brake_pwm": bridge.brake_pwm,
                                    "brake_sec": bridge.brake_sec}
                    elif name == "near" and q.get("thr"):
                        meta["thr"] = float(q["thr"])
                except ValueError:
                    return self._json({"ok": False, "msg": "参数错误"}, 400)
                st = SWITCHES.apply_and_remember(
                    name, on, lease=lease, src=host, meta=(meta or None))
                return self._json({"ok": True, "switch": st,
                                   "switches": SWITCHES.snapshot()})
            if path == "/api/remote":
                # 只有"非本机客户端"（人在浏览器上）能开关；助手 ssh 进来是 127.0.0.1，改不了
                host = self.client_address[0]
                if host in ("127.0.0.1", "::1"):
                    print(f"[remote] 拒绝来自 {host} 的开关请求（只有人能开）",
                          flush=True)
                    return self._json(
                        {"ok": False,
                         "msg": "这个开关只能人在浏览器上点（远程/本机 ssh 改不了）"},
                        403)
                q = self._q()
                on = q.get("on", "0") not in ("0", "false", "off")
                try:
                    sec = float(q["sec"]) if "sec" in q else None
                except ValueError:
                    sec = None
                return self._json({"ok": True, **set_remote(on, sec, src=host)})
            if path == "/api/viz/publish":
                # 和「允许远程动作」一样：只有非本机客户端（浏览器上的人）能开关
                host = self.client_address[0]
                if host in ("127.0.0.1", "::1"):
                    print(f"[viz] 拒绝来自 {host} 的发布授权请求（只有人能开）",
                          flush=True)
                    return self._json(
                        {"ok": False,
                         "msg": "这个开关只能人在浏览器上点（远程/本机 ssh 改不了）"},
                        403)
                q = self._q()
                on = q.get("on", "0") not in ("0", "false", "off")
                try:
                    sec = float(q["sec"]) if "sec" in q else None
                except ValueError:
                    sec = None
                return self._json({"ok": True, **set_viz_publish(on, sec, src=host)})
            if path == "/api/term/enable":
                # 和「允许远程动作 / 浏览器发布」一样：只有人在浏览器上能开
                if not self._origin_ok():
                    return self._json({"ok": False, "msg": "来源不被信任"}, 403)
                host = self.client_address[0]
                if host in ("127.0.0.1", "::1"):
                    term_log("拒绝本机 ssh 开启终端", host)
                    return self._json(
                        {"ok": False,
                         "msg": "这个开关只能人在浏览器上点（远程/本机 ssh 改不了）"},
                        403)
                q = self._q()
                on = q.get("on", "0") not in ("0", "false", "off")
                forever = q.get("forever", "0") not in ("0", "false", "off")
                try:
                    sec = float(q["sec"]) if "sec" in q else None
                except ValueError:
                    sec = None
                return self._json(
                    {"ok": True, **set_term_allow(on, sec, forever, host)})
            if path == "/api/term/quickcmds":
                if not self._origin_ok():
                    return self._json({"ok": False, "msg": "来源不被信任"}, 403)
                obj = self._json_body()
                if obj is None:
                    return self._json({"ok": False, "msg": "请求内容不是 JSON"}, 400)
                try:
                    if obj.get("reset"):
                        try:
                            os.remove(TERM_QUICK_FILE)
                        except OSError:
                            pass
                        clean = load_quickcmds()
                    else:
                        clean = save_quickcmds(obj)
                except (OSError, ValueError) as exc:
                    return self._json({"ok": False, "msg": "保存失败：%s" % exc}, 400)
                term_log("快速命令已更新（%d 组）" % len(clean["groups"]),
                         self.client_address[0])
                return self._json({"ok": True, **clean})
            if path == "/api/term/session/new":
                if not self._origin_ok():
                    return self._json({"ok": False, "msg": "来源不被信任"}, 403)
                if not term_allowed():
                    return self._json({"ok": False, "msg": "终端未授权"}, 403)
                q = self._q()
                name, msg = term_new_session(q.get("cols"), q.get("rows"))
                term_log("新建会话：%s" % msg, self.client_address[0])
                return self._json({"ok": bool(name), "name": name, "msg": msg,
                                   "sessions": term_sessions()})
            if path == "/api/term/session/kill":
                if not self._origin_ok():
                    return self._json({"ok": False, "msg": "来源不被信任"}, 403)
                name = self._q().get("name") or TERM_SESSION
                ok, msg = term_kill_session(name)
                term_log("结束会话：%s" % msg, self.client_address[0])
                return self._json({"ok": ok, "msg": msg})
            if path == "/api/teleop":
                q = self._q()
                try:
                    lin = float(q.get("lin", 1500))
                    ang = float(q.get("ang", 90))
                except ValueError:
                    return self._json({"ok": False, "msg": "参数错误"}, 400)
                if not (math.isfinite(lin) and math.isfinite(ang)):
                    return self._json({"ok": False, "msg": "参数不是有限数字"}, 400)
                # 中值(停车)永远放行；会让车动的才过闸门
                moving = not (abs(lin - 1500.0) <= 1.0 and abs(ang - 90.0) <= 1.0)
                r = self._gate(moving, "遥控")
                if r:
                    return r
                if bridge and bridge.available:
                    if moving:
                        def drive():
                            if hasattr(bridge, 'note_client_ip'):
                                bridge.note_client_ip(self.client_address[0])
                            bridge.set_command(lin, ang)
                        vehicle.command(self._driver(), self.headers.get('X-Drive-Seq'), 0, drive)
                    else:
                        return self._release_drive()
                    note_teleop(lin, ang, self.client_address[0], 'teleop')
                    return self._json({"ok": True,
                                       "lock": bridge.lock_state()})
                return self._json({"ok": False, "msg": "遥控不可用"}, 503)
            return self._json({"ok": False, "msg": "not found"}, 404)

    return Handler


# ---------------------------------------------------------------------------
# 运行开关：启动恢复 + 到期看门狗
# ---------------------------------------------------------------------------
def init_runtime_switches(bridge, camera):
    """注册每个开关的“应用到 live 状态”回调；必须在 bridge/感知/摄像头创建之后调用。"""
    global SWITCHES
    st = SwitchStore(runtime_switches_file())
    fresh = not os.path.exists(st.path)

    def apply_safety(on, item):
        if bridge is None:
            return
        if on and not getattr(bridge, "safety", True) and hasattr(bridge, "force_relock"):
            bridge.force_relock()
        elif hasattr(bridge, "restore_safety"):
            bridge.restore_safety(on, item)
        else:
            bridge.set_safety(on, item.get("src"), lease_sec=0)

    def apply_guard(on, item):
        if bridge is None:
            return
        meta = item.get("meta") or {}
        bridge.set_guard(on=on, dist=meta.get("dist"), angle=meta.get("angle"))

    def apply_brake(on, item):
        if bridge is None:
            return
        meta = item.get("meta") or {}
        bridge.set_guard(brake=on,
                         brake_pwm=meta.get("brake_pwm"),
                         brake_sec=meta.get("brake_sec"))

    def apply_near(on, item):
        if NEARFIELD is None:
            return
        meta = item.get("meta") or {}
        NEARFIELD.set_cfg(enable=on, thr=meta.get("thr"))

    def apply_remote(on, item):
        until = float(item.get("until") or 0)
        if until > 0:
            left = max(0.0, until - time.time())
            _remote_apply(on, sec=max(60.0, left), forever=False)
            with REMOTE_LOCK["lock"]:
                REMOTE_LOCK["until"] = until
                REMOTE_LOCK["sec"] = max(60.0, left)
        else:
            _remote_apply(on, sec=0, forever=True)

    def apply_viz(on, item):
        until = float(item.get("until") or 0)
        if until > 0:
            left = max(0.0, until - time.time())
            _viz_apply(on, sec=max(30.0, left), forever=False)
            _viz_write_until(until)
        else:
            _viz_apply(on, sec=0, forever=True)

    def apply_term(on, item):
        until = float(item.get("until") or 0)
        if until > 0:
            left = max(0.0, until - time.time())
            _term_apply(on, sec=max(60.0, left), forever=False)
            with TERM["lock"]:
                TERM["until"] = until
                TERM["sec"] = max(60.0, left)
            _term_save_auth()
        else:
            _term_apply(on, sec=0, forever=True)
            _term_save_auth()

    def apply_loc(on, item):
        loc_hold_apply(on)

    def apply_camera(on, item):
        if camera is None:
            return
        vm = getattr(bridge, 'vehicle', None)
        if on and vm and vm.task.alive():
            return
        try:
            if on:
                camera.resume()
            else:
                camera.pause()
        except Exception as exc:  # noqa: BLE001
            print("[switch] 摄像头恢复失败：%s" % exc, flush=True)

    def apply_perc(on, item):
        if PERCEPTION is None:
            return
        if on and camera is not None and getattr(camera, "paused", False):
            print("[switch] 摄像头已让出，/road_perception 发布不恢复", flush=True)
            switch_remember("perc_pub", False, lease=0)
            return
        try:
            PERCEPTION.set_publish(on)
        except Exception as exc:  # noqa: BLE001
            print("[switch] 感知发布恢复失败：%s" % exc, flush=True)

    def apply_race(on, item):
        race_set_mode(on)

    def apply_gui(on, item):
        def run():
            try:
                cur = gui_state()
                state = cur.get("state")
                if state is None:
                    return
                if on and state == "active":
                    return
                if (not on) and state in ("inactive", "failed"):
                    return
                ok, msg = set_gui(bool(on))
                print("[switch] 桌面恢复 -> %s：%s"
                      % ("开" if on else "关", msg), flush=True)
                if not ok:
                    try:
                        actual = gui_state().get("active")
                    except Exception:  # noqa: BLE001
                        actual = None
                    if actual is not None:
                        switch_remember("gui", bool(actual), lease=0)
            except Exception as exc:  # noqa: BLE001
                print("[switch] 桌面恢复失败：%s" % exc, flush=True)
        threading.Thread(target=run, daemon=True).start()

    st.register("safety", apply_safety)
    st.register("guard", apply_guard)
    st.register("brake", apply_brake)
    st.register("near", apply_near)
    st.register("remote", apply_remote)
    st.register("viz", apply_viz)
    st.register("term", apply_term)
    st.register("loc_hold", apply_loc)
    st.register("camera", apply_camera)
    st.register("perc_pub", apply_perc)
    st.register("race", apply_race)
    st.register("gui", apply_gui)
    if fresh:
        _seed_legacy_switches(st)
    SWITCHES = st
    return st


def _seed_legacy_switches(st):
    """第一次升级到统一开关表时，把旧文件里的状态搬进来，避免升级后“全回默认”。"""
    # 视觉近障：nearfield.json
    try:
        with open(os.path.join(CONFIG.get("workspace", "."), "nearfield.json"),
                  "r", encoding="utf-8") as fh:
            d = json.load(fh)
        st.remember("near", bool(d.get("enable", False)), lease=0,
                    meta={"thr": float(d.get("thr", 0.85))})
    except (OSError, ValueError, TypeError):
        pass
    # 终端授权：旧 /tmp 文件已经在 import 时读进 TERM
    try:
        ts = term_state()
        if ts.get("allow"):
            st.remember("term", True,
                        lease=(0 if ts.get("forever") else float(ts.get("left") or 0)))
    except Exception:  # noqa: BLE001
        pass
    # 浏览器发布：~/.racecar-viz/publish_until
    try:
        vs = viz_publish_state()
        if vs.get("allow"):
            st.remember("viz", True,
                        lease=(0 if vs.get("forever") else float(vs.get("left") or 0)))
    except Exception:  # noqa: BLE001
        pass
    # 定位保持：/tmp/loc_hold
    try:
        if os.path.exists(LOC_HOLD_FILE):
            st.remember("loc_hold", True, lease=0)
    except OSError:
        pass
    # 桌面：按当前真实状态记一次，避免升级后把“已经关掉的桌面”又打开
    try:
        gs = gui_state()
        if gs.get("active") is False:
            st.remember("gui", False, lease=0)
    except Exception:  # noqa: BLE001
        pass


def restore_runtime_switches():
    global SWITCHES_STARTUP_RESTORED
    if SWITCHES is None:
        return []
    changed = SWITCHES.restore()
    SWITCHES_STARTUP_RESTORED = changed
    if changed:
        parts = []
        for it in changed:
            if it.get("manual"):
                tail = "直到手动"
            elif it.get("left"):
                tail = fmt_left(it["left"])
            else:
                tail = "—"
            parts.append("%s=%s(%s)"
                         % (it["label"], "开" if it["on"] else "关", tail))
        msg = "本次启动恢复了上次的开关：" + "，".join(parts)
        print("[switch] " + msg, flush=True)
        try:
            push_notice(msg, "warn")
        except Exception:  # noqa: BLE001
            pass
    return changed


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def console_payload():
    """给 blackboxd / replayd 的网页内部状态（5 Hz，纯缓存，不扫 /proc）。"""
    b = BRIDGE
    lock = {}
    try:
        lock = b.lock_state() if b is not None and b.available else {}
    except Exception:  # noqa: BLE001
        lock = {}
    near = None
    near_blocked = False
    if NEARFIELD is not None:
        try:
            near = NEARFIELD.status()
            near_blocked = bool(NEARFIELD.blocks())
        except Exception:  # noqa: BLE001
            near = None
    replay = {}
    if REPLAY is not None:
        try:
            replay = REPLAY.status(light=True)
        except Exception:  # noqa: BLE001
            replay = {}
    try:
        running_procs = [p.key for p in PROCESSES.values() if p.running()]
    except Exception:  # noqa: BLE001
        running_procs = []
    try:
        follow_running = bool(FOLLOW is not None and FOLLOW.running())
    except Exception:  # noqa: BLE001
        follow_running = False
    nav = {}
    try:
        nav = b.nav_state() if b is not None and b.available else {}
    except Exception:  # noqa: BLE001
        nav = {}
    blocked = getattr(b, "_guard", None) if b is not None else None
    sc = steer_center_snapshot(b)
    return {
        "t": round(time.time(), 2),
        "safety": bool(getattr(b, "safety", False)),
        "latched": bool(lock.get("latched")),
        "capped": bool(lock.get("capped")),
        "script_mode": bool(lock.get("script_mode")),
        "steer_trim": sc["deg"],
        "neutral_servo_pwm": sc["neutral_servo_pwm"],
        "offset_pwm": sc["offset_pwm"],
        "steer_config_version": sc["config_version"],
        "guard": {
            "on": bool(getattr(b, "guard", False)),
            "dist": getattr(b, "guard_dist", None),
            "angle": getattr(b, "guard_angle", None),
            "off": dict(getattr(b, "off", {}) or {}),
            "blocked": (dict(blocked) if isinstance(blocked, dict) else None),
        },
        "brake_active": bool(b is not None
                             and time.monotonic() < getattr(b, "_brake_until", 0.0)),
        "near": near,
        "near_blocked": near_blocked,
        "rec_running": bool(REC is not None and getattr(REC, "running", False)),
        "race_mode": bool(RACE.get("mode")),
        "race_running": bool(RACE.get("running")),
        "follow_running": follow_running,
        "nav_state": nav.get("state"),
        "nav_remaining": nav.get("distance_remaining"),
        "replay": replay,
        "procs": running_procs,
    }


def console_publish_loop():
    while True:
        try:
            if BRIDGE is not None and BRIDGE.available:
                BRIDGE.publish_console(
                    json.dumps(console_payload(), ensure_ascii=False))
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.2)


def setup_replay_service(bridge):
    """按 --replay-service 决定用常驻 replayd 还是进程内回放。"""
    global REPLAY
    if TR is None:
        print("[replay] teleop_record 不可用，回放关闭：%s" % TR_ERROR, flush=True)
        return
    mode = str(CONFIG.get("replay_service") or "auto").lower()
    local = TR.ReplayPlayer(bridge, max_sec=CONFIG["replay_max_sec"],
                            pause_max_sec=CONFIG["replay_pause_max_sec"])
    script_dir = os.path.dirname(os.path.abspath(__file__))
    daemon = HttpDaemon("replayd", CONFIG["replayd_url"], script_dir,
                        "replay_start.sh", "replay_restart.sh")
    if mode == "local":
        REPLAY = local
        print("[replay] 进程内回放（--replay-service=local，网页重启会中断）",
              flush=True)
        return
    if CONFIG.get("daemon_autostart", True):
        ok, msg = daemon.ensure(wait=5.0)
        if not ok:
            print("[replay] 常驻回放服务没起来：%s" % msg, flush=True)
    online = daemon.health()
    if mode == "daemon" or online:
        REPLAY = ReplayProxy(bridge, daemon,
                             max_sec=CONFIG["replay_max_sec"],
                             pause_max_sec=CONFIG["replay_pause_max_sec"])
        print("[replay] 常驻回放服务 %s（%s）"
              % ("在线" if online else "离线，可在网页里启动",
                 CONFIG["replayd_url"]), flush=True)
    else:
        REPLAY = local
        print("[replay] 常驻回放服务不可用，回退到进程内回放（网页重启会中断）",
              flush=True)


def setup_blackbox_service():
    global BLACKBOX
    script_dir = os.path.dirname(os.path.abspath(__file__))
    daemon = HttpDaemon("blackboxd", CONFIG["blackboxd_url"], script_dir,
                        "blackbox_start.sh", "blackbox_restart.sh")
    if CONFIG.get("daemon_autostart", True):
        ok, msg = daemon.ensure(wait=5.0)
        if not ok:
            print("[blackbox] 常驻黑匣子没起来：%s" % msg, flush=True)
    BLACKBOX = BlackboxProxy(daemon, blackbox_dir())
    print("[blackbox] 黑匣子服务 %s（%s）"
          % ("在线" if daemon.health() else "离线，可在网页里启动",
             CONFIG["blackboxd_url"]), flush=True)


def main():
    ap = argparse.ArgumentParser(description="Racecar 车端 Web 控制台")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8088)
    ap.add_argument("--workspace", default=os.path.expanduser("~/racecar"))
    ap.add_argument("--camera", type=int, default=20)
    ap.add_argument("--camera-device", default="",
                    help="摄像头设备路径；留空则自动查找 icSpring 摄像头")
    ap.add_argument("--camera-width", type=int, default=640)
    ap.add_argument("--camera-height", type=int, default=480)
    ap.add_argument("--no-camera", action="store_true")
    ap.add_argument("--teleop-topic", default="/teleop_cmd_vel")
    ap.add_argument("--map-max-px", type=int, default=1000)
    ap.add_argument("--max-move-seconds", type=float, default=1.5,
                    help="安全锁开启时，单次连续运动的最长秒数（默认 1.5）")
    ap.add_argument("--cmd-timeout", type=float, default=0.3,
                    help="看门狗：多久没收到新指令就回中值（默认 0.3 秒；越小越『松手即停』）")
    ap.add_argument("--reverse-boost", type=float, default=80.0,
                    help="倒车起步补偿幅度(PWM)，把刚起步的倒车再压低这么多帮它起步；0 关闭")
    ap.add_argument("--reverse-boost-seconds", type=float, default=0.3,
                    help="倒车起步补偿持续秒数")
    ap.add_argument("--discovery-port", type=int, default=45678)
    ap.add_argument("--ssh-port", type=int, default=22)
    ap.add_argument("--recordings-dir", default="",
                    help="录制文件目录；留空 = <workspace>/recordings")
    ap.add_argument("--record-max-sec", type=float, default=300.0,
                    help="单次录制上限（秒，默认 300）")
    ap.add_argument("--replay-max-sec", type=float, default=120.0,
                    help="单次回放总时长上限（秒，默认 120）")
    ap.add_argument("--replay-pause-max-sec", type=float, default=60.0,
                    help="回放遇障/手动暂停最长等待（秒，默认 60）")
    ap.add_argument("--replay-service", choices=("auto", "daemon", "local"),
                    default="auto",
                    help="回放服务：auto=有常驻服务就用它，daemon=强制常驻，"
                         "local=进程内回放（回退用）")
    ap.add_argument("--replayd-url", default="http://127.0.0.1:8791")
    ap.add_argument("--blackboxd-url", default="http://127.0.0.1:8792")
    ap.add_argument("--blackbox-dir", default="",
                    help="黑匣子目录；留空 = <workspace>/blackbox")
    ap.add_argument("--no-daemon-autostart", action="store_true",
                    help="不自动拉起 replayd / blackboxd（只连接已有服务）")
    ap.add_argument("--no-discovery", action="store_true")
    ap.add_argument("--kill-on-exit", action="store_true",
                    help="退出时一并停掉由本服务启动的程序（默认不停，便于只重启界面）")
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    CONFIG["workspace"] = os.path.abspath(os.path.expanduser(args.workspace))
    CONFIG["http_port"] = args.port
    CONFIG["camera_index"] = args.camera
    CONFIG["camera_width"] = args.camera_width
    CONFIG["camera_height"] = args.camera_height
    CONFIG["camera_enabled"] = not args.no_camera
    CONFIG["teleop_topic"] = args.teleop_topic
    CONFIG["map_max_px"] = args.map_max_px
    CONFIG["max_move_seconds"] = max(0.0, args.max_move_seconds)
    CONFIG["cmd_timeout"] = max(0.05, args.cmd_timeout)
    CONFIG["reverse_boost"] = max(0.0, args.reverse_boost)
    CONFIG["reverse_boost_seconds"] = max(0.0, args.reverse_boost_seconds)
    CONFIG["discovery_port"] = args.discovery_port
    CONFIG["ssh_port"] = args.ssh_port
    CONFIG["ui_file"] = os.path.join(here, "racecar_ui.html")
    CONFIG["recordings_dir"] = (os.path.abspath(os.path.expanduser(args.recordings_dir))
                                if args.recordings_dir else "")
    CONFIG["record_max_sec"] = max(10.0, args.record_max_sec)
    CONFIG["replay_max_sec"] = max(5.0, args.replay_max_sec)
    CONFIG["replay_pause_max_sec"] = max(5.0, args.replay_pause_max_sec)
    CONFIG["replay_service"] = args.replay_service
    CONFIG["replayd_url"] = args.replayd_url.rstrip("/")
    CONFIG["blackboxd_url"] = args.blackboxd_url.rstrip("/")
    CONFIG["blackbox_dir"] = (os.path.abspath(os.path.expanduser(args.blackbox_dir))
                              if args.blackbox_dir else "")
    CONFIG["daemon_autostart"] = not args.no_daemon_autostart
    load_steer_limits()

    global PROCESSES, PERCEPTION, CAMERA, NEARFIELD, FOLLOW, REC, REPLAY, BLACKBOX, BRIDGE
    PROCESSES = build_actions(CONFIG["workspace"])
    FOLLOW = ManagedProcess(
        "follow", "循迹跑车",
        [sys.executable, "-u", os.path.join(scripts_dir(), "waypoint_follower.py")],
        "由地图页「跑车」卡片启动（这条只是占位命令）",
        sig="waypoint_follower.py")
    NEARFIELD = NearField()

    camera = None
    if CONFIG["camera_enabled"]:
        device = resolve_camera_device(args.camera_device, args.camera)
        CONFIG["camera_device"] = str(device)
        camera = CameraStream(device, args.camera_width, args.camera_height)

    bridge = RosBridge(CONFIG["teleop_topic"])

    if TR is not None:
        REC = TR.TeleopRecorder(max_sec=CONFIG["record_max_sec"])
        setup_replay_service(bridge)
        threading.Thread(target=record_autosave_loop, daemon=True).start()
        print("[rec] 录制/回放就绪：目录 %s，录制上限 %.0fs，回放上限 %.0fs"
              % (recordings_dir(), CONFIG["record_max_sec"],
                 CONFIG["replay_max_sec"]), flush=True)
    else:
        print("[rec] 录制/回放关闭：%s" % (TR_ERROR or "缺 teleop_record.py"),
              flush=True)

    setup_blackbox_service()

    CAMERA = camera
    PERCEPTION = RoadPerception(bridge=bridge, camera=camera)
    # 视觉近障默认先别拦（要现场验证过再开），可在遥控页勾选
    if NEARFIELD is not None:
        NEARFIELD.load()

    # ---- 运行开关：先按默认值安全启动，再恢复上次未到期的状态 ----
    BRIDGE = bridge
    init_runtime_switches(bridge, camera)
    restore_runtime_switches()

    threading.Thread(target=sensor_watchdog, args=(bridge,), daemon=True).start()
    threading.Thread(target=viz_watchdog, daemon=True).start()
    threading.Thread(target=switch_watchdog, daemon=True).start()
    threading.Thread(target=console_publish_loop, daemon=True).start()

    if not args.no_discovery:
        threading.Thread(target=discovery_responder,
                         args=(CONFIG["discovery_port"],), daemon=True).start()
        threading.Thread(target=discovery_broadcaster,
                         args=(CONFIG["discovery_port"],), daemon=True).start()

    ip = local_ip()
    print("=" * 56)
    print("  Racecar Web 控制台已启动")
    print(f"  浏览器打开:  http://{ip}:{args.port}")
    print(f"  工作空间:    {CONFIG['workspace']}")
    print(f"  UI 文件:     {CONFIG['ui_file']}")
    print(f"  摄像头:      {'开' if camera and camera.available else '关'}")
    print(f"  道路感知:    {'开（网页端识别，可发 /road_perception）' if PERCEPTION and PERCEPTION.enabled else '关'}")
    print(f"  遥控/地图:   {'可用' if bridge.available else '不可用(未 source ROS)'}")
    print(f"  局域网发现:  {'开' if not args.no_discovery else '关'}  UDP {CONFIG['discovery_port']}")
    print("=" * 56)

    server = ThreadingHTTPServer((args.host, args.port), make_handler(camera, bridge))
    server.daemon_threads = True

    def _on_signal(_signum, _frame):
        raise KeyboardInterrupt

    try:
        signal.signal(signal.SIGINT, _on_signal)
        signal.signal(signal.SIGTERM, _on_signal)
    except (ValueError, OSError):
        pass

    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        print("\n正在退出…")
    finally:
        manager = server.RequestHandlerClass.manager
        if manager.task.alive():
            manager.stop('控制服务退出，请检查车辆')
            manager.task.worker.join(timeout=12)
        if args.kill_on_exit:
            targets = list(PROCESSES.values()) + ([FOLLOW] if FOLLOW else [])
            for p in targets:
                try:
                    p.stop()
                except Exception:  # noqa: BLE001
                    pass
        if camera:
            camera.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
