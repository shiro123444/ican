#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""blackboxd.py —— 常驻只读黑匣子（跨网页重启连续记录）。

记录什么：
  位姿 / 速度指令 / 雷达净距 / 安全锁 / 避障 / 回放状态 / 导航状态 / 系统负载，
  20 Hz 写纯 CSV。**不录原始 /scan，不录视频，不发布任何控制话题。**

为什么独立进程：
  * 网页 `web_start.sh` 重启时记录不断；
  * 20 Hz 采样 + 写盘不占网页进程的 GIL，不拖慢遥控和回放；
  * 写盘线程 + 有界队列，磁盘卡住时丢样计数，绝不阻塞采样。

文件：
  ~/racecar/blackbox/bb_YYYYmmdd_HHMMSS_<备注>_p01.csv
  同名 .json 是元数据；写入中是 .csv.part，停止/分段时 rename。
  30 分钟自动分段，会话持续；保留 500MB / 50 个，删最旧。
  剩余空间 < 300MB 自动停。

用法（车端）：
    source /opt/ros/humble/setup.bash
    source ~/racecar/install/setup.bash
    python3 blackboxd.py --workspace ~/racecar

HTTP（127.0.0.1:8792）：
    GET  /health
    GET  /status
    GET  /list
    POST /start   {name, hz, note}
    POST /stop
    POST /mark    {label, note}
"""

import argparse
import csv
import json
import math
import os
import queue
import re
import shutil
import signal
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

try:
    import motion_math as MM
except Exception as _exc:  # noqa: BLE001
    MM = None
    MM_ERROR = str(_exc)
else:
    MM_ERROR = None

SERVICE_VERSION = 1
DEFAULT_PORT = 8792
DEFAULT_HZ = 20.0
SEGMENT_SEC = 1800.0
SEGMENT_MAX_BYTES = 200 * 1024 * 1024
MAX_TOTAL_BYTES = 500 * 1024 * 1024
MAX_FILES = 50
LOW_DISK_BYTES = 300 * 1024 * 1024
QUEUE_SIZE = 256

COLUMNS = [
    "t_wall", "t_mono", "seq",
    "map_x", "map_y", "map_yaw", "map_src", "map_age",
    "odom_x", "odom_y", "odom_yaw", "odom_age",
    "cmd_v", "cmd_w", "cmd_age", "tel_lin", "tel_ang", "tel_age", "source",
    "front", "rear", "left", "right", "front_rule",
    "guard", "blocked_dir", "blocked_dist", "brake",
    "safety", "latched", "capped",
    "nav_state", "nav_remaining",
    "rec_running", "replay_state", "race_mode", "line_running",
    "load1", "mem_free_mb", "disk_free_mb", "drops",
    "event", "event_note",
]


def log(msg):
    print("[blackboxd] %s" % msg, flush=True)


def _as_float(v, default=None):
    try:
        out = float(v)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(out):
        return default
    return out


def _fmt(v, digits=3):
    if v is None:
        return ""
    try:
        return ("%." + str(digits) + "f") % float(v)
    except (TypeError, ValueError):
        return ""


def _num(v):
    if v is None or v == "":
        return None
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def safe_name(name):
    name = str(name or "").strip()
    name = name.replace("..", "_")
    name = re.sub(r"[^\w\u4e00-\u9fff .\-]+", "_", name, flags=re.UNICODE)
    name = name.strip(" ._-")
    return name[:40]


def _read_text(path):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            return fh.read()
    except OSError:
        return ""


def system_snapshot():
    load1 = None
    parts = _read_text("/proc/loadavg").split()
    if parts:
        load1 = _as_float(parts[0])
    mem_free = None
    for line in _read_text("/proc/meminfo").splitlines():
        if line.startswith("MemAvailable:"):
            bits = line.split()
            if len(bits) >= 2:
                mem_free = _as_float(bits[1], 0.0)
            break
        if line.startswith("MemFree:"):
            bits = line.split()
            if len(bits) >= 2:
                mem_free = _as_float(bits[1], 0.0)
    return {
        "load1": load1,
        "mem_free_mb": (round(mem_free / 1024.0, 1)
                        if mem_free is not None else None),
    }


def disk_free_bytes(path):
    try:
        return int(shutil.disk_usage(path).free)
    except OSError:
        return None


class BlackBox:
    """纯标准库记录器（不依赖 ROS，方便单测）。"""

    def __init__(self, data_dir, hz=DEFAULT_HZ, segment_sec=SEGMENT_SEC,
                 segment_max_bytes=SEGMENT_MAX_BYTES,
                 max_total_bytes=MAX_TOTAL_BYTES, max_files=MAX_FILES,
                 low_disk_bytes=LOW_DISK_BYTES, queue_size=QUEUE_SIZE):
        self.data_dir = os.path.abspath(os.path.expanduser(data_dir))
        self.hz = max(1.0, float(hz))
        self.segment_sec = max(1.0, float(segment_sec))
        self.segment_max_bytes = max(1024, int(segment_max_bytes))
        self.max_total_bytes = max(1024, int(max_total_bytes))
        self.max_files = max(1, int(max_files))
        self.low_disk_bytes = max(0, int(low_disk_bytes))
        self._lock = threading.RLock()
        self._q = queue.Queue(maxsize=max(8, int(queue_size)))
        self._thread = None
        self._stop_ev = threading.Event()
        self._running = False
        self._session = None
        self._file = None
        self._writer = None
        self._path = None          # 当前 .csv.part
        self._segment_start = 0.0
        self._segment_index = 0
        self._last_values = {}
        self._events = []
        self.last_error = ""
        self.last_stop_reason = ""
        self._stop_incomplete = False
        self._seg_wall = 0.0
        self._seq = 0
        self._rows_total = 0
        self._seg_rows = 0
        self._bytes_total = 0
        self._seg_base = 0
        self._drops = 0
        self._flush_t = 0.0
        os.makedirs(self.data_dir, exist_ok=True)
        self._recover_parts()
        self._retention()

    @property
    def running(self):
        return bool(self._running)

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------
    def start(self, name="", hz=None, note=""):
        with self._lock:
            if self._running:
                raise RuntimeError("已经在记录")
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("上一段记录还在收尾，稍等再开始")
            if hz is not None:
                try:
                    self.hz = max(1.0, min(50.0, float(hz)))
                except (TypeError, ValueError):
                    pass
            free = disk_free_bytes(self.data_dir)
            if free is not None and free < self.low_disk_bytes:
                raise RuntimeError("剩余空间只有 %.0f MB，低于 %.0f MB 下限"
                                   % (free / 1048576.0,
                                      self.low_disk_bytes / 1048576.0))
            self._stop_ev.clear()
            self._q = queue.Queue(maxsize=self._q.maxsize)
            self._seq = 0
            self._rows_total = 0
            self._bytes_total = 0
            self._drops = 0
            self._events = []
            self._segment_index = 0
            self._last_values = {}
            self.last_error = ""
            self.last_stop_reason = ""
            self._stop_incomplete = False
            started = time.time()
            base_name = safe_name(name)
            if not base_name:
                base_name = "bb_" + time.strftime("%Y%m%d_%H%M%S",
                                                  time.localtime(started))
                note_s = safe_name(note)
                if note_s:
                    base_name += "_" + note_s
            self._session = {
                "name": base_name,
                "note": str(note or "")[:200],
                "hz": self.hz,
                "started_at": started,
                "started_iso": time.strftime("%Y-%m-%dT%H:%M:%S%z",
                                             time.localtime(started)),
                "segments": [],
            }
            self._open_segment_locked(started)
            self._running = True
            self._thread = threading.Thread(target=self._writer_loop, daemon=True)
            self._thread.start()
            log("开始记录：%s（%.0f Hz）" % (self._session["name"], self.hz))
        return self.status()

    def stop(self, reason="用户停止", incomplete=False):
        with self._lock:
            if not self._running:
                return self.status()
            self._running = False
            self.last_stop_reason = str(reason)
            self._stop_incomplete = bool(incomplete)
            if self._session is not None:
                self._session["stopped_at"] = time.time()
                self._session["stop_reason"] = str(reason)
            self._stop_ev.set()
            t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout=3.0)
        with self._lock:
            self._flush_and_close_locked(incomplete=incomplete)
            log("停止记录：%s（%s）" % (reason, self._session["name"]
                                       if self._session else "—"))
        return self.status()

    def _open_segment_locked(self, now):
        self._segment_index += 1
        stamp = time.strftime("%Y%m%d_%H%M%S",
                              time.localtime(self._session["started_at"]))
        name = self._session["name"]
        if not name.startswith("bb_"):
            name = "bb_" + stamp + "_" + name
        base = "%s_p%02d" % (name, self._segment_index)
        path = os.path.join(self.data_dir, base + ".csv.part")
        n = 1
        while os.path.exists(path):
            n += 1
            path = os.path.join(self.data_dir,
                                "%s_p%02d_%d.csv.part" % (name, self._segment_index, n))
        self._file = open(path, "w", encoding="utf-8", newline="")
        self._writer = csv.writer(self._file)
        self._writer.writerow(COLUMNS)
        self._path = path
        self._segment_start = now
        self._seg_wall = now
        self._flush_t = now
        self._seg_rows = 0
        self._seg_base = self._bytes_total
        self._bytes_total = self._seg_base + self._file.tell()
        self._session["segments"].append({
            "file": os.path.basename(path),
            "started_at": now,
        })

    def _row(self, values):
        vals = [values.get(k) for k in COLUMNS]
        # 数值列统一格式化，避免 None 变成 "None"
        out = []
        for k, v in zip(COLUMNS, vals):
            if k in ("t_wall", "t_mono", "seq", "brake", "safety", "latched",
                     "capped", "rec_running", "race_mode", "line_running",
                     "drops"):
                if k == "seq":
                    out.append(int(v) if v is not None else "")
                elif k in ("brake", "safety", "latched", "capped",
                           "rec_running", "race_mode", "line_running"):
                    out.append("1" if v else "0")
                elif k == "drops":
                    out.append(int(v or 0))
                else:
                    out.append(_fmt(v, 3))
            elif k in ("map_x", "map_y", "map_yaw", "odom_x", "odom_y",
                       "odom_yaw", "cmd_v", "cmd_w", "tel_lin", "tel_ang",
                       "front", "rear", "left", "right", "front_rule",
                       "blocked_dist", "nav_remaining", "load1",
                       "mem_free_mb", "disk_free_mb", "map_age", "odom_age",
                       "cmd_age", "tel_age"):
                out.append(_fmt(v, 2 if k.endswith("age") else 3))
            else:
                out.append("" if v is None else str(v))
        return out

    def _write_row_locked(self, values):
        if self._file is None:
            return
        try:
            self._writer.writerow(self._row(values))
            self._rows_total += 1
            self._seg_rows += 1
        except Exception as exc:  # noqa: BLE001
            self.last_error = "写盘失败：%s" % exc

    def _writer_loop(self):
        while not self._stop_ev.is_set() or not self._q.empty():
            try:
                first = self._q.get(timeout=0.2)
            except queue.Empty:
                first = None
            batch = []
            if first is not None:
                batch.append(first)
                while len(batch) < 128:
                    try:
                        batch.append(self._q.get_nowait())
                    except queue.Empty:
                        break
            now = time.time()
            with self._lock:
                for values in batch:
                    self._write_row_locked(values)
                if self._file is not None:
                    try:
                        if now - self._flush_t >= 1.0 or len(batch) >= 64:
                            self._file.flush()
                            self._flush_t = now
                        self._bytes_total = self._seg_base + self._file.tell()
                    except Exception as exc:  # noqa: BLE001
                        self.last_error = "flush 失败：%s" % exc
                if (self._file is not None
                        and (now - self._segment_start >= self.segment_sec
                             or self._bytes_total >= self.segment_max_bytes)):
                    self._finish_segment_locked()
                    self._open_segment_locked(now)
            self._flush_t = now
        with self._lock:
            self._flush_and_close_locked(incomplete=self._stop_incomplete)

    def _finish_segment_locked(self):
        if self._file is None:
            return
        try:
            self._file.flush()
            self._file.close()
        except Exception:  # noqa: BLE001
            pass
        part = self._path
        self._file = None
        self._writer = None
        self._path = None
        if not part:
            return
        final = part[:-5] if part.endswith(".part") else part
        try:
            if os.path.exists(final):
                final = final[:-4] + "_%d.csv" % int(time.time())
            os.replace(part, final)
        except OSError as exc:
            self.last_error = "收尾失败：%s" % exc
            final = part
        self._write_sidecar(final, incomplete=False)
        self._retention()

    def _flush_and_close_locked(self, incomplete=False):
        if self._file is None:
            return
        try:
            self._file.flush()
            self._file.close()
        except Exception:  # noqa: BLE001
            pass
        part = self._path
        self._file = None
        self._writer = None
        self._path = None
        if not part:
            return
        final = part[:-5] if part.endswith(".part") else part
        try:
            if os.path.exists(final):
                final = final[:-4] + "_%d.csv" % int(time.time())
            os.replace(part, final)
        except OSError as exc:
            self.last_error = "收尾失败：%s" % exc
            final = part
        self._write_sidecar(final, incomplete=incomplete)
        self._retention()

    def _write_sidecar(self, final_path, incomplete=False):
        session = self._session or {}
        base = final_path[:-4] if final_path.endswith(".csv") else final_path
        meta = {
            "version": 1,
            "name": os.path.basename(base),
            "session": session.get("name"),
            "note": session.get("note", ""),
            "hz": session.get("hz"),
            "started_at": session.get("started_at"),
            "started_iso": session.get("started_iso"),
            "stopped_at": session.get("stopped_at"),
            "stop_reason": session.get("stop_reason", ""),
            "segment": len(session.get("segments") or []),
            "rows": self._seg_rows,
            "session_rows": self._rows_total,
            "drops": self._drops,
            "bytes": (os.path.getsize(final_path)
                      if os.path.exists(final_path) else self._bytes_total),
            "duration": (round(time.time() - self._seg_wall, 2)
                         if self._seg_wall else None),
            "session_duration": (round(time.time() - session["started_at"], 2)
                                 if session.get("started_at") else None),
            "incomplete": bool(incomplete),
            "columns": COLUMNS,
            "finished": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        }
        try:
            with open(base + ".json", "w", encoding="utf-8") as fh:
                json.dump(meta, fh, ensure_ascii=False, indent=1)
        except OSError as exc:
            self.last_error = "写元数据失败：%s" % exc

    def _recover_parts(self):
        """启动时把上次崩溃留下的 .csv.part 收尾成可读 .csv。"""
        try:
            names = os.listdir(self.data_dir)
        except OSError:
            return
        for name in names:
            if not name.endswith(".csv.part"):
                continue
            part = os.path.join(self.data_dir, name)
            final = part[:-5]
            try:
                if os.path.exists(final):
                    final = final[:-4] + "_%d.csv" % int(time.time())
                os.replace(part, final)
            except OSError:
                continue
            base = final[:-4]
            try:
                with open(base + ".json", "w", encoding="utf-8") as fh:
                    json.dump({
                        "version": 1, "name": os.path.basename(base),
                        "incomplete": True,
                        "recovered_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                        "note": "服务异常退出，已把写入中的 .part 收尾",
                        "columns": COLUMNS,
                    }, fh, ensure_ascii=False, indent=1)
            except OSError:
                pass
            log("恢复未完成文件：%s" % os.path.basename(final))

    def _retention(self):
        """按总大小 / 文件数删最旧；绝不删当前活动文件。"""
        items = []
        try:
            for name in os.listdir(self.data_dir):
                if not name.startswith("bb_") or not name.endswith(".csv"):
                    continue
                fp = os.path.join(self.data_dir, name)
                try:
                    st = os.stat(fp)
                except OSError:
                    continue
                items.append((st.st_mtime, st.st_size, fp))
        except OSError:
            return
        items.sort()
        total = sum(x[1] for x in items)
        while items and (len(items) > self.max_files
                         or total > self.max_total_bytes):
            _mt, size, fp = items.pop(0)
            try:
                os.remove(fp)
                side = fp[:-4] + ".json"
                if os.path.exists(side):
                    os.remove(side)
                total -= size
            except OSError:
                pass

    # ------------------------------------------------------------------
    # 采样
    # ------------------------------------------------------------------
    def sample(self, values):
        if not self._running:
            return False
        with self._lock:
            self._seq += 1
            row = dict(values)
            row["seq"] = self._seq
            row["t_wall"] = time.time()
            row["t_mono"] = time.monotonic()
            row["drops"] = self._drops
            prev = self._last_values or {}
            ev = ""
            if row.get("blocked_dir") and not prev.get("blocked_dir"):
                ev = "guard_block"
            elif not row.get("blocked_dir") and prev.get("blocked_dir"):
                ev = "guard_clear"
            elif row.get("brake") and not prev.get("brake"):
                ev = "brake"
            elif row.get("replay_state") and not prev.get("replay_state"):
                ev = "replay_start"
            elif not row.get("replay_state") and prev.get("replay_state"):
                ev = "replay_stop"
            elif row.get("capped") and not prev.get("capped"):
                ev = "safety_trip"
            elif (str(row.get("nav_state") or "") in ("sending", "executing")
                  and str(prev.get("nav_state") or "")
                  not in ("sending", "executing")):
                ev = "nav_goal"
            if ev and not row.get("event"):
                row["event"] = ev
            self._last_values = row
        try:
            self._q.put_nowait(row)
        except queue.Full:
            with self._lock:
                self._drops += 1
        return True

    def mark(self, label="", note=""):
        with self._lock:
            if not self._running:
                return False
            row = dict(self._last_values)
            row["event"] = str(label or "mark")[:40]
            row["event_note"] = str(note or "")[:200]
            self._seq += 1
            row["seq"] = self._seq
            row["t_wall"] = time.time()
            row["t_mono"] = time.monotonic()
        try:
            self._q.put_nowait(row)
            return True
        except queue.Full:
            with self._lock:
                self._drops += 1
            return False

    def low_disk(self):
        free = disk_free_bytes(self.data_dir)
        return (free is not None and free < self.low_disk_bytes), free

    # ------------------------------------------------------------------
    # 状态 / 列表
    # ------------------------------------------------------------------
    def status(self):
        with self._lock:
            session = dict(self._session) if self._session else None
            now = time.time()
            cur = None
            if self._path:
                cur = {
                    "file": os.path.basename(self._path),
                    "bytes": (os.path.getsize(self._path)
                              if os.path.exists(self._path) else self._bytes_total),
                    "rows": self._rows_total,
                    "segment": self._segment_index,
                }
            free = disk_free_bytes(self.data_dir)
            return {
                "online": True,
                "version": SERVICE_VERSION,
                "running": bool(self._running),
                "hz": self.hz,
                "session": session,
                "name": session.get("name") if session else "",
                "note": session.get("note") if session else "",
                "elapsed": (round(now - session["started_at"], 1)
                            if session and self._running else 0.0),
                "rows": self._rows_total,
                "bytes": self._bytes_total,
                "drops": self._drops,
                "current": cur,
                "segments": len(session.get("segments") or []) if session else 0,
                "segment_sec": self.segment_sec,
                "dir": self.data_dir,
                "disk_free_mb": round(free / 1048576.0, 1) if free is not None else None,
                "low_disk_mb": round(self.low_disk_bytes / 1048576.0, 1),
                "error": self.last_error,
                "stop_reason": self.last_stop_reason,
            }

    def list(self):
        items = []
        try:
            names = os.listdir(self.data_dir)
        except OSError:
            return items
        active = os.path.basename(self._path) if self._path else ""
        for name in names:
            if not name.startswith("bb_"):
                continue
            if not (name.endswith(".csv") or name.endswith(".csv.part")):
                continue
            fp = os.path.join(self.data_dir, name)
            try:
                st = os.stat(fp)
            except OSError:
                continue
            base = fp[:-5] if fp.endswith(".part") else fp[:-4]
            meta = {}
            try:
                with open(base + ".json", "r", encoding="utf-8") as fh:
                    meta = json.load(fh)
            except (OSError, ValueError):
                meta = {}
            items.append({
                "name": name,
                "base": os.path.basename(base),
                "size": st.st_size,
                "mtime": st.st_mtime,
                "time": time.strftime("%Y-%m-%d %H:%M:%S",
                                      time.localtime(st.st_mtime)),
                "duration": meta.get("duration"),
                "rows": meta.get("rows"),
                "note": meta.get("note", ""),
                "hz": meta.get("hz"),
                "incomplete": bool(meta.get("incomplete")),
                "running": bool(active and name == active),
                "has_json": os.path.exists(base + ".json"),
            })
        items.sort(key=lambda x: x["mtime"], reverse=True)
        return items


# ---------------------------------------------------------------------------
# ROS 采样节点
# ---------------------------------------------------------------------------
class RosSampler:
    def __init__(self, bridge_topic="/teleop_cmd_vel", workspace="."):
        self.available = False
        self.workspace = workspace
        self.node = None
        self.last_error = ""
        self._lock = threading.Lock()
        self._scan_time = 0.0
        self._scan = None
        self._scan_geom = None
        self._scan_angles = None
        self._front_rule = None
        self._cmd = None            # (v, w, wall_t)
        self._tel = None            # (lin, ang, wall_t)
        self._odom = None           # (x, y, yaw, wall_t)
        self._amcl = None           # (x, y, yaw, wall_t)
        self._console = {}
        self._console_t = 0.0
        self._trim = 0.0
        self._trim_t = 0.0
        self._replay = {}
        self._replay_t = 0.0
        self._loc = {}
        self._loc_t = 0.0
        self._sec_t = 0.0
        self._sys = {}
        self._sys_t = 0.0
        self._disk_free = None
        self._disk_t = 0.0

    def start(self):
        try:
            import rclpy
            from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import LaserScan
            from std_msgs.msg import String
            from rclpy.executors import SingleThreadedExecutor
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            log("ROS 不可用：%s" % exc)
            return False
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
            self.rclpy = rclpy
            self.node = rclpy.create_node("racecar_blackboxd")
            self.node.create_subscription(LaserScan, "/scan", self._on_scan, 5)
            self.node.create_subscription(Twist, "/car_cmd_vel", self._on_cmd, 10)
            self.node.create_subscription(Twist, "/teleop_cmd_vel", self._on_tel, 10)
            self.node.create_subscription(Odometry, "/odom_rf2o", self._on_odom, 10)
            self.node.create_subscription(
                PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, 5)
            self.node.create_subscription(String, "/racecar_console",
                                           self._on_console, 5)
            self.node.create_subscription(String, "/racecar_replay",
                                           self._on_replay, 5)
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            self.thread = threading.Thread(target=self.executor.spin, daemon=True)
            self.thread.start()
            self.available = True
            log("ROS 就绪：订阅 /scan /car_cmd_vel /odom_rf2o /amcl_pose")
            return True
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            log("ROS 初始化失败：%s" % exc)
            return False

    def _on_scan(self, msg):
        now = time.time()
        scan = {
            "angle_min": float(msg.angle_min),
            "angle_increment": float(msg.angle_increment),
            "range_min": float(msg.range_min),
            "range_max": float(msg.range_max),
            "ranges": tuple(msg.ranges),
        }
        # 正前 ±8° 中位数（和网页“尺子”一致）
        vals = []
        try:
            for i, r in enumerate(msg.ranges):
                if not (msg.range_min <= r <= msg.range_max):
                    continue
                a = math.degrees(msg.angle_min + i * msg.angle_increment)
                a = (a + 180.0) % 360.0 - 180.0
                if abs(a) <= 8.0:
                    vals.append(float(r))
        except Exception:  # noqa: BLE001
            pass
        med = None
        if vals:
            vals.sort()
            med = vals[len(vals) // 2]
        geom = (len(scan["ranges"]), round(scan["angle_increment"], 9),
                round(scan["angle_min"], 9))
        with self._lock:
            if geom != self._scan_geom:
                self._scan_geom = geom
                self._scan_angles = (MM.scan_angles(len(scan["ranges"]),
                                                    scan["angle_increment"],
                                                    scan["angle_min"])
                                     if MM is not None else None)
            self._scan = scan
            self._scan_time = now
            self._front_rule = med

    def _on_cmd(self, msg):
        with self._lock:
            self._cmd = (float(msg.linear.x), float(msg.angular.z), time.time())

    def _on_tel(self, msg):
        with self._lock:
            self._tel = (float(msg.linear.x), float(msg.angular.z), time.time())

    def _on_odom(self, msg):
        try:
            p = msg.pose.pose
            q = p.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            with self._lock:
                self._odom = (float(p.position.x), float(p.position.y),
                              yaw, time.time())
        except Exception:  # noqa: BLE001
            pass

    def _on_amcl(self, msg):
        try:
            p = msg.pose.pose
            q = p.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            with self._lock:
                self._amcl = (float(p.position.x), float(p.position.y),
                              yaw, time.time())
        except Exception:  # noqa: BLE001
            pass

    def _on_console(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        if isinstance(d, dict):
            with self._lock:
                self._console = d
                self._console_t = time.time()

    def _on_replay(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        if isinstance(d, dict):
            with self._lock:
                self._replay = d
                self._replay_t = time.time()

    def _read_loc(self):
        now = time.time()
        if now - self._loc_t < 1.0:
            return
        self._loc_t = now
        try:
            with open("/tmp/loc_status.json", "r", encoding="utf-8") as fh:
                d = json.load(fh)
            if isinstance(d, dict):
                with self._lock:
                    self._loc = d
        except (OSError, ValueError):
            pass

    def _read_trim(self):
        now = time.time()
        if now - self._trim_t < 1.0:
            return self._trim
        self._trim_t = now
        p = os.path.join(self.workspace or ".", "steer_trim.json")
        if MM is not None:
            cfg, _ = MM.load_steer_center(p)
            self._trim = float(cfg["deg"])
        else:
            try:
                with open(p, "r", encoding="utf-8") as fh:
                    d = json.load(fh)
                self._trim = _as_float(d.get("deg"), 0.0)
            except (OSError, ValueError):
                pass
        return self._trim

    def values(self, data_dir=""):
        self._read_loc()
        now = time.time()
        with self._lock:
            scan = self._scan
            scan_time = self._scan_time
            cmd = self._cmd
            tel = self._tel
            odom = self._odom
            amcl = self._amcl
            console = dict(self._console)
            console_t = self._console_t
            replay = dict(self._replay)
            replay_t = self._replay_t
            loc = dict(self._loc)
            front_rule = self._front_rule
            angles = self._scan_angles
        out = {}
        # 位姿：优先 /amcl_pose，退到 /tmp/loc_status.json
        map_src = ""
        if amcl and now - amcl[3] < 3.0:
            out.update(map_x=amcl[0], map_y=amcl[1], map_yaw=amcl[2],
                       map_age=now - amcl[3])
            map_src = "amcl"
        elif loc and loc.get("t") and not loc.get("waiting"):
            out.update(map_x=_as_float(loc.get("x")),
                       map_y=_as_float(loc.get("y")),
                       map_yaw=_as_float(loc.get("yaw")),
                       map_age=max(0.0, now - _as_float(loc.get("t"), now)))
            map_src = "loc"
        else:
            out.update(map_x=None, map_y=None, map_yaw=None, map_age=None)
        out["map_src"] = map_src
        if odom:
            out.update(odom_x=odom[0], odom_y=odom[1], odom_yaw=odom[2],
                       odom_age=now - odom[3])
        if cmd:
            out.update(cmd_v=cmd[0], cmd_w=cmd[1], cmd_age=now - cmd[2])
        if tel:
            out.update(tel_lin=tel[0], tel_ang=tel[1], tel_age=now - tel[2])
        # 指令来源
        if now - console_t < 2.0 and console.get("steer_trim") is not None:
            trim = _as_float(console.get("steer_trim"), 0.0)
        else:
            trim = self._read_trim()
        replay_running = bool(replay.get("running")) and now - replay_t < 2.0
        if (not replay_running and now - console_t < 2.0
                and bool((console.get("replay") or {}).get("running"))):
            replay = dict(console.get("replay") or {})
            replay_running = True
        tel_neutral = False
        if tel:
            tel_neutral = (
                abs(tel[0] - 1500.0) <= 1.0
                and (
                    abs(tel[1] - (90.0 + trim)) <= 1.0
                    or (abs(trim) <= 1.0 and abs(tel[1] - 90.0) <= 1.0)
                )
            )
        if replay_running:
            out["source"] = "replay"
        elif tel and now - tel[2] < 0.5 and not tel_neutral:
            out["source"] = "teleop"
        elif cmd and now - cmd[2] < 0.5 and (
                abs(cmd[0]) > 0.01 or abs(cmd[1]) > 0.01):
            out["source"] = "nav"
        else:
            out["source"] = "none"
        # 雷达净距（一次扫描同时算四个方向）
        offsets = (console.get("guard") or {}).get("off") or {}
        if MM is not None and scan:
            if angles is None:
                angles = MM.scan_angles(len(scan["ranges"]),
                                        scan["angle_increment"],
                                        scan["angle_min"])
            for label, car_deg in (("front", 0.0), ("rear", 180.0),
                                   ("left", 90.0), ("right", 270.0)):
                off = 0.0
                try:
                    off = float((offsets or {}).get(
                        MM.side_of(car_deg), 0.0) or 0.0)
                except (TypeError, ValueError):
                    off = 0.0
                _cnt, near = MM.sector_net(scan, car_deg, 25.0, 99.0, off,
                                            angles=angles)
                out[label] = near
            out["front_rule"] = front_rule
        else:
            out.update(front=None, rear=None, left=None, right=None,
                       front_rule=front_rule)
        # 网页内部状态（网页重启期间会变 stale）
        g = console.get("guard") or {}
        out.update(
            guard=bool(g.get("on")),
            brake=bool(console.get("brake_active")),
            safety=bool(console.get("safety")),
            latched=bool(console.get("latched")),
            capped=bool(console.get("capped")),
            rec_running=bool(console.get("rec_running")),
            race_mode=bool(console.get("race_mode")),
            line_running=bool(console.get("follow_running")),
            nav_state=(console.get("nav_state") or ""),
            nav_remaining=console.get("nav_remaining"),
            replay_state=(replay.get("state") or "") if replay_running else "",
        )
        blocked = g.get("blocked")
        if isinstance(blocked, dict):
            out["blocked_dir"] = blocked.get("dir")
            out["blocked_dist"] = blocked.get("dist")
        else:
            out["blocked_dir"] = ""
            out["blocked_dist"] = None
        sysd = self._sys
        if now - self._sys_t >= 1.0:
            sysd = system_snapshot()
            self._sys = sysd
            self._sys_t = now
        out["load1"] = sysd.get("load1")
        out["mem_free_mb"] = sysd.get("mem_free_mb")
        if data_dir:
            if now - self._disk_t >= 2.0:
                free = disk_free_bytes(data_dir)
                self._disk_free = (round(free / 1048576.0, 1)
                                   if free is not None else None)
                self._disk_t = now
            out["disk_free_mb"] = self._disk_free
        out["event"] = ""
        out["event_note"] = ""
        # console_age 不进 CSV（列固定），但状态里能看
        self.console_age = round(now - console_t, 1) if console_t else None
        self.scan_age = round(now - scan_time, 2) if scan_time else None
        return out

    def status(self):
        with self._lock:
            return {
                "ros": bool(self.available),
                "error": self.last_error,
                "scan_age": (round(time.time() - self._scan_time, 2)
                             if self._scan_time else None),
                "console_age": (round(time.time() - self._console_t, 1)
                                if self._console_t else None),
                "replay_age": (round(time.time() - self._replay_t, 1)
                               if self._replay_t else None),
            }


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    server_version = "racecar-blackboxd/%d" % SERVICE_VERSION

    def log_message(self, fmt, *args):
        return

    @property
    def svc(self):
        return self.server.service

    def _send(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _body(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            n = 0
        if n <= 0:
            return {}
        if n > 1024 * 1024:
            raise ValueError("body 太大")
        raw = self.rfile.read(n)
        d = json.loads(raw.decode("utf-8")) if raw else {}
        return d if isinstance(d, dict) else {}

    def do_GET(self):
        path = urllib.parse.urlparse(self.path).path
        try:
            if path == "/health":
                return self._send({"ok": True, "pid": os.getpid(),
                                   "version": SERVICE_VERSION,
                                   "ros": self.svc.sampler.available})
            if path == "/status":
                st = self.svc.recorder.status()
                sst = self.svc.sampler.status()
                st["ros"] = sst.get("ros")
                st["ros_error"] = sst.get("error")
                st["scan_age"] = sst.get("scan_age")
                st["console_age"] = sst.get("console_age")
                st["replay_age"] = sst.get("replay_age")
                if not st.get("error") and sst.get("error"):
                    st["error"] = sst["error"]
                st["pid"] = os.getpid()
                return self._send({"ok": True, **st})
            if path == "/list":
                return self._send({"ok": True, "dir": self.svc.recorder.data_dir,
                                   "items": self.svc.recorder.list()})
            return self._send({"ok": False, "msg": "未知路径"}, 404)
        except Exception as exc:  # noqa: BLE001
            log("GET %s 失败：%s" % (path, exc))
            return self._send({"ok": False, "msg": str(exc)}, 500)

    def do_POST(self):
        path = urllib.parse.urlparse(self.path).path
        try:
            body = self._body()
        except Exception as exc:  # noqa: BLE001
            return self._send({"ok": False, "msg": "请求体不是 JSON：%s" % exc}, 400)
        try:
            if path == "/start":
                if not self.svc.sampler.available:
                    return self._send({"ok": False,
                                       "msg": "ROS 不可用，黑匣子无法记录"}, 503)
                try:
                    hz = float(body.get("hz") or DEFAULT_HZ)
                except (TypeError, ValueError):
                    hz = DEFAULT_HZ
                st = self.svc.start(str(body.get("name") or ""), hz,
                                    str(body.get("note") or ""))
                return self._send({"ok": True, **st})
            if path == "/stop":
                st = self.svc.recorder.stop("用户停止")
                sst = self.svc.sampler.status()
                st["ros"] = sst.get("ros")
                st["ros_error"] = sst.get("error")
                st["scan_age"] = sst.get("scan_age")
                st["console_age"] = sst.get("console_age")
                st["replay_age"] = sst.get("replay_age")
                if not st.get("error") and sst.get("error"):
                    st["error"] = sst["error"]
                return self._send({"ok": True, **st})
            if path == "/mark":
                ok = self.svc.recorder.mark(str(body.get("label") or "mark"),
                                            str(body.get("note") or ""))
                return self._send({"ok": bool(ok)})
            return self._send({"ok": False, "msg": "未知路径"}, 404)
        except Exception as exc:  # noqa: BLE001
            log("请求失败 %s：%s" % (path, exc))
            return self._send({"ok": False, "msg": str(exc)}, 409)


class Service:
    def __init__(self, recorder, sampler):
        self.recorder = recorder
        self.sampler = sampler
        self._lock = threading.Lock()
        self._stop = False

    def start(self, name="", hz=DEFAULT_HZ, note=""):
        return self.recorder.start(name=name, hz=hz, note=note)

    def run_sampler(self):
        while not self._stop:
            if self.recorder.running:
                try:
                    self.recorder.sample(self.sampler.values(self.recorder.data_dir))
                except Exception as exc:  # noqa: BLE001
                    self.recorder.last_error = "采样失败：%s" % exc
            time.sleep(1.0 / max(1.0, self.recorder.hz))


def build_server(service, host="127.0.0.1", port=DEFAULT_PORT):
    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    server.service = service
    return server


def main():
    ap = argparse.ArgumentParser(description="Racecar 常驻黑匣子（只读记录）")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--workspace", default=os.path.expanduser("~/racecar"))
    ap.add_argument("--dir", default="")
    ap.add_argument("--hz", type=float, default=DEFAULT_HZ)
    ap.add_argument("--segment-sec", type=float, default=SEGMENT_SEC)
    ap.add_argument("--max-total-mb", type=float, default=500.0)
    ap.add_argument("--max-files", type=int, default=MAX_FILES)
    ap.add_argument("--low-disk-mb", type=float, default=300.0)
    ap.add_argument("--no-ros", action="store_true")
    args = ap.parse_args()

    if MM is None:
        log("motion_math.py 不可用，雷达净距字段将为空：%s"
            % (MM_ERROR or "缺文件"))

    ws = os.path.abspath(os.path.expanduser(args.workspace))
    data_dir = (os.path.abspath(os.path.expanduser(args.dir)) if args.dir
                else os.path.join(ws, "blackbox"))
    recorder = BlackBox(
        data_dir, hz=args.hz, segment_sec=args.segment_sec,
        max_total_bytes=int(args.max_total_mb * 1024 * 1024),
        max_files=args.max_files,
        low_disk_bytes=int(args.low_disk_mb * 1024 * 1024))
    sampler = RosSampler(workspace=ws)
    if not args.no_ros:
        sampler.start()
    else:
        log("--no-ros：只起 HTTP")
    service = Service(recorder, sampler)
    server = build_server(service, args.host, args.port)

    threading.Thread(target=service.run_sampler, daemon=True).start()

    def _low_disk_loop():
        while True:
            time.sleep(10.0)
            if not recorder.running:
                continue
            low, free = recorder.low_disk()
            if low:
                log("剩余空间不足（%.0f MB），自动停止"
                    % ((free or 0) / 1048576.0))
                recorder.stop("剩余空间不足", incomplete=True)
    threading.Thread(target=_low_disk_loop, daemon=True).start()

    def _on_signal(_signum, _frame):
        raise KeyboardInterrupt()
    try:
        signal.signal(signal.SIGINT, _on_signal)
        signal.signal(signal.SIGTERM, _on_signal)
    except (ValueError, OSError):
        pass

    log("就绪：http://%s:%d  目录=%s  ROS=%s"
        % (args.host, args.port, data_dir, sampler.available))
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        log("正在退出…")
    finally:
        try:
            service._stop = True
            if recorder.running:
                recorder.stop("服务退出")
        except Exception:  # noqa: BLE001
            pass
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
