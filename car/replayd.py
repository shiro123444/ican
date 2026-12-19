#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""replayd.py —— 常驻动作回放服务（跨网页重启继续跑）。

为什么单独一个进程：
  * 网页 `web_start.sh` 重启时，回放线程如果还在网页进程里就一定断；
  * 这个进程独立持有 20 Hz 回放循环、避障、刹车和断线保护，
    网页只负责“下命令 / 看状态”，重启网页不影响它。

安全边界：
  * 只发布 `/teleop_cmd_vel`，不碰导航、不碰 `/car_cmd_vel`；
  * 同一时刻只允许一个发布者：网页手动遥控前必须先 `/takeover`；
  * 心跳超时（默认 15 s）自动停；底盘驱动 0.5 s 收不到指令也会自己停；
  * 本 HTTP 服务只绑 127.0.0.1，外部浏览器通过 racecar_web 代理。

用法（车端）：
    source /opt/ros/humble/setup.bash
    source ~/racecar/install/setup.bash
    python3 replayd.py --workspace ~/racecar

HTTP（127.0.0.1:8791）：
    GET  /health
    GET  /status
    POST /start
    POST /stop
    POST /takeover
    POST /pause
    POST /resume
    POST /beat
    POST /config
"""

import argparse
import json
import math
import os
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
    import teleop_record as TR
except Exception as _exc:  # noqa: BLE001
    TR = None
    TR_ERROR = str(_exc)
else:
    TR_ERROR = None

try:
    import motion_math as MM
except Exception as _exc:  # noqa: BLE001
    MM = None
    MM_ERROR = str(_exc)
else:
    MM_ERROR = None

SERVICE_VERSION = 1
DEFAULT_PORT = 8791
DEFAULT_TOPIC = "/teleop_cmd_vel"


def log(msg):
    print("[replayd] %s" % msg, flush=True)


def _as_float(v, default=0.0):
    try:
        return float(v)
    except (TypeError, ValueError):
        return float(default)


def _as_bool(v, default=False):
    if isinstance(v, str):
        return v.strip().lower() not in ("0", "false", "off", "no", "")
    try:
        return bool(v)
    except Exception:  # noqa: BLE001
        return bool(default)


def _yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def load_blocks(recordings_dir, name, drop_jitter=True):
    """从磁盘读动作表，返回 (doc, blocks)。daemon 自己读，网页不用传大 JSON。"""
    if TR is None:
        raise RuntimeError("teleop_record.py 不可用：%s" % (TR_ERROR or "缺文件"))
    clean = TR.sanitize_name(name)
    path = os.path.join(recordings_dir, clean + ".json")
    with open(path, "r", encoding="utf-8") as fh:
        doc = json.load(fh)
    if not isinstance(doc, dict):
        raise ValueError("录制文件不是 JSON 对象")
    blocks, _warn, err = TR.validate_blocks(doc.get("blocks") or [])
    if err:
        raise ValueError(err)
    if drop_jitter:
        blocks = TR.filter_jitter(blocks)
    return doc, blocks


class ReplayBridge:
    """给 teleop_record.ReplayPlayer 用的轻量桥接层。

    没有 ROS 时也能构造（`available=False`），方便离车单测。
    """

    def __init__(self, teleop_topic=DEFAULT_TOPIC, workspace="."):
        self.topic = teleop_topic
        self.workspace = workspace
        self.available = False
        self.node = None
        self.executor = None
        self.thread = None
        self.last_error = ""
        self._lock = threading.RLock()
        self._pub = None
        self._ros_ok = False

        # 当前要发布的遥控语义值
        self._lin = MM.NEUTRAL_LIN if MM else 1500.0
        self._ang = MM.NEUTRAL_ANG if MM else 90.0
        self._pub_until = 0.0
        self._last_pub = None          # (lin, ang, monotonic)
        self._last_cmd = 0.0
        self._script_token = 0
        self.script_mode = False
        self._last_script_cmd = 0.0

        # 刹车
        self.brake_on = True
        self.brake_pwm = 150.0
        self.brake_sec = 0.30
        self.brake_min_cmd = 100.0
        self._brake_until = 0.0
        self._brake_count = 0

        # 雷达避障
        self._scan = None
        self._scan_time = 0.0
        self._scan_geometry = None
        self._scan_angles = None
        self.guard = True
        self.guard_dist = 0.8
        self.guard_angle = 35.0
        self.guard_min_points = 2
        self.guard_hard_dist = 0.4
        self.guard_yaw_offset = 0.0
        self.offsets = {"front": 0.0, "rear": 0.0, "left": 0.0, "right": 0.0}
        self.steer_trim = 0.0
        self.steer_left = 26.0
        self.steer_right = 26.0
        self._return_comp = (MM.ReturnCompensator()
                             if (MM is not None and hasattr(MM, "ReturnCompensator"))
                             else None)
        self._load_steer_files()
        self._blocked = {"front": None, "rear": None}

        # 视觉近障（网页 5 Hz 发布 /racecar_console，daemon 只读缓存）
        self.near_blocked = False
        self.near_status = None
        self._console_t = 0.0

        # 里程计 / 定位
        self._odom = None            # (x, y, yaw, wall_t)
        self._amcl = None            # (x, y, yaw, wall_t)

        # 网页/人手最近一次非中值遥控指令（用于开始回放前确认没人还在手动开）
        self._foreign_cmd_t = 0.0
        self._foreign_cmd_mono = 0.0
        self._foreign_cmd = None
        self.on_foreign_command = None   # 由 ReplayService 设置

        # 回放状态发布
        self._replay_status_fn = None
        self._status_pub = None
        self._last_status_pub = 0.0

    def _load_steer_files(self):
        """启动时从工作区读 steer_trim.json 与 steer_limits.json，跨网页重启也保持一致。"""
        ws = self.workspace or "."
        trim_path = os.path.join(ws, "steer_trim.json")
        if MM is not None:
            cfg, _ = MM.load_steer_center(trim_path)
            self.steer_trim = float(cfg["deg"])
        else:
            try:
                with open(trim_path, "r", encoding="utf-8") as fh:
                    d = json.load(fh)
                t = float(d.get("deg", 0.0))
                if math.isfinite(t):
                    self.steer_trim = max(-14.94, min(14.94, t))
            except Exception:  # noqa: BLE001
                pass
        lim_path = os.path.join(ws, "steer_limits.json")
        try:
            with open(lim_path, "r", encoding="utf-8") as fh:
                lim = json.load(fh)
            if isinstance(lim, dict):
                lv = _as_float(lim.get("left"), self.steer_left)
                rv = _as_float(lim.get("right"), self.steer_right)
                self.steer_left = max(5.0, min(36.0, lv))
                self.steer_right = max(5.0, min(36.0, rv))
        except Exception:  # noqa: BLE001
            pass
        if self._return_comp is not None and MM is not None and hasattr(MM, "load_steer_return"):
            rcfg, _ = MM.load_steer_return(os.path.join(ws, "steer_return.json"))
            self._return_comp.update_config(rcfg)

    # ------------------------------------------------------------------
    # ROS
    # ------------------------------------------------------------------
    def start_ros(self):
        try:
            import rclpy
            from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import LaserScan
            from std_msgs.msg import String
            from rclpy.executors import SingleThreadedExecutor
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            log("无法导入 ROS，回放服务以离线模式运行：%s" % exc)
            return False
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
            self.rclpy = rclpy
            self.Twist = Twist
            self.node = rclpy.create_node("racecar_replayd")
            self._pub = self.node.create_publisher(Twist, self.topic, 10)
            self._status_pub = self.node.create_publisher(
                String, "/racecar_replay", 10)
            self.node.create_subscription(LaserScan, "/scan", self._on_scan, 5)
            self.node.create_subscription(Odometry, "/odom_rf2o", self._on_odom, 10)
            self.node.create_subscription(
                PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, 5)
            self.node.create_subscription(String, "/racecar_console",
                                           self._on_console, 5)
            self.node.create_subscription(Twist, self.topic, self._on_teleop, 10)
            self.node.create_timer(0.02, self._tick)
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            self.thread = threading.Thread(target=self.executor.spin, daemon=True)
            self.thread.start()
            self.available = True
            self._ros_ok = True
            log("ROS 就绪：发布 %s，订阅 /scan /odom_rf2o /amcl_pose" % self.topic)
            return True
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            log("ROS 初始化失败：%s" % exc)
            return False

    def shutdown(self):
        try:
            if self.executor is not None:
                self.executor.shutdown()
        except Exception:  # noqa: BLE001
            pass
        try:
            if self.available:
                self._publish_neutral_now()
        except Exception:  # noqa: BLE001
            pass

    # ---- 回调 ----
    def _on_scan(self, msg):
        try:
            rng = tuple(msg.ranges)
        except Exception:  # noqa: BLE001
            return
        now = time.time()
        scan = {
            "angle_min": float(msg.angle_min),
            "angle_increment": float(msg.angle_increment),
            "range_min": float(msg.range_min),
            "range_max": float(msg.range_max),
            "ranges": rng,
        }
        with self._lock:
            self._scan = scan
            self._scan_time = now
            # 扇区在回调里算一次，20 Hz 回放循环只读缓存
            self._recompute_blocked_locked()

    def _on_odom(self, msg):
        try:
            p = msg.pose.pose
            yaw = _yaw_of(p.orientation)
            self._odom = (float(p.position.x), float(p.position.y), yaw, time.time())
        except Exception:  # noqa: BLE001
            pass

    def _on_amcl(self, msg):
        try:
            p = msg.pose.pose
            yaw = _yaw_of(p.orientation)
            self._amcl = (float(p.position.x), float(p.position.y), yaw, time.time())
        except Exception:  # noqa: BLE001
            pass

    def _on_console(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        if not isinstance(d, dict):
            return
        with self._lock:
            self._console_t = time.time()
            self.near_blocked = bool(d.get("near_blocked"))
            self.near_status = d.get("near")

    def _on_teleop(self, msg):
        """识别“不是 replayd 发的”手动指令。

        网页手动遥控时，replayd 必须立刻让出控制权，即使网页因为状态缓存
        晚了一拍没来得及调 /takeover。
        """
        try:
            lin = float(msg.linear.x)
            ang = float(msg.angular.z)
        except Exception:  # noqa: BLE001
            return
        if not (math.isfinite(lin) and math.isfinite(ang)):
            return
        now = time.monotonic()
        with self._lock:
            lp = self._last_pub
            own = (lp is not None and now - lp[2] < 0.25
                   and abs(lin - lp[0]) < 0.01 and abs(ang - lp[1]) < 0.01)
            if own:
                return
            running = self.script_mode
            trim = self.steer_trim
            if abs(lin - 1500.0) <= 1.0:
                trimmed_neutral = abs(ang - (90.0 + trim)) <= 1.0
                legacy_neutral = ((not running or abs(trim) <= 2.0)
                                  and abs(ang - 90.0) <= 1.0)
                if trimmed_neutral or legacy_neutral:
                    return
            self._foreign_cmd_t = time.time()
            self._foreign_cmd_mono = now
            self._foreign_cmd = (lin, ang)
        if running and self.on_foreign_command is not None:
            try:
                self.on_foreign_command("检测到手动遥控指令")
            except Exception as exc:  # noqa: BLE001
                log("处理手动接管失败：%s" % exc)

    # ---- 发布 ----
    def _publish_neutral_now(self):
        with self._lock:
            self._lin, self._ang = 1500.0, 90.0
            self._pub_until = time.monotonic() + 0.05
        lin, ang = self._neutral_values()
        self._publish_once(lin, ang)

    def _neutral_values(self):
        lo, hi = self._steer_range()
        with self._lock:
            trim = self.steer_trim
        if MM is not None:
            return MM.clamp_command(1500.0, 90.0, trim, lo, hi)
        return 1500.0, 90.0

    def _publish_once(self, lin, ang):
        if self._pub is None:
            return False
        if os.path.exists(os.path.join(self.workspace, '.vehicle_locked')):
            return False
        try:
            m = self.Twist()
            m.linear.x = float(lin)
            m.angular.z = float(ang)
            self._pub.publish(m)
            with self._lock:
                self._last_pub = (float(lin), float(ang), time.monotonic())
            return True
        except Exception as exc:  # noqa: BLE001
            log("发布失败：%s" % exc)
            return False

    def _tick(self):
        now = time.monotonic()
        with self._lock:
            lin, ang = self._lin, self._ang
            rc = self._return_comp
            pub = (now <= self._pub_until) or bool(rc is not None and rc.is_active(now))
            brake = now < self._brake_until
            bpwm = self.brake_pwm
            trim = self.steer_trim
            comp_ang = ang
            if pub and not brake and rc is not None:
                was_active = rc.is_active(now)
                comp_ang = rc.step(ang, now, moving=(abs(lin - 1500.0) > 1.0))
                if rc.is_active(now):
                    self._pub_until = max(self._pub_until, rc.until + 0.25)
                elif was_active:
                    self._pub_until = max(self._pub_until, now + 0.25)
                pub = now <= self._pub_until
        lo, hi = self._steer_range()
        if brake:
            # 反向点动优先；不改变上层的目标值
            if MM is not None:
                plin, pang = MM.clamp_command(1500.0 - bpwm, ang, trim, lo, hi)
            else:
                plin, pang = 1500.0 - bpwm, max(lo, min(hi, ang + trim))
            self._publish_once(plin, pang)
        elif pub:
            if MM is not None:
                plin, pang = MM.clamp_command(lin, comp_ang, trim, lo, hi)
            else:
                plin, pang = lin, max(lo, min(hi, comp_ang + trim))
            self._publish_once(plin, pang)

    # ---- 给 ReplayPlayer 的接口 ----
    def begin_script(self):
        now = time.monotonic()
        with self._lock:
            if self._return_comp is not None:
                self._return_comp.reset()
            self._script_token += 1
            self.script_mode = True
            self._last_script_cmd = now
            self._lin, self._ang = 1500.0, 90.0
            self._last_cmd = now
            self._pub_until = now + 0.20
            return self._script_token

    def script_command(self, token, lin, ang):
        lo, hi = self._steer_range(trim=0.0)
        if MM is not None:
            lin, ang = MM.clamp_lin_ang(lin, ang, lo, hi)
        else:
            lin = max(1330.0, min(1680.0, _as_float(lin, 1500.0)))
            ang = max(lo, min(hi, _as_float(ang, 90.0)))
        now = time.monotonic()
        with self._lock:
            if token != self._script_token:
                return False
            self.script_mode = True
            self._last_script_cmd = now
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
        with self._lock:
            if self._return_comp is not None:
                self._return_comp.reset()
            self._script_token += 1
            self.script_mode = False
            self._pub_until = 0.0

    def stop_command(self):
        now = time.monotonic()
        with self._lock:
            if self._return_comp is not None:
                self._return_comp.reset()
            self._script_token += 1
            self.script_mode = False
            self._lin, self._ang = 1500.0, 90.0
            self._last_cmd = now
            # 网页接管时只补一小段中位，随后闭嘴，避免和手动指令抢
            self._pub_until = now + 0.35
        lin, ang = self._neutral_values()
        self._publish_once(lin, ang)

    def brake_now(self, sec=None, pwm=None):
        now = time.monotonic()
        with self._lock:
            s = self.brake_sec if sec is None else max(0.0, float(sec))
            p = self.brake_pwm if pwm is None else max(0.0, float(pwm))
            self._brake_until = now + s
            self._brake_count += 1
        log("反向点动刹车 %.2fs / PWM %.0f" % (s, 1500.0 - p))
        return {"sec": round(s, 2), "pwm": round(1500.0 - p, 1)}

    def subscribers(self):
        try:
            return int(self.node.count_subscribers(self.topic))
        except Exception:  # noqa: BLE001
            return 0

    def _steer_range(self, trim=None):
        with self._lock:
            left = max(5.0, min(36.0, float(self.steer_left)))
            right = max(5.0, min(36.0, float(self.steer_right)))
            t = self.steer_trim if trim is None else float(trim)
        if MM is not None:
            return MM.steering_bounds(t, left, right)
        c = 90.0 + t
        lo = max(54.0, c - left)
        hi = min(126.0, c + right)
        if lo > hi:
            mc = max(54.0, min(126.0, c))
            return mc, mc
        return lo, hi

    # ---- 雷达 ----
    def _scan_angles_for(self, scan):
        n = len(scan["ranges"])
        key = (n, round(scan["angle_increment"], 9),
               round(scan["angle_min"], 9))
        if key != self._scan_geometry:
            self._scan_geometry = key
            if MM is not None:
                self._scan_angles = MM.scan_angles(
                    n, scan["angle_increment"], scan["angle_min"])
            else:
                self._scan_angles = None
        return self._scan_angles

    def _recompute_blocked_locked(self):
        scan = self._scan
        if not scan:
            self._blocked = {"front": None, "rear": None}
            return
        angles = self._scan_angles_for(scan)
        if MM is None:
            self._blocked = {"front": None, "rear": None}
            return
        for fwd, key in ((True, "front"), (False, "rear")):
            self._blocked[key] = MM.blocked_reason(
                scan, fwd, guard_angle=self.guard_angle,
                guard_dist=self.guard_dist, offsets=self.offsets,
                yaw_offset=self.guard_yaw_offset,
                hard_dist=self.guard_hard_dist,
                min_points=self.guard_min_points, angles=angles)

    def path_blocked(self, fwd=True):
        """回放循环调用：优先用 /scan 回调里算好的缓存。"""
        with self._lock:
            if not self.guard:
                return None
            key = "front" if fwd else "rear"
            scan_age = (time.time() - self._scan_time) if self._scan_time else 999.0
            blocked = dict(self._blocked.get(key)) if self._blocked.get(key) else None
            visual = (fwd and self.near_blocked
                      and time.time() - self._console_t < 1.5)
            near = dict(self.near_status) if self.near_status else {}
        if scan_age > 0.8:
            blocked = None
        if blocked:
            return blocked
        if visual:
            return {"dir": "前", "dist": None, "points": 0,
                    "angle": self.guard_angle, "visual": True,
                    "score": near.get("score"), "thr": near.get("thr"),
                    "why": ("视觉近障：正前下方有近距离物体"
                            "（score %s > %s）"
                            % (near.get("score"), near.get("thr")))}
        return None

    # ---- 位姿 ----
    def lookup_2d(self, parent, child):
        now = time.time()
        with self._lock:
            if parent == "odom" and self._odom and now - self._odom[3] < 2.0:
                return self._odom[:3]
            if parent == "map" and self._amcl and now - self._amcl[3] < 5.0:
                return self._amcl[:3]
        return None

    # ---- 配置 ----
    def set_config(self, cfg):
        cfg = cfg or {}
        with self._lock:
            guard = cfg.get("guard") or {}
            if "on" in guard:
                self.guard = _as_bool(guard.get("on"), self.guard)
            if "dist" in guard:
                self.guard_dist = max(0.1, min(3.0, _as_float(guard.get("dist"), self.guard_dist)))
            if "angle" in guard:
                self.guard_angle = max(5.0, min(90.0, _as_float(guard.get("angle"), self.guard_angle)))
            if "min_points" in guard:
                self.guard_min_points = max(1, int(_as_float(guard.get("min_points"), 2)))
            if "hard_dist" in guard:
                self.guard_hard_dist = max(0.0, min(2.0, _as_float(guard.get("hard_dist"), 0.4)))
            if "yaw_offset" in guard:
                self.guard_yaw_offset = _as_float(guard.get("yaw_offset"), 0.0) % 360.0
            off = guard.get("off")
            if isinstance(off, dict):
                for k in ("front", "rear", "left", "right"):
                    if k in off:
                        self.offsets[k] = max(0.0, min(2.0, _as_float(off.get(k), 0.0)))
            brake = cfg.get("brake") or {}
            if "on" in brake:
                self.brake_on = _as_bool(brake.get("on"), self.brake_on)
            if "pwm" in brake:
                self.brake_pwm = max(0.0, min(400.0, _as_float(brake.get("pwm"), self.brake_pwm)))
            if "sec" in brake:
                self.brake_sec = max(0.0, min(1.5, _as_float(brake.get("sec"), self.brake_sec)))
            if "min_cmd" in brake:
                self.brake_min_cmd = max(0.0, _as_float(brake.get("min_cmd"), 100.0))
            steer = cfg.get("steer") or {}
            if "trim" in steer:
                max_deg = (MM.TRIM_MAX_PWM * 0.09) if MM is not None else 14.94
                self.steer_trim = max(-max_deg, min(max_deg, _as_float(steer.get("trim"), 0.0)))
            if "left_limit" in steer:
                self.steer_left = max(5.0, min(36.0, _as_float(steer.get("left_limit"), 26.0)))
            if "right_limit" in steer:
                self.steer_right = max(5.0, min(36.0, _as_float(steer.get("right_limit"), 26.0)))
            if "return_comp" in steer and self._return_comp is not None and isinstance(steer["return_comp"], dict):
                try:
                    self._return_comp.update_config(steer["return_comp"])
                except ValueError:
                    pass
            self._recompute_blocked_locked()
        return self.config_snapshot()

    def config_snapshot(self):
        with self._lock:
            return {
                "guard": {
                    "on": bool(self.guard), "dist": self.guard_dist,
                    "angle": self.guard_angle,
                    "min_points": self.guard_min_points,
                    "hard_dist": self.guard_hard_dist,
                    "yaw_offset": self.guard_yaw_offset,
                    "off": dict(self.offsets),
                },
                "brake": {
                    "on": bool(self.brake_on), "pwm": self.brake_pwm,
                    "sec": self.brake_sec, "min_cmd": self.brake_min_cmd,
                },
                "steer": {
                    "trim": self.steer_trim,
                    "left_limit": self.steer_left,
                    "right_limit": self.steer_right,
                    "return_comp": (self._return_comp.config_dict()
                                    if self._return_comp is not None else None),
                },
            }

    def foreign_cmd_age(self):
        with self._lock:
            m = self._foreign_cmd_mono
            t = self._foreign_cmd_t
        if m:
            return max(0.0, time.monotonic() - m)
        return max(0.0, time.time() - t) if t else 999.0

    def status(self):
        with self._lock:
            return {
                "available": bool(self.available),
                "ros": bool(self._ros_ok),
                "topic": self.topic,
                "error": self.last_error,
                "scan_age": (round(time.time() - self._scan_time, 2)
                             if self._scan_time else None),
                "subscribers": self.subscribers(),
                "script_mode": bool(self.script_mode),
                "foreign_cmd_age": round(self.foreign_cmd_age(), 2),
                "brake_count": self._brake_count,
                "config": self.config_snapshot(),
            }

    # ---- /racecar_replay 状态（blackboxd 读） ----
    def set_replay_status_provider(self, fn):
        self._replay_status_fn = fn

    def publish_replay_status(self, force=False):
        now = time.monotonic()
        if not force and now - self._last_status_pub < 0.5:
            return
        self._last_status_pub = now
        if self._status_pub is None or self._replay_status_fn is None:
            return
        try:
            from std_msgs.msg import String
        except Exception:  # noqa: BLE001
            return
        try:
            payload = self._replay_status_fn()
            payload["t"] = round(time.time(), 2)
            msg = String()
            msg.data = json.dumps(payload, ensure_ascii=False)
            self._status_pub.publish(msg)
        except Exception:  # noqa: BLE001
            pass


class ReplayService:
    """把 ReplayPlayer + 桥接层 + 配置/接管协议包在一起。"""

    def __init__(self, bridge, recordings_dir, max_sec=120.0,
                 pause_max_sec=60.0):
        if TR is None:
            raise RuntimeError("teleop_record.py 不可用：%s" % (TR_ERROR or "缺文件"))
        self.bridge = bridge
        self.recordings_dir = recordings_dir
        self.replay = TR.ReplayPlayer(bridge, max_sec=max_sec,
                                      pause_max_sec=pause_max_sec)
        self.lock = threading.Lock()
        self.last_error = ""
        bridge.set_replay_status_provider(self.light_status)
        bridge.on_foreign_command = self.on_foreign_command

    # ---- 状态 ----
    def light_status(self):
        try:
            st = self.replay.status(light=True)
        except Exception:  # noqa: BLE001
            st = {"running": False, "state": "idle", "reason": ""}
        st["service"] = "daemon"
        st["version"] = SERVICE_VERSION
        st["online"] = True
        st["pid"] = os.getpid()
        return st

    def status(self):
        st = self.replay.status()
        st["service"] = "daemon"
        st["version"] = SERVICE_VERSION
        st["online"] = True
        st["pid"] = os.getpid()
        st["bridge"] = self.bridge.status()
        st["recordings_dir"] = self.recordings_dir
        st["max_sec"] = round(self.replay.max_sec, 1)
        return st

    # ---- 控制 ----
    def start(self, params):
        params = params or {}
        if os.path.exists(os.path.join(self.bridge.workspace, '.vehicle_locked')):
            raise RuntimeError('车辆已锁定，请先在控制台复位')
        if self.replay.running():
            raise RuntimeError("已经在回放")
        if MM is None:
            raise RuntimeError("motion_math.py 不可用，回放关闭（%s）"
                               % (MM_ERROR or "缺文件"))
        if not self.bridge.available:
            raise RuntimeError("ROS 不可用，回放服务没连上底盘"
                               "（%s）" % (self.bridge.last_error or "未初始化"))
        # 先应用最新 steer_trim / 限位配置，再检查 quiet 窗口（否则非零 trim 停机帧会误判）。
        cfg = params.get("config")
        if isinstance(cfg, dict):
            self.bridge.set_config(cfg)
        # 网页在开始前会先 quiet；这里再确认最近没有别人还在发非中值。
        # 放在硬件等待之前：否则等 1s 发现订阅者，刚松手/还按着的判断会被拖过窗口。
        age = self.bridge.foreign_cmd_age()
        quiet = _as_float(params.get("manual_quiet_sec"), 0.35)
        if age < max(0.0, quiet):
            raise RuntimeError("检测到 %.1fs 前还有手动遥控指令，先松手再开始"
                               % age)
        forced = _as_bool(params.get("forced"), False)
        if not forced:
            age = ((time.time() - self.bridge._scan_time)
                   if self.bridge._scan_time else None)
            if age is None or age > 1.0:
                raise RuntimeError("激光数据不新鲜（%s），拒绝回放"
                                   % ("还没收到" if age is None
                                      else "%.1fs 没更新" % age))
            try:
                if self.bridge.subscribers() <= 0:
                    # DDS 刚起来时会有一小段发现延迟；等 1s 再判
                    t0 = time.monotonic()
                    while (time.monotonic() - t0 < 1.0
                           and self.bridge.subscribers() <= 0):
                        time.sleep(0.1)
                    if self.bridge.subscribers() <= 0:
                        raise RuntimeError("底盘驱动没在跑，拒绝回放")
            except RuntimeError:
                raise
            except Exception:  # noqa: BLE001
                pass
        name = str(params.get("name") or "")
        if not name:
            raise ValueError("缺 name")
        drop = _as_bool(params.get("drop_jitter", True), True)
        rec_dir = (os.path.abspath(os.path.expanduser(
            str(params.get("recordings_dir"))))
            if params.get("recordings_dir") else self.recordings_dir)
        doc, blocks = load_blocks(rec_dir, name, drop_jitter=drop)
        if not blocks:
            raise ValueError("剔除抖动后没有可执行动作（关掉剔除抖动再试）")
        try:
            beat = float(params.get("beat_timeout", 15))
        except (TypeError, ValueError):
            beat = 15.0
        try:
            from_i = int(params.get("from", 1))
        except (TypeError, ValueError):
            from_i = 1
        to_v = params.get("to")
        try:
            to_i = int(to_v) if to_v not in (None, "") else None
        except (TypeError, ValueError):
            to_i = None
        try:
            scale = float(params.get("scale", 1.0))
        except (TypeError, ValueError):
            scale = 1.0
        summary = self.replay.start(
            blocks, from_i, to_i, scale,
            str(params.get("on_block") or "pause"), beat,
            _as_bool(params.get("include_gap"), False),
            name=doc.get("name") or name,
            forced=_as_bool(params.get("forced"), False))
        self.last_error = ""
        log("开始回放：%s 第 %d-%d 段 %.1fs（遇障=%s，断线=%s）"
            % (summary["name"], summary["from"], summary["to"],
               summary["total"], summary["on_block"],
               ("关" if summary["beat_timeout"] <= 0
                else "%.0fs" % summary["beat_timeout"])))
        return summary

    def stop(self, reason="用户停止"):
        ok = self.replay.stop(reason)
        try:
            self.bridge.stop_command()
        except Exception:  # noqa: BLE001
            pass
        log("停止回放：%s" % reason)
        return ok

    def takeover(self, reason="手动接管"):
        """网页要手动开：先让回放线程退出，并停止发布。

        返回后由网页立刻补中位 + 手动指令。这里不再发中位，避免和网页抢。
        """
        self.replay.abort(reason, takeover=True)
        t = self.replay.thread
        if t is not None and t.is_alive():
            t.join(timeout=0.2)
        # 清掉发布窗口；就算线程还卡着，下一次 script_command 也会因为 token 失效失败
        with self.bridge._lock:
            self.bridge._pub_until = 0.0
            self.bridge.script_mode = False
            self.bridge._script_token += 1
        log("接管：%s" % reason)
        return True

    def on_foreign_command(self, reason):
        """ROS 回调里发现有人手动发速度：立即中止回放。"""
        if not self.replay.running():
            return
        self.replay.abort(reason, takeover=True)
        log("外部手动指令接管：%s" % reason)

    def pause(self):
        return self.replay.pause()

    def resume(self):
        if os.path.exists(os.path.join(self.bridge.workspace, '.vehicle_locked')):
            raise RuntimeError('车辆已锁定，请先在控制台复位')
        return self.replay.resume()

    def beat(self):
        return self.replay.beat()


class Handler(BaseHTTPRequestHandler):
    server_version = "racecar-replayd/%d" % SERVICE_VERSION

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
        if n > 2 * 1024 * 1024:
            raise ValueError("body 太大")
        raw = self.rfile.read(n)
        if not raw:
            return {}
        d = json.loads(raw.decode("utf-8"))
        return d if isinstance(d, dict) else {}

    def do_GET(self):
        path = urllib.parse.urlparse(self.path).path
        try:
            if path == "/health":
                return self._send({"ok": True, "pid": os.getpid(),
                                   "version": SERVICE_VERSION,
                                   "ros": bool(self.svc.bridge.available),
                                   "topic": self.svc.bridge.topic})
            if path == "/status":
                return self._send({"ok": True, **self.svc.status()})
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
                return self._send({"ok": True, **self.svc.start(body)})
            if path == "/stop":
                self.svc.stop(str(body.get("reason") or "用户停止"))
                return self._send({"ok": True, **self.svc.light_status()})
            if path == "/takeover":
                self.svc.takeover(str(body.get("reason") or "手动接管"))
                return self._send({"ok": True, **self.svc.light_status()})
            if path == "/pause":
                ok, msg = self.svc.pause()
                return self._send({"ok": ok, "msg": msg, **self.svc.light_status()})
            if path == "/resume":
                ok, msg = self.svc.resume()
                return self._send({"ok": ok, "msg": msg, **self.svc.light_status()})
            if path == "/beat":
                ok = self.svc.beat()
                return self._send({"ok": ok, **self.svc.light_status()})
            if path == "/config":
                cfg = body.get("config") if isinstance(body.get("config"), dict) else body
                return self._send({"ok": True, "config": self.svc.bridge.set_config(cfg)})
            return self._send({"ok": False, "msg": "未知路径"}, 404)
        except Exception as exc:  # noqa: BLE001
            self.svc.last_error = str(exc)
            log("请求失败 %s：%s" % (path, exc))
            return self._send({"ok": False, "msg": str(exc)}, 409)


def build_server(service, host="127.0.0.1", port=DEFAULT_PORT):
    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    server.service = service
    return server


def main():
    ap = argparse.ArgumentParser(description="Racecar 常驻回放服务")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--workspace", default=os.path.expanduser("~/racecar"))
    ap.add_argument("--teleop-topic", default=DEFAULT_TOPIC)
    ap.add_argument("--recordings-dir", default="")
    ap.add_argument("--max-sec", type=float, default=120.0)
    ap.add_argument("--pause-max-sec", type=float, default=60.0)
    ap.add_argument("--no-ros", action="store_true",
                    help="只起 HTTP（离车调试/测试用）")
    args = ap.parse_args()

    if TR is None:
        log("teleop_record.py 不可用，无法启动：%s" % (TR_ERROR or "缺文件"))
        return 2
    if MM is None:
        log("motion_math.py 不可用，无法启动：%s" % (MM_ERROR or "缺文件"))
        return 2

    ws = os.path.abspath(os.path.expanduser(args.workspace))
    rec_dir = (os.path.abspath(os.path.expanduser(args.recordings_dir))
               if args.recordings_dir else os.path.join(ws, "recordings"))
    bridge = ReplayBridge(args.teleop_topic, ws)
    if not args.no_ros:
        bridge.start_ros()
    else:
        log("--no-ros：不启动 ROS，只提供 HTTP")
    service = ReplayService(bridge, rec_dir, max_sec=args.max_sec,
                            pause_max_sec=args.pause_max_sec)
    server = build_server(service, args.host, args.port)

    # 低优先级后台线程：2 Hz 发布 /racecar_replay，给黑匣子看
    def _status_loop():
        while True:
            bridge.publish_replay_status()
            time.sleep(0.2)
    threading.Thread(target=_status_loop, daemon=True).start()

    def _on_signal(_signum, _frame):
        raise KeyboardInterrupt()
    try:
        signal.signal(signal.SIGINT, _on_signal)
        signal.signal(signal.SIGTERM, _on_signal)
    except (ValueError, OSError):
        pass

    log("就绪：http://%s:%d  动作目录=%s  ROS=%s"
        % (args.host, args.port, rec_dir, bridge.available))
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        log("正在退出…")
    finally:
        try:
            if service.replay.running():
                service.stop("服务退出")
        except Exception:  # noqa: BLE001
            pass
        bridge.shutdown()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
