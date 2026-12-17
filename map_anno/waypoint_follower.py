#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""新循迹节点：阿克曼纯追踪，直接发 /car_cmd_vel。

和旧 `path_follower.py` 的区别：
  * `angular.z` 按**转向指令**处理，不再把 yaw rate 当舵量；
  * 控制核心在 `ackermann.py`，和 `test_ackermann.py` 共用一份；
  * 支持 raw / smooth 任意 CSV 路线；
  * `/follower/status` 发 JSON，8088 控制台可直接显示；
  * 全程禁止 `v=0, steer≠0` 的原地转。

用法：
  python3 waypoint_follower.py --route out/test_map_run_smooth.csv --dry
  python3 waypoint_follower.py --route out/test_map_run_smooth.csv \
      --vcruise 0.52 --max-dist 0.30

速度：底盘死区 ±0.30，稳态 <0.60 推不动；0.52 能跑是因为起步 0.45 s
给 0.62（见 car_params.json 的 launch_v/launch_sec）。非 --dry 时
vcruise < 0.45 会直接拒绝启动，避免“发了指令车不动”。
"""
import argparse
import collections
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
import tf2_ros

from ackermann import (Route, asymmetric_steer_limits, clamp, follow_step,
                       load_params, load_route_csv, wrap)

HERE = os.path.dirname(os.path.abspath(__file__))


def _read_neutral_pwm(explicit=None):
    cands = [explicit] if explicit else []
    cands += [
        os.path.join(HERE, "steer_trim.json"),
        os.path.normpath(os.path.join(HERE, "..", "steer_trim.json")),
        os.path.expanduser("~/racecar/steer_trim.json"),
    ]
    for p in cands:
        if not p or not os.path.isfile(p):
            continue
        try:
            with open(p, "r", encoding="utf-8") as fh:
                d = json.load(fh)
            if isinstance(d, dict):
                if d.get("neutral_servo_pwm") is not None:
                    u0 = float(d["neutral_servo_pwm"])
                    if math.isfinite(u0):
                        return max(1334.0, min(1666.0, u0))
                if d.get("deg") is not None:
                    deg = float(d["deg"])
                    if math.isfinite(deg) and abs(deg) <= 15.0:
                        return max(1334.0, min(1666.0, float(round(1500.0 - deg * 2000.0 / 180.0))))
        except Exception:  # noqa: BLE001
            pass
    return 1500.0


def _read_driver_scale(explicit=None):
    if explicit is not None and math.isfinite(float(explicit)) and float(explicit) > 0:
        return float(explicit)
    cands = [
        os.path.join(HERE, "src", "racecar", "config", "tuning.json"),
        os.path.normpath(os.path.join(HERE, "..", "config", "tuning.json")),
        os.path.expanduser("~/racecar/src/racecar/config/tuning.json"),
    ]
    for p in cands:
        if not p or not os.path.isfile(p):
            continue
        try:
            with open(p, "r", encoding="utf-8") as fh:
                d = json.load(fh)
            sc = float(d.get("navigation_steering_scale", 0))
            if math.isfinite(sc) and sc > 0:
                return sc
        except Exception:  # noqa: BLE001
            pass
    return 280.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WaypointFollower(Node):
    def __init__(self, args):
        super().__init__("waypoint_follower")
        self.args = args
        self.route = Route(load_route_csv(args.route))
        over = {
            "v_cruise": args.vcruise,
            "v_max": args.vmax,
            "v_min": args.vmin,
            "max_curvature": args.kappa_max,
            "goal_tol_m": args.goal_tol,
            "alpha_deadband_deg": args.alpha_deadband,
            "steer_gain": args.steer_gain,
        }
        self.p = load_params(args.params, {k: v for k, v in over.items()
                                           if v is not None})
        self.neutral_servo_pwm = _read_neutral_pwm(getattr(args, "trim_file", None))
        self.driver_scale = _read_driver_scale(getattr(args, "driver_scale", None))
        self.steer_cmd_pos, self.steer_cmd_neg = asymmetric_steer_limits(
            self.p["steer_cmd_max"],
            neutral_servo_pwm=self.neutral_servo_pwm,
            driver_scale=self.driver_scale,
            steer_sign=self.p.get("steer_sign", 1),
        )
        self.p["steer_cmd_max_pos"] = self.steer_cmd_pos
        self.p["steer_cmd_max_neg"] = self.steer_cmd_neg
        self.total = self.route.total
        self.v_cruise = min(float(self.p["v_cruise"]), float(self.p["v_max"]))
        self.v_max = float(self.p["v_max"])
        self.v_min = min(float(self.p["v_min"]), self.v_cruise)
        self.kappa_max = float(self.p["max_curvature"])
        self.goal_tol = float(self.p["goal_tol_m"])
        self.start_tol = args.start_tol
        self.guard_dist = args.guard_dist
        self.guard_half = math.radians(args.guard_deg)
        self.max_dist = args.max_dist
        self.max_travel = args.max_travel
        self.s_start = None
        self.max_time = args.max_time
        self.dry = args.dry
        self.status_file = args.status_file

        self.pose = None
        self.pose_time = 0.0
        self.scan_time = 0.0
        self.scan_msg = None
        self.start_xy = None
        self.s_hint = 0.0
        self.seg_hint = 0
        self.prev_steer = 0.0
        self.last = None
        self.done = False
        self.stop_reason = ""
        self.checked_start = False
        self.t0 = time.time()
        self.blocked_at = 0.0
        self.last_move = time.time()
        self.last_pose = None
        self.last_log = 0.0
        self.last_status = 0.0
        self.last_csv = 0.0
        self.last_cmd_v = 0.0
        self.behind_since = None
        self.state = "WAIT_SCAN"
        self._warned = False
        # 主动刹车（和网页 brake_now 同一思路）：停车前先反向点动。
        # 2026-10-24：PWM 1500 是空挡，定长点动后车会继续滑 1.4 m，
        # 所以改成「速度闭环」——用 odom 估速，一直反打到速度真降下来。
        self.brake_enable = bool(self.p.get("brake_enable", True))
        self.brake_v = abs(float(self.p.get("brake_v", 0.8)))
        self.brake_sec = max(0.0, float(self.p.get("brake_sec", 0.5)))
        self.brake_min_v = abs(float(self.p.get("brake_min_v", 0.05)))
        self.brake_max_sec = max(0.0, float(self.p.get("brake_max_sec", 2.5)))
        self.brake_stop_v = abs(float(self.p.get("brake_stop_v", 0.05)))
        self.brake_reverse_max_m = abs(
            float(self.p.get("brake_reverse_max_m", 0.20)))
        self.brake_travel_max = abs(
            float(self.p.get("brake_travel_max_m", 3.00)))
        # 刹车距离预测用的实测值：指令 0.60 时减速度只有 ~0.6 m/s²
        # （2026-10-24 21:10 实测 1.35→0.64 m/s 用了 1.2 s），
        # 且反向指令有 ~0.4 s 才见效。所以必须提前预报刹车点。
        self.brake_decel = max(0.15, float(self.p.get("brake_decel_mps2", 0.60)))
        self.brake_latency = max(0.0, float(self.p.get("brake_latency_s", 0.45)))
        # 起步补偿：底盘 ±0.30 是死区，0.45~0.50 起步常原地不动，
        # 所以头 0.45 s 顶到 launch_v，车真动起来后回到巡航。
        self.launch_v = float(self.p.get("launch_v", 0.62))
        self.launch_sec = max(0.0, float(self.p.get("launch_sec", 0.45)))
        self.launch_min_move = float(self.p.get("launch_min_move_m", 0.05))
        self.braking = False
        self.brake_t0 = 0.0
        self.brake_xy0 = None
        self.brake_last_xy = None
        self.brake_hdg = None
        self.brake_travel = 0.0
        self.brake_still_since = 0.0
        self.brake_rev = 0.0
        self.v_est = 0.0
        self.odom_xy = None
        self.odom_t = 0.0
        self.odom_yaw = None
        self.odom_fresh = 0.0
        self.odom_stamp = -1.0
        self.tick_n = 0
        self.tick_hz = 0.0
        self.tick_ms = 0.0
        self._rate_t = 0.0
        self._rate_n = 0
        self.odom_hist = collections.deque(maxlen=40)
        self.yaw_clamped = 0
        self.last_yaw_warn = 0.0
        # IMU 航向（陀螺积分 + 地图慢纠偏）
        self.imu_yaw_sign = float(self.p.get("imu_yaw_sign", 1.0))
        self.imu_ready = False
        self.imu_bias_sum = 0.0
        self.imu_bias_n = 0
        self.imu_bias_need = int(self.p.get("imu_bias_frames", 30))
        self.gyro_bias = 0.0
        self.imu_t = None
        self.imu_yaw = 0.0
        self.imu_offset = None
        self.imu_msgs = 0
        self.imu_jumps = 0
        self._brake_done = False

        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(Twist, "/car_cmd_vel", 10)
        self.route_pub = self.create_publisher(Path, "/plan", 1)
        self.status_pub = self.create_publisher(String, "/follower/status", 10)
        self.publish_route()
        self.create_timer(2.0, self.publish_route)
        self.csv = None
        if args.log_csv:
            try:
                self.csv = open(args.log_csv, "w", encoding="utf-8", newline="\n")
                self.csv.write("t,x,y,yaw_deg,v,steer,kappa,"
                               "s,seg,off,alpha_deg,front\n")
                self.get_logger().info("逐步记录到 %s（10 Hz）" % args.log_csv)
            except OSError as exc:
                self.get_logger().warn("打不开 --log-csv：%s" % exc)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_subscription(Imu, "/IMU_data", self.on_imu, 50)
        self.create_timer(0.1, self.update_speed)
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.report)
        self.create_timer(1.0, self.measure_rate)
        self.write_status()
        self.get_logger().info(
            "阿克曼循迹启动：%d 点 %.2f m · 巡航 %.2f · 上限 %.2f · "
            "K %.3f · κmax %.3f (R=%.2f) · 舵量限幅 [-%.2f,+%.2f] (u0=%.0f/scale=%.0f) · 前视 %s · 保护 %.2f m/±%d°%s"
            % (self.route.n, self.total, self.v_cruise, self.v_max,
               self.p["curvature_per_cmd"], self.kappa_max,
               1.0 / max(self.kappa_max, 1e-6),
               self.steer_cmd_neg, self.steer_cmd_pos,
               self.neutral_servo_pwm, self.driver_scale,
               ("%.2f" % args.look) if args.look else "auto",
               self.guard_dist, args.guard_deg,
               "  [DRY]" if self.dry else ""))

    # ---------------------------------------------------------------- 状态
    def status_dict(self, state=None):
        d = {"t": round(time.time(), 2), "state": state or self.state,
             "running": not self.done, "done": bool(self.done),
             "reason": self.stop_reason or "", "dry": bool(self.dry),
             "route": self.args.route, "total": round(self.total, 2)}
        if self.last:
            r = self.last
            d.update({"s": round(r["s"], 3), "seg": int(r["seg"]),
                      "wp": int(r["seg"]) + 1,
                      "off": round(r["off"], 3),
                      "alpha": round(math.degrees(r["alpha"]), 1),
                      "v": round(r["v"], 3),
                      "steer": round(r["steer"], 3),
                      # 旧网页用 w 显示“舵量”，保留别名
                      "w": round(r["steer"], 3),
                      "kappa": round(r["kappa"], 3),
                      "remain": round(r["remain"], 2),
                      "s0": (round(self.s_start, 3)
                             if self.s_start is not None else None),
                      "travel": (round(r["s"] - self.s_start, 3)
                                 if self.s_start is not None else None),
                      "front": (round(r["front"], 2)
                                if r.get("front") is not None else None)})
        if self.pose:
            d.update({"x": round(self.pose[0], 3), "y": round(self.pose[1], 3),
                      "yaw": round(math.degrees(self.pose[2]), 1)})
            if self.start_xy:
                d["travel"] = round(math.hypot(
                    self.pose[0] - self.start_xy[0],
                    self.pose[1] - self.start_xy[1]), 3)
        d["v_odom"] = round(self.v_est, 2)
        d["hz"] = round(self.tick_hz, 1)
        d["tick_ms"] = round(self.tick_ms, 1)
        d["braking"] = bool(self.braking)
        d["imu"] = {"ready": bool(self.imu_ready),
                    "msgs": int(self.imu_msgs),
                    "jumps": int(self.imu_jumps),
                    "bias": round(self.gyro_bias, 5)}
        d["steer_limits"] = {
            "neutral_servo_pwm": round(self.neutral_servo_pwm, 1),
            "driver_scale": round(self.driver_scale, 1),
            "pos_max": round(self.steer_cmd_pos, 3),
            "neg_max": round(self.steer_cmd_neg, 3),
        }
        return d

    def write_status(self, state=None):
        d = self.status_dict(state)
        if self.status_file:
            try:
                with open(self.status_file, "w", encoding="utf-8") as fh:
                    json.dump(d, fh, ensure_ascii=False)
            except OSError:
                pass
        try:
            self.status_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))
        except Exception:  # noqa: BLE001
            pass

    def publish_route(self):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.route.pts:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.header.stamp = msg.header.stamp
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.route_pub.publish(msg)

    def on_scan(self, m):
        self.scan_msg = m
        self.scan_time = time.time()

    def on_imu(self, m):
        """陀螺仪积分航向：地图匹配会一帧跳几十度，IMU 不会。

        静止 0.3 s 先估零偏；之后 imu_yaw += (gz-bias)*dt。
        map 航向只用来慢慢纠偏（差 <15° 才纠，>15° 当地图跳变丢掉）。
        """
        now = time.time()
        gz = float(m.angular_velocity.z) * self.imu_yaw_sign
        if not self.imu_ready:
            self.imu_bias_sum += gz
            self.imu_bias_n += 1
            if self.imu_bias_n >= self.imu_bias_need:
                self.gyro_bias = self.imu_bias_sum / self.imu_bias_n
                self.imu_ready = True
                self.imu_t = now
                self.get_logger().info(
                    "IMU 就绪：陀螺零偏 %+.5f rad/s（%d 帧）"
                    % (self.gyro_bias, self.imu_bias_n))
            return
        dt = now - self.imu_t
        self.imu_t = now
        if not (0.0 < dt < 0.2):
            return
        self.imu_yaw = wrap(self.imu_yaw + (gz - self.gyro_bias) * dt)
        self.imu_msgs += 1

    def send(self, v, steer):
        if self.dry:
            return
        t = Twist()
        t.linear.x = float(v)
        # 这台车的 angular.z 是归一化转向指令（servo_pwm=neutral+z*scale），
        # 不是 yaw rate；变量名故意叫 steer。最后一道非对称机械保护夹紧。
        t.angular.z = clamp(float(steer), -self.steer_cmd_neg, self.steer_cmd_pos)
        self.pub.publish(t)

    def update_speed(self):
        """用 odom→base_footprint（RF2O）估车速；map 位姿会跳，不用它估速。

        RF2O 是**成串更新**的（几帧位姿不变，然后一下跳十几厘米），
        所以不能用逐帧位移算速度，要用 0.5 s 窗口内的位移。
        """
        try:
            tr = self.buf.lookup_transform("odom", "base_footprint", Time())
        except Exception:  # noqa: BLE001
            return
        x = float(tr.transform.translation.x)
        y = float(tr.transform.translation.y)
        self.odom_yaw = yaw_of(tr.transform.rotation)
        now = time.time()
        # 新鲜度看**消息时间戳**，不看位置有没有变：车真停住时位置不变，
        # 用“位置变了”当新鲜度会永远判成不新鲜（2026-10-24 21:30 踩过，
        # 结果刹住了却只能报“超时”）。
        stamp = (float(tr.header.stamp.sec)
                 + float(tr.header.stamp.nanosec) * 1e-9)
        if stamp != self.odom_stamp:
            self.odom_stamp = stamp
            self.odom_fresh = now
        if self.odom_xy is not None:
            step = math.hypot(x - self.odom_xy[0], y - self.odom_xy[1])
            if step > 0.002:
                self.odom_fresh = now
        self.odom_xy = (x, y)
        self.odom_t = now
        self.odom_hist.append((now, x, y))
        while len(self.odom_hist) > 2 and now - self.odom_hist[0][0] > 1.5:
            self.odom_hist.popleft()
        # 窗口：~0.5 s 前的那一帧
        ref = None
        for t, hx, hy in self.odom_hist:
            if now - t <= 0.5:
                ref = (t, hx, hy)
                break
        if ref is None:
            return
        dt = now - ref[0]
        if dt < 0.25:
            return
        v = math.hypot(x - ref[1], y - ref[2]) / dt
        if v < 3.0:          # >3 m/s 一定是跳变
            self.v_est = v

    def start_brake(self):
        """启动速度闭环刹车（非阻塞，由 tick 驱动）。"""
        if self.dry or not self.brake_enable or self.brake_v <= 0:
            return
        if (abs(self.last_cmd_v) < self.brake_min_v
                and self.v_est < self.brake_min_v):
            return
        self.braking = True
        self.brake_t0 = time.time()
        self.brake_xy0 = self.odom_xy
        self.brake_last_xy = self.odom_xy
        self.brake_still_since = 0.0
        self.brake_rev = 0.0          # 真正往后退了多少（沿刹车时车头方向为负）
        self.brake_travel = 0.0       # 刹车期间走过多少路（防跑飞）
        # 注意：odom 坐标系和 map 坐标系差着几十度，投影必须用 odom 自己的车头方向，
        # 否则车往前滑会被算成“倒车”，刹车一启动就退出（2026-10-24 踩过）。
        if self.odom_yaw is not None:
            self.brake_hdg = (math.cos(self.odom_yaw), math.sin(self.odom_yaw))
        elif self.pose is not None:
            self.brake_hdg = (math.cos(self.pose[2]), math.sin(self.pose[2]))
        else:
            self.brake_hdg = None
        self.state = "BRAKING"
        self.get_logger().warn(
            "主动刹车（速度闭环）：反向 %.2f m/s，起始 v≈%.2f m/s，"
            "刹到 <%.2f m/s 或反走 >%.2f m，最多 %.1f s"
            % (self.brake_v, max(abs(self.last_cmd_v), self.v_est),
               self.brake_stop_v, self.brake_reverse_max_m,
               self.brake_max_sec))
        self.write_status()

    def brake_step(self):
        """tick 每 50 ms 调一次：一直反打，直到 odom 速度真的降下来。"""
        now = time.time()
        el = now - self.brake_t0
        # 已经慢了就别再反打：PWM 1500 是空挡但车只剩 <0.12 m/s，
        # 继续反向容易倒着走/抱死。松油门让它自己滑停（只剩几厘米）。
        if el > 0.5 and self.v_est < 0.12:
            self.send(0.0, 0.0)
        else:
            self.send(-self.brake_v, 0.0)
        # 只累加正常步长（<0.15 m）；定位追赶的 0.4 m 跳变直接丢掉，
        # 否则一次追赶就把下面两个“闸门”全部顶开。
        if self.odom_xy is not None:
            if self.brake_last_xy is not None:
                dx = self.odom_xy[0] - self.brake_last_xy[0]
                dy = self.odom_xy[1] - self.brake_last_xy[1]
                step = math.hypot(dx, dy)
                if step < 0.15:
                    self.brake_travel += step
                    if self.brake_hdg is not None:
                        proj = dx * self.brake_hdg[0] + dy * self.brake_hdg[1]
                        if proj < 0:
                            self.brake_rev += -proj
            self.brake_last_xy = self.odom_xy
        done, why = False, ""
        if el > self.brake_max_sec:
            done, why = True, "超时 %.1f s" % self.brake_max_sec
        elif self.brake_rev > self.brake_reverse_max_m:
            done, why = True, "已经倒车 %.2f m" % self.brake_rev
        elif self.brake_travel > self.brake_travel_max:
            done, why = True, "刹车期间已经走了 %.2f m" % self.brake_travel
        elif self.brake_xy0 is None and el > max(self.brake_sec, 0.5):
            done, why = True, "没有 odom，按 %.2f s 定长刹" % max(
                self.brake_sec, 0.5)
        elif (el > 0.6 and self.v_est < self.brake_stop_v
                and (now - self.odom_fresh < 0.5 or el > 1.5)):
            # 至少刹 0.6 s 才允许判“已停稳”（防止 odom 成串更新时被误判 0 速）。
            # odom 明显断流（>1.5 s 没新消息）时也不再等它，免得只能报超时。
            if not self.brake_still_since:
                self.brake_still_since = now
            elif now - self.brake_still_since > 0.4:
                done, why = True, "已停稳"
        else:
            self.brake_still_since = 0.0
        if done:
            self.finish_brake(
                "刹车完成（%s）：%.2f s，刹停过程走了 %.2f m（其中倒车 %.2f m），"
                "末速 %.2f m/s"
                % (why, el, self.brake_travel, self.brake_rev, self.v_est))

    def finish_brake(self, msg=""):
        if not self.braking:
            return
        self.braking = False
        self.last_cmd_v = 0.0
        for _ in range(6):
            self.send(0.0, 0.0)
            time.sleep(0.03)
        if self.done:
            self.state = "DONE" if self.stop_reason.startswith("到终点") else "STOP"
        else:
            self.state = "RUNNING"
        if msg:
            self.get_logger().warn(msg)
        try:
            self.write_status()
        except Exception:  # noqa: BLE001
            pass

    def stop(self, why):
        self.done = True
        self.stop_reason = why
        self.state = "DONE" if why.startswith("到终点") else "STOP"
        self.start_brake()
        if self.csv:
            try:
                self.csv.close()
            except OSError:
                pass
            self.csv = None
        self.write_status()
        self.get_logger().warn("停车：%s" % why)

    def front_min(self):
        m = self.scan_msg
        if m is None:
            return None
        a0, inc = m.angle_min, m.angle_increment
        best = 9.9
        for i, r in enumerate(m.ranges):
            try:
                r = float(r)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(r) or r < 0.12 or r > 6.0:
                continue
            a = a0 + i * inc
            if abs(wrap(a)) > self.guard_half:
                continue
            if r < best:
                best = r
        return None if best > 8.0 else best

    # ---------------------------------------------------------------- 主循环
    def tick(self):
        self.tick_n += 1
        if self.braking:
            self.brake_step()
            return
        if self.done:
            return
        now = time.time()
        if now - self.t0 > self.max_time:
            self.stop("超时 %.0f s" % self.max_time)
            return

        if now - self.scan_time > 0.6:
            if not self.dry:
                # 启动瞬间 DDS 发现 / 驱动刚起，可能 1–2 s 才来第一帧。
                # 启动 3 s 内只等，不发速度，也不判 fail-safe。
                if now - self.t0 < 3.0:
                    self.state = "WAIT_SCAN"
                    self.write_status()
                    return
                self.state = "WAIT_SCAN"
                self.stop("没有激光数据（fail-safe）")
                return
            # --dry 不发速度，没有 /scan 也允许继续算控制量（只警告）
            self.state = "DRY_NO_SCAN"
            if now - self.last_log > 2.0:
                self.last_log = now
                self.get_logger().warn("[DRY] 没有 /scan，前向保护不可用（只试算）")

        try:
            tr = self.buf.lookup_transform("map", "base_footprint", Time())
        except Exception:
            self.state = "WAIT_TF"
            if self.dry and now - self.last_log > 2.0:
                self.last_log = now
                self.get_logger().info("[DRY] 等 map→base_footprint…")
            elif not self.dry and now - self.pose_time > 0.6:
                if now - self.t0 < 3.0:
                    self.state = "WAIT_TF"
                    self.write_status()
                    return
                self.stop("定位丢失（fail-safe）")
            return
        x = tr.transform.translation.x
        y = tr.transform.translation.y
        yaw_map = yaw_of(tr.transform.rotation)
        yaw = yaw_map

        if self.imu_ready and self.imu_msgs > 5:
            # 航向以 IMU 为主：地图匹配一帧能跳 50°，陀螺仪不会。
            if self.imu_offset is None:
                self.imu_offset = wrap(yaw_map - self.imu_yaw)
            else:
                err = wrap(yaw_map - wrap(self.imu_yaw + self.imu_offset))
                if abs(err) <= math.radians(15.0):
                    self.imu_offset = wrap(self.imu_offset + 0.15 * err)
                else:
                    self.imu_jumps += 1
                    if now - self.last_yaw_warn > 2.0:
                        self.last_yaw_warn = now
                        self.get_logger().warn(
                            "地图航向跳了 %.0f°（IMU 说没转）→ 忽略，已忽略 %d 次"
                            % (math.degrees(err), self.imu_jumps))
            yaw = wrap(self.imu_yaw + self.imu_offset)
        elif self.pose is not None:
            # 没 IMU 才退回“限速”兜底：这台车最快 ~1.2 rad/s
            dt_p = max(0.05, now - self.pose_time)
            dyaw = wrap(yaw - self.pose[2])
            lim = 1.6 * dt_p
            if abs(dyaw) > lim:
                yaw = wrap(self.pose[2] + math.copysign(lim, dyaw))
                self.yaw_clamped += 1
                if now - self.last_yaw_warn > 2.0:
                    self.last_yaw_warn = now
                    self.get_logger().warn(
                        "航向一帧跳 %.0f°（车转不了这么快）→ 按 1.6 rad/s 限速，"
                        "已限 %d 次"
                        % (math.degrees(dyaw), self.yaw_clamped))

        if self.pose is not None and math.hypot(
                x - self.pose[0], y - self.pose[1]) > 0.80:
            # 0.3–0.4 m 的“跳”多半是 3 Hz 地图匹配的追赶（map 和 odom 会一起跳），
            # 不是真失位；>0.8 m 才算定位崩了。
            self.stop("位姿一帧跳了 %.2f m（定位异常）"
                      % math.hypot(x - self.pose[0], y - self.pose[1]))
            return
        self.pose = (x, y, yaw)
        self.pose_time = now
        if self.start_xy is None:
            self.start_xy = (x, y)
            self.last_pose = (x, y)
        moved = math.hypot(x - self.last_pose[0], y - self.last_pose[1])
        if moved > 0.01:
            self.last_move = now
            self.last_pose = (x, y)
        elif (not self.dry and now - self.last_move > 2.5 and
              self.last_cmd_v > 0.03):
            self.stop("发了速度但车 2.5 s 没动（卡住/驱动没接上？）")
            return

        r = follow_step(self.route, x, y, yaw,
                        s_hint=self.s_hint, seg_hint=self.seg_hint,
                        params=self.p, v_cruise=self.v_cruise,
                        v_max=self.v_max, v_min=self.v_min,
                        kappa_max=self.kappa_max, look=self.args.look,
                        goal_tol=self.goal_tol, prev_steer=self.prev_steer,
                        v_actual=self.last_cmd_v, dt=0.05)
        self.s_hint = r["s"]
        self.seg_hint = r["seg"]
        if self.s_start is None:
            self.s_start = r["s"]

        if not self.checked_start:
            self.checked_start = True
            if self.start_tol and r["off"] > self.start_tol:
                if self.dry:
                    self.get_logger().warn(
                        "车离路线 %.2f m（>%.2f）—— 真跑会停，先摆车/查位姿"
                        % (r["off"], self.start_tol))
                else:
                    self.stop("车离路线 %.2f m（>%.2f），先摆车或检查位姿"
                              % (r["off"], self.start_tol))
                    return
        if r["done"]:
            self.stop("到终点（投影 %.2f/%.2f m）" % (r["s"], self.total))
            return
        if r["reason"] == "carrot_behind":
            if self.behind_since is None:
                self.behind_since = now
            if now - self.behind_since > 0.5:
                self.stop("前视点跑到车后（定位/路线异常）")
                return
            self.send(0.0, 0.0)
            self.state = "STOP"
            self.write_status()
            return
        self.behind_since = None

        v, steer = r["v"], r["steer"]
        # 已经沿路线走了多少（用路径投影算，odom 会多算 15%，不能用来量距离）
        moved = abs(float(r["s"]) - float(self.s_start or 0.0))
        # 起步补偿（见 __init__ 里的注释）。巡航本来就在死区附近时不要补，
        # 否则低速自检（vcruise=0.20）会被顶到 0.62 直接动起来。
        if (v >= 0.40 and moved < self.launch_min_move
                and now - self.t0 < self.launch_sec):
            v = max(v, self.launch_v)
        # --max-dist 是绝对路径里程；--max-travel 从第一帧投影位置起算，
        # 起点本来就偏离 s=0 时（例如车停在 wp0 前方），用后者更直观。
        limit_s = None
        if self.max_dist:
            limit_s = float(self.max_dist)
        if self.max_travel:
            travel_limit = float(self.s_start or 0.0) + float(self.max_travel)
            limit_s = travel_limit if limit_s is None else min(limit_s, travel_limit)
        if limit_s is not None:
            remain = limit_s - r["s"]
            if remain <= 0.0:
                self.stop("到了限距 %.2f m（当前路径里程 %.2f m）"
                          % (limit_s, r["s"]))
                return
            # 预测刹车点：d = 反应延迟×车速 + v²/(2a)。
            # 以前是“离限距 0.20 m 才刹”，从 1.1 m/s 根本刹不住
            # （2026-10-24 21:10 冲出去 1.5 m 才停）。
            v_now = max(self.v_est, 0.0)
            d_stop = (v_now * self.brake_latency
                      + v_now * v_now / (2.0 * self.brake_decel) + 0.08)
            # 短段（1.5 m）里预测距离可能比整段还长，别一上来就刹，
            # 先允许走完 0.3 m（或本段的 1/4）再启用预测刹车。
            arm = moved >= min(0.30, 0.25 * float(self.max_travel or 1e9))
            if remain < 0.20 or (arm and remain <= d_stop):
                self.stop("接近限距 %.2f m（剩 %.2f m，预测需 %.2f m），主动刹车"
                          % (limit_s, remain, d_stop))
                return
            if remain < 0.40:
                v = min(v, 0.35)

        fm = self.front_min()
        if fm is not None and fm < self.guard_dist:
            if not self._brake_done:
                self._brake_done = True
                self.start_brake()
            v, steer = 0.0, 0.0
            self.state = "BLOCKED"
            if not self.blocked_at:
                self.blocked_at = now
            if not self._warned:
                self._warned = True
                self.get_logger().warn("正前方 %.2f m 有东西 → 零速" % fm)
            if now - self.blocked_at > 3.0:
                self.stop("正前方 %.2f m 一直有东西" % fm)
                return
        else:
            self.blocked_at = 0.0
            self._warned = False
            self._brake_done = False
            self.state = "RUNNING"

        self.send(v, steer)
        self.prev_steer = steer
        self.last_cmd_v = v
        r["front"] = fm
        self.last = r
        if now - self.last_status >= 0.2:
            self.last_status = now
            self.write_status()
        if self.csv and now - self.last_csv >= 0.10:
            self.last_csv = now
            self.csv.write("%.2f,%.3f,%.3f,%.1f,%.2f,%+.3f,%+.3f,"
                           "%.3f,%d,%.3f,%+.1f,%s\n"
                           % (now - self.t0, x, y, math.degrees(yaw),
                              v, steer, r["kappa"], r["s"], r["seg"],
                              r["off"], math.degrees(r["alpha"]),
                              ("%.2f" % fm) if fm is not None else ""))

    def measure_rate(self):
        """实测 tick 频率：底盘看门狗 0.5 s，频率低于 ~4 Hz 电机只会收到脉冲。"""
        now = time.time()
        if self._rate_t:
            dt = now - self._rate_t
            if dt > 0.2:
                self.tick_hz = (self.tick_n - self._rate_n) / dt
                self.tick_ms = 1000.0 / self.tick_hz if self.tick_hz > 0 else 0.0
        self._rate_t = now
        self._rate_n = self.tick_n

    def report(self):
        if self.done or self.last is None:
            return
        r = self.last
        self.get_logger().info(
            "v=%.2f steer=%+.2f κ=%+.2f 段%d 投影 %.2f/%.2f 横向 %.2f "
            "航向差 %+.0f° 前视 %.2f 前向 %s"
            % (r["v"], r["steer"], r["kappa"], r["seg"], r["s"],
               self.total, r["off"], math.degrees(r["alpha"]), r["Ld"],
               ("%.2f" % r["front"]) if r.get("front") is not None else "-"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--route", default="out/test_map_run_smooth.csv")
    ap.add_argument("--params", default="car_params.json")
    ap.add_argument("--vcruise", type=float, default=None)
    ap.add_argument("--vmax", type=float, default=None)
    ap.add_argument("--vmin", type=float, default=None)
    ap.add_argument("--look", type=float, default=None,
                    help="固定前视；不给则按速度自动")
    ap.add_argument("--kappa-max", type=float, default=None)
    ap.add_argument("--goal-tol", type=float, default=None)
    ap.add_argument("--alpha-deadband", type=float, default=None,
                    help="航向差小于此角度（且横向<0.15m）时不打舵，默认用参数文件")
    ap.add_argument("--steer-gain", type=float, default=None,
                    help="舵量增益，1.0=原值；0.6 更柔和")
    ap.add_argument("--start-tol", type=float, default=0.50)
    ap.add_argument("--guard-dist", type=float, default=0.45)
    ap.add_argument("--guard-deg", type=float, default=25.0)
    ap.add_argument("--max-dist", type=float, default=0.0,
                    help="绝对路径里程上限（从路线起点 s=0 算，不是直线距离）")
    ap.add_argument("--max-travel", type=float, default=0.0,
                    help="从第一帧投影位置起算的行驶里程；起点偏离 s=0 时用它")
    ap.add_argument("--max-time", type=float, default=300.0)
    ap.add_argument("--log-csv", default="")
    ap.add_argument("--status-file", default="/tmp/follow_status.json")
    ap.add_argument("--trim-file", default=None,
                    help="steer_trim.json 路径（用于计算非对称机械限幅）")
    ap.add_argument("--driver-scale", type=float, default=None,
                    help="驱动 navigation_steering_scale（默认读 tuning.json 或 280）")
    ap.add_argument("--dry", action="store_true")
    a, _ = ap.parse_known_args()

    rclpy.init(args=[])
    n = WaypointFollower(a)
    if not a.dry and n.v_cruise < 0.45:
        n.get_logger().error(
            "vcruise=%.2f 低于底盘可起步下限 0.45（稳态 <0.60 推不动，"
            "0.52 靠 0.45 s 起步补偿）。改用 --vcruise 0.52，"
            "或加 --dry 只试算不发速度。" % n.v_cruise)
        n.destroy_node()
        rclpy.shutdown()
        raise SystemExit(2)
    try:
        while rclpy.ok() and not (n.done and not n.braking):
            rclpy.spin_once(n, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:  # noqa: BLE001
        # `timeout 12 ...` 发 SIGTERM 时，rclpy 会在 spin 中途关掉 context，
        # 这里只吞掉这个已知的退出竞态，别把诊断日志刷成 Traceback。
        if "context is not valid" in str(exc):
            pass
        else:
            raise
    finally:
        try:
            # 刹车是速度闭环、非阻塞的；这里再转一会儿，等它真的停稳
            deadline = time.time() + max(n.brake_max_sec, 3.0) + 1.0
            while n.braking and rclpy.ok() and time.time() < deadline:
                rclpy.spin_once(n, timeout_sec=0.05)
        except Exception:  # noqa: BLE001
            pass
        try:
            n.finish_brake()
        except Exception:  # noqa: BLE001
            pass
        try:
            for _ in range(10):
                n.send(0.0, 0.0)
                time.sleep(0.05)
        except Exception:  # noqa: BLE001
            pass
        try:
            if not n.stop_reason:
                n.stop_reason = "手动停车"
            n.write_status()
        except Exception:  # noqa: BLE001
            pass
        try:
            if n.csv:
                n.csv.close()
                n.csv = None
        except Exception:  # noqa: BLE001
            pass
        try:
            n.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
        print("结束：%s" % (n.stop_reason or "手动停止"))


if __name__ == "__main__":
    main()
