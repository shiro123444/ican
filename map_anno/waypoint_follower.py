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
      --vcruise 0.12 --max-dist 0.30
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros

from ackermann import (Route, follow_step, load_params, load_route_csv,
                       wrap)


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
        }
        self.p = load_params(args.params, {k: v for k, v in over.items()
                                           if v is not None})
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
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.report)
        self.write_status()
        self.get_logger().info(
            "阿克曼循迹启动：%d 点 %.2f m · 巡航 %.2f · 上限 %.2f · "
            "K %.3f · κmax %.3f (R=%.2f) · 前视 %s · 保护 %.2f m/±%d°%s"
            % (self.route.n, self.total, self.v_cruise, self.v_max,
               self.p["curvature_per_cmd"], self.kappa_max,
               1.0 / max(self.kappa_max, 1e-6),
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

    def send(self, v, steer):
        if self.dry:
            return
        t = Twist()
        t.linear.x = float(v)
        # 这台车的 angular.z 是归一化转向指令（servo_pwm=1500+z*1300），
        # 不是 yaw rate；变量名故意叫 steer。
        t.angular.z = float(steer)
        self.pub.publish(t)

    def stop(self, why):
        self.done = True
        self.stop_reason = why
        self.state = "DONE" if why.startswith("到终点") else "STOP"
        for _ in range(10):
            self.send(0.0, 0.0)
            time.sleep(0.05)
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
        if self.done:
            return
        now = time.time()
        if now - self.t0 > self.max_time:
            self.stop("超时 %.0f s" % self.max_time)
            return

        if now - self.scan_time > 0.6:
            if not self.dry:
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
                self.stop("定位丢失（fail-safe）")
            return
        x = tr.transform.translation.x
        y = tr.transform.translation.y
        yaw = yaw_of(tr.transform.rotation)

        if self.pose is not None and math.hypot(
                x - self.pose[0], y - self.pose[1]) > 0.30:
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
        # --max-dist 是绝对路径里程；--max-travel 从第一帧投影位置起算，
        # 起点本来就偏离 s=0 时（例如车停在 wp0 前方），用后者更直观。
        limit_s = None
        if self.max_dist:
            limit_s = float(self.max_dist)
        if self.max_travel:
            travel_limit = float(self.s_start or 0.0) + float(self.max_travel)
            limit_s = travel_limit if limit_s is None else min(limit_s, travel_limit)
        if limit_s is not None:
            if r["s"] >= limit_s:
                self.stop("到了限距 %.2f m（当前路径里程 %.2f m）"
                          % (limit_s, r["s"]))
                return
            if limit_s - r["s"] < 0.12:
                v = min(v, 0.10)

        fm = self.front_min()
        if fm is not None and fm < self.guard_dist:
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
    ap.add_argument("--dry", action="store_true")
    a, _ = ap.parse_known_args()

    rclpy.init(args=[])
    n = WaypointFollower(a)
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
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
