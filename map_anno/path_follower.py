#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""循迹（纯追踪 + 曲率限幅）：吃 out_test.csv 的航点 + map→base_footprint，直接发 /car_cmd_vel。

和上一版的区别（上一版在这块车上没调通）：
  * 这车是**阿克曼**（1 路电机 + 1 路舵机）：舵机打满也只走圆弧，**不能原地转**。
    所以「航向差 >25° 先原地对准」这个思路不成立（舵机转了车不动）。
  * 现在用纯追踪 + **把请求曲率夹到车能做到的最大值**（--kappa-max）。不夹曲率时，
    直角弯会一直请求一个做不到的曲率，车就会绕着目标转圈 —— 上一版死在这里。
  * 航向差大就减速（cos），但不低于 --vmin，避免「原地干打舵」。
  * 前视 0.50 m（大一点更稳；切弯量约 0.08~0.12 m，这条路线最窄处还有 0.33 m 余量）。

安全：
  1. 速度硬上限 --vmax（默认 0.40 = PWM 1540），巡航 --vcruise 默认 0.15
  2. /scan 正前方 ±--guard-deg 内 < --guard-dist（雷达到障碍，默认 0.45 m）→ 零速
  3. /scan 停发 > 0.6 s → 零速；TF 丢失 > 0.6 s → 零速
  4. 位姿一帧跳 > 0.30 m（定位抽风）→ 停车
  5. --max-dist / --max-time 到点就停
  6. Ctrl+C / 退出 → 连续发 0.5 s 零速
  7. --dry 只打印不发指令

用法：
  python3 path_follower.py --route out_test.csv --dry
  python3 path_follower.py --route out_test.csv --vcruise 0.12 --max-dist 0.30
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
import tf2_ros

from pursuit_geom import follow_step, load_route, route_len, wrap  # noqa: E402


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Follower(Node):
    def __init__(self, args):
        super().__init__("path_follower")
        self.pts = load_route(args.route)
        if len(self.pts) < 2:
            raise SystemExit("航点太少: %s" % args.route)
        self.total = route_len(self.pts)
        self.vmax = args.vmax
        self.vcruise = min(args.vcruise, args.vmax)
        self.vmin = min(args.vmin, self.vcruise)
        self.look = args.look
        self.kappa_max = args.kappa_max
        self.wmax = args.wmax
        self.goal_tol = args.goal_tol
        self.start_tol = args.start_tol
        self.guard_dist = args.guard_dist
        self.guard_half = math.radians(args.guard_deg)
        self.max_dist = args.max_dist
        self.max_time = args.max_time
        self.dry = args.dry
        self.status_file = args.status_file
        self.rmin, self.rmax = 0.12, 6.0

        self.pose = None
        self.pose_time = 0.0
        self.scan_time = 0.0
        self.scan_msg = None
        self.start_xy = None
        self.seg = 0
        self.done = False
        self.stop_reason = ""
        self.checked_start = False
        self.t0 = time.time()
        self.blocked_at = 0.0
        self.last_move = time.time()
        self.last_pose = None
        self.last = None
        self.last_log = 0.0
        self.last_csv = 0.0
        self.last_status = 0.0
        self._warned = False

        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(Twist, "/car_cmd_vel", 10)
        # 把整条路线发到 /plan，8088 控制台的地图页会直接画出来（不用开 nav2）
        self.route_pub = self.create_publisher(Path, "/plan", 1)
        self.publish_route()
        self.create_timer(2.0, self.publish_route)
        self.csv = None
        if args.log_csv:
            try:
                self.csv = open(args.log_csv, "w", encoding="utf-8", newline="\n")
                self.csv.write("t,x,y,yaw_deg,v,w,s,seg,off,alpha_deg,front\n")
                self.get_logger().info("逐步记录到 %s（10 Hz）" % args.log_csv)
            except OSError as exc:
                self.get_logger().warn("打不开 --log-csv：%s" % exc)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.report)
        self.write_status()
        self.get_logger().info(
            "循迹启动：%d 点 %.2f m · 巡航 %.2f · 上限 %.2f · 前视 %.2f · "
            "曲率上限 %.2f (R=%.2f m) · 保护 %.2f m/±%d° · 超时 %.0f s%s"
            % (len(self.pts), self.total, self.vcruise, self.vmax, self.look,
               self.kappa_max, 1.0 / self.kappa_max, self.guard_dist, args.guard_deg,
               self.max_time, "  [DRY]" if self.dry else ""))

    # ---------------------------------------------------------------- 状态文件
    def write_status(self, done=False):
        """给 8088 地图页读的实时状态（2 Hz），别让网页去解析日志。"""
        if not self.status_file:
            return
        d = {"t": round(time.time(), 2), "running": not done, "done": bool(done),
             "reason": self.stop_reason or "", "total": round(self.total, 2),
             "dry": bool(self.dry)}
        if self.last:
            v, w, r, fm = self.last
            d.update({"v": round(v, 3), "w": round(w, 3), "s": round(r["s"], 3),
                      "seg": int(r["seg"]), "off": round(r["off"], 3),
                      "alpha": round(math.degrees(r["alpha"]), 1),
                      "front": (round(fm, 2) if fm is not None else None)})
        if self.pose:
            d.update({"x": round(self.pose[0], 3), "y": round(self.pose[1], 3),
                      "yaw": round(math.degrees(self.pose[2]), 1)})
            if self.start_xy:
                d["travel"] = round(math.hypot(self.pose[0] - self.start_xy[0],
                                               self.pose[1] - self.start_xy[1]), 3)
        try:
            with open(self.status_file, "w", encoding="utf-8") as fh:
                json.dump(d, fh, ensure_ascii=False)
        except OSError:
            pass

    # ---------------------------------------------------------------- 回调
    def publish_route(self):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.pts:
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

    def send(self, v, w):
        if self.dry:
            return
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub.publish(t)

    def stop(self, why):
        self.done = True
        self.stop_reason = why
        for _ in range(10):
            self.send(0.0, 0.0)
            time.sleep(0.05)
        if self.csv:
            try:
                self.csv.close()
            except OSError:
                pass
            self.csv = None
        self.write_status(done=True)
        self.get_logger().warn("停车：%s" % why)

    def front_min(self):
        """正前方扇区里最近的回波（米，雷达到障碍）。没有数据返回 None。"""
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
            if not math.isfinite(r) or r < self.rmin or r > self.rmax:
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

        # 1) 激光必须活着（fail-safe）
        if now - self.scan_time > 0.6:
            if self.dry:
                if now - self.last_log > 2.0:
                    self.last_log = now
                    self.get_logger().info("[DRY] 等 /scan…（还没有激光数据）")
                return
            self.stop("没有激光数据（fail-safe）")
            return

        # 2) 位姿
        try:
            tr = self.buf.lookup_transform("map", "base_footprint", Time())
        except Exception:
            if self.dry and now - self.last_log > 2.0:
                self.last_log = now
                self.get_logger().info("[DRY] 等 map→base_footprint…")
            elif not self.dry and now - self.pose_time > 0.6:
                self.stop("定位丢失（fail-safe）")
            return
        x = tr.transform.translation.x
        y = tr.transform.translation.y
        yaw = yaw_of(tr.transform.rotation)

        # 3) 位姿跳变（定位抽风就别再走了）
        if self.pose is not None and math.hypot(x - self.pose[0], y - self.pose[1]) > 0.30:
            self.stop("位姿一帧跳了 %.2f m（定位异常）" % math.hypot(x - self.pose[0], y - self.pose[1]))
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
        elif not self.dry and now - self.last_move > 2.5 and self.last and self.last[0] > 0.03:
            self.stop("发了速度但车 2.5 s 没动（卡住/驱动没接上？）")
            return
        travel = math.hypot(x - self.start_xy[0], y - self.start_xy[1])
        if self.max_dist and travel >= self.max_dist:
            self.stop("到了 --max-dist %.2f m（实际走了 %.2f m）" % (self.max_dist, travel))
            return

        # 4) 控制律
        r = follow_step(self.pts, self.total, x, y, yaw, self.seg,
                        look=self.look, vcruise=self.vcruise, vmax=self.vmax,
                        vmin=self.vmin, kappa_max=self.kappa_max, wmax=self.wmax,
                        goal_tol=self.goal_tol)
        self.seg = r["seg"]
        if not self.checked_start:
            self.checked_start = True
            # 新场地/新图最容易犯的错：位姿或航点表对不上，车根本不在这条线上。
            # 真开出去之前先停，让人重新摆车/对位姿，别让它往斜里冲。
            if self.start_tol and r["off"] > self.start_tol:
                if self.dry:
                    self.get_logger().warn(
                        "车离路线 %.2f m（>%.2f）—— 真跑会在这里停，先摆车/查位姿"
                        % (r["off"], self.start_tol))
                else:
                    self.stop("车离路线 %.2f m（>%.2f），先摆车或检查位姿/航点表"
                              % (r["off"], self.start_tol))
                    return
        if r["done"]:
            self.stop("到终点（投影 %.2f/%.2f m）" % (r["s"], self.total))
            return
        v, w = r["v"], r["w"]
        # 快到 --max-dist 时先降速，别让车带着 0.15 m/s 的动量滑过头
        if self.max_dist:
            remain = self.max_dist - travel
            if remain < 0.12:
                v = min(v, 0.10)

        # 5) 前向保护：扇区内太近就零速（并保持发零速，别让底盘超时乱来）
        fm = self.front_min()
        if fm is not None and fm < self.guard_dist:
            v = 0.0
            w = 0.0
            if not self.blocked_at:
                self.blocked_at = now
            if not self._warned:
                self._warned = True
                self.get_logger().warn("正前方 %.2f m 有东西 → 零速" % fm)
            # 一直挡着就别耗着（3 秒）
            if now - self.blocked_at > 3.0:
                self.stop("正前方 %.2f m 一直有东西" % fm)
                return
        else:
            self.blocked_at = 0.0
            self._warned = False

        self.send(v, w)
        self.last = (v, w, r, fm)
        if now - self.last_status >= 0.5:
            self.last_status = now
            self.write_status()
        if self.csv and now - self.last_csv >= 0.10:
            self.last_csv = now
            self.csv.write("%.2f,%.3f,%.3f,%.1f,%.2f,%+.3f,%.3f,%d,%.3f,%+.1f,%s\n"
                           % (now - self.t0, x, y, math.degrees(yaw), v, w,
                              r["s"], r["seg"], r["off"], math.degrees(r["alpha"]),
                              ("%.2f" % fm) if fm is not None else ""))

    # ---------------------------------------------------------------- 日志
    def report(self):
        if self.done or self.last is None:
            return
        v, w, r, fm = self.last
        self.get_logger().info(
            "v=%.2f w=%+.2f 段%d 投影 %.2f/%.2f m 横向偏差 %.2f 航向差 %+.0f° 前向 %s"
            % (v, w, r["seg"], r["s"], self.total, r["off"],
               math.degrees(r["alpha"]), ("%.2f" % fm) if fm is not None else "-"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--route", default="/home/bianbu/racecar/src/racecar/scripts/out_test.csv")
    ap.add_argument("--vmax", type=float, default=0.40)
    ap.add_argument("--vcruise", type=float, default=0.15)
    ap.add_argument("--vmin", type=float, default=0.12)
    ap.add_argument("--look", type=float, default=0.50)
    ap.add_argument("--kappa-max", type=float, default=2.86)
    ap.add_argument("--wmax", type=float, default=0.77)
    ap.add_argument("--goal-tol", type=float, default=0.15)
    ap.add_argument("--start-tol", type=float, default=0.50,
                    help="起步时车离路线超过这么多米就直接停（0=不检查）")
    ap.add_argument("--guard-dist", type=float, default=0.45)
    ap.add_argument("--guard-deg", type=float, default=25.0)
    ap.add_argument("--max-dist", type=float, default=0.0)
    ap.add_argument("--max-time", type=float, default=300.0)
    ap.add_argument("--log-csv", default="", help="把轨迹/指令写成 CSV（10 Hz）")
    ap.add_argument("--status-file", default="/tmp/follow_status.json",
                    help="给 8088 控制台读的实时状态 JSON")
    ap.add_argument("--dry", action="store_true")
    a, _ = ap.parse_known_args()

    rclpy.init(args=[])
    n = Follower(a)
    try:
        # 不用 rclpy.spin()：停车后还要能立刻退出进程（否则 --max-dist 到了会挂着一个空节点）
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
            n.write_status(done=True)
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
