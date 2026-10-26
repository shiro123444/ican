#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用「扫描 vs 地图」匹配直接发 map→odom —— 替代 AMCL（这块板子上 AMCL 一帧都不吃）。

为什么要有这个：nav2 的 AMCL 在本机实测会丢弃 100% 的激光
（`timestamp earlier than all the data in the transform cache`），换了里程计/限流/UDP/清 DDS 都没用；
slam_toolbox 的 localization 模式又需要 .posegraph（车上没有）。所以直接用地图 + 扫描自己算位姿。

用法（由 run_task1.py --loc 启动）：
    ros2 run ... / python3 map_localizer.py --ros-args \
        -p map:=/home/bianbu/racecar/src/racecar/map/test_map.yaml \
        -p start:="-6.98,4.85,-35.1" -p rate:=3.0

只读 + 只发 TF，不发任何运动指令。
"""
import argparse
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scan_match as SM  # noqa: E402

import rclpy  # noqa: E402
import tf2_ros  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402


def compose(a, b):
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return (ax + c * bx - s * by, ay + s * bx + c * by, at + bt)


def inv(p):
    x, y, t = p
    c, s = math.cos(t), math.sin(t)
    return (-c * x - s * y, s * x - c * y, -t)


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Localizer(Node):
    def __init__(self, matcher, start, rate, span_xy, span_yaw, status_file=""):
        super().__init__("map_localizer")
        self.m = matcher
        self.pose = start                      # map <- base；None = 等 /initialpose
        self.min_gap = 1.0 / max(rate, 0.5)
        self.span_xy = span_xy
        self.span_yaw = span_yaw
        self.last_stamp = -1e9
        self.last_odom = None
        self.n_still = 0
        self.last_score = 9.9
        self.last_good = 0.0
        self.map_odom = None
        self.n_ok = 0
        self.n_bad = 0
        self.n_scan = 0
        self.n_pts = 0
        self.n_reset = 0
        self.status_file = status_file
        self.laser_off = (-0.07, 0.0, 0.0)     # base_footprint <- laser_link

        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.br = tf2_ros.TransformBroadcaster(self)
        self.pub = self.create_publisher(TransformStamped, "/localizer/tf", 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        # 控制台在地图上点了位置/朝向就发这里（标准话题，AMCL 已静音，不会抢）
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose",
                                 self.on_initial_pose, 10)
        self.create_timer(5.0, self.report)
        self.create_timer(1.0, self.write_status)
        # 20 Hz 把最新解按「当前时间」重发：nav2 的 transformPose 会按 now 查 TF，
        # 只在匹配时（3 Hz）发的话最新数据总比 now 旧 0.3 s，就会 extrapolation 失败。
        self.create_timer(0.05, self.rebroadcast)
        if start is None:
            self.get_logger().info("map_localizer 启动：start=none，等 /initialpose（控制台地图页点位置）"
                                   "  rate=%.1f Hz" % rate)
        else:
            self.get_logger().info("map_localizer 启动：start=(%.2f, %.2f, %.1f°)  rate=%.1f Hz"
                                   % (start[0], start[1], math.degrees(start[2]), rate))

    # ---------------------------------------------------------------- 初始位姿
    def on_initial_pose(self, msg):
        p = msg.pose.pose
        x, y = p.position.x, p.position.y
        yaw = yaw_of(p.orientation)
        self.pose = (x, y, yaw)
        # 关键：odom 参考一起清掉，否则下一帧会把「旧 odom 增量」叠到新位姿上
        self.last_odom = None
        self.map_odom = None
        self.last_stamp = -1e9
        self.n_reset += 1
        self.get_logger().info("收到 /initialpose → 重置位姿 (%.2f, %.2f, %.1f°)"
                               % (x, y, math.degrees(yaw)))
        # 立刻发一次 map→odom，控制台/循迹不用等下一帧匹配
        self.publish(None)

    def write_status(self):
        if not self.status_file:
            return
        try:
            with open(self.status_file, "w", encoding="utf-8") as fh:
                fh.write('{"t": %.2f, "waiting": %s, "x": %.3f, "y": %.3f, "yaw": %.4f, '
                         '"score": %.4f, "good": %.3f, "ok": %d, "bad": %d, "reset": %d}\n'
                         % (time.time(),
                            "true" if self.pose is None else "false",
                            0.0 if self.pose is None else self.pose[0],
                            0.0 if self.pose is None else self.pose[1],
                            0.0 if self.pose is None else self.pose[2],
                            self.last_score, self.last_good, self.n_ok, self.n_bad,
                            self.n_reset))
        except OSError:
            pass

    # ---------------------------------------------------------------- TF
    def odom_base(self, stamp=None):
        for t in ([Time.from_msg(stamp)] if stamp is not None else []) + [Time()]:
            try:
                tr = self.buf.lookup_transform("odom", "base_footprint", t)
                q = tr.transform.rotation
                return (tr.transform.translation.x, tr.transform.translation.y, yaw_of(q))
            except Exception:
                continue
        return None

    def rebroadcast(self):
        if self.map_odom is None:
            return
        self._send(self.map_odom, self.get_clock().now().to_msg())

    def publish(self, stamp):
        od = self.odom_base()
        if od is None:
            return
        self.map_odom = compose(self.pose, inv(od))
        self._send(self.map_odom, self.get_clock().now().to_msg())

    def _send(self, mo, stamp):
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "map"
        tf.child_frame_id = "odom"
        tf.transform.translation.x = mo[0]
        tf.transform.translation.y = mo[1]
        tf.transform.rotation.z = math.sin(mo[2] / 2)
        tf.transform.rotation.w = math.cos(mo[2] / 2)
        self.br.sendTransform(tf)
        self.pub.publish(tf)

    # ---------------------------------------------------------------- 主循环
    def on_scan(self, msg):
        self.n_scan += 1
        if self.pose is None:          # 还没收到 /initialpose，不做匹配
            return
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if st - self.last_stamp < self.min_gap:
            return
        self.last_stamp = st

        # 扫描点（base 系）
        pts = []
        a0, inc = msg.angle_min, msg.angle_increment
        ox, oy, _ = self.laser_off
        for i, r in enumerate(msg.ranges):
            try:
                r = float(r)
            except (TypeError, ValueError):
                continue
            if not (0.15 <= r <= 6.0) or not math.isfinite(r):
                continue
            a = a0 + i * inc
            pts.append((r * math.cos(a) + ox, r * math.sin(a) + oy))
        self.n_pts = len(pts)
        if len(pts) < 40:
            return
        pts = SM.thin(pts, 80)

        # 先验：上一帧位姿 + odom 增量
        od = self.odom_base(msg.header.stamp) or self.odom_base()
        prior = self.pose
        od_step = 0.0
        if od is not None and self.last_odom is not None:
            od_step = math.hypot(od[0] - self.last_odom[0],
                                 od[1] - self.last_odom[1])
            prior = compose(self.pose, compose(inv(self.last_odom), od))
        self.last_odom = od

        # 车没动就别匹配：走廊这种长直/对称场景里，扫描匹配会**沿墙滑移**——
        # 2026-10-24 21:20 实测车停着（odom 一动不动），位姿却从
        # (-4.68,3.35) 慢慢爬到 (-4.18,2.83)，0.7 m / 4 s。
        # 静止时 odom 先验就是准的，直接保持，等车真动了再匹配。
        if od_step < 0.008:
            self.n_still += 1
        else:
            self.n_still = 0
        if self.n_still >= 3:
            self.n_ok += 1
            self.publish(msg.header.stamp)
            return

        x, y, yaw, sc, gd = self.m.match(pts, prior, span_xy=self.span_xy,
                                         span_yaw=self.span_yaw)
        self.last_score, self.last_good = sc, gd
        if sc > 0.20:
            # 匹配不上（地图不对/被挡住/打滑/贴着墙）：保持原位姿，别乱跳。
            # 阈值 0.20：正常场地 score 是 0.01~0.03；新场地拿旧地图跑时 score ≈0.24，
            # 这时宁可信人手点的位姿，也不要让它把人点的位置慢慢拖走。
            self.n_bad += 1
            if self.n_bad % 10 == 1:
                self.get_logger().warn("匹配不佳 score=%.2f good=%.0f%%，保持原位姿" % (sc, gd * 100))
            return
        # 单帧跳太远也不信：允许量 = 6 cm + 1.5×odom 本帧位移。
        # 否则一旦匹配落到旁边一条“看起来也像”的走廊，位姿会被拖走。
        shift = math.hypot(x - prior[0], y - prior[1])
        if shift > 0.06 + 1.5 * od_step:
            self.n_bad += 1
            if self.n_bad % 10 == 1:
                self.get_logger().warn(
                    "匹配跳变 %.2f m（本帧 odom 只走 %.2f m），保持原位姿"
                    % (shift, od_step))
            return
        self.n_ok += 1
        # 轻滤波，减少抖动
        nx = 0.65 * x + 0.35 * self.pose[0]
        ny = 0.65 * y + 0.35 * self.pose[1]
        nyaw = self.pose[2] + 0.65 * wrap(yaw - self.pose[2])
        self.pose = (nx, ny, wrap(nyaw))
        self.publish(msg.header.stamp)

    def report(self):
        if self.pose is None:
            self.get_logger().info("等初始位姿（/initialpose）：收到 %d 帧" % self.n_scan)
            self.n_scan = 0
            return
        self.get_logger().info("收到 %d 帧 / 有效点 %d / 成功 %d / 放弃 %d  位姿 (%.2f, %.2f, %.1f°) score=%.3f"
                               % (self.n_scan, self.n_pts, self.n_ok, self.n_bad,
                                  self.pose[0], self.pose[1], math.degrees(self.pose[2]),
                                  self.last_score))
        self.n_scan = self.n_pts = self.n_ok = self.n_bad = 0
        self.n_ok = self.n_bad = 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="/home/bianbu/racecar/src/racecar/map/test_map.yaml")
    ap.add_argument("--start", default="-6.98,4.85,-35.1")   # x,y,yaw度；none = 等 /initialpose
    ap.add_argument("--rate", type=float, default=3.0)
    ap.add_argument("--span-xy", type=float, default=0.10)
    ap.add_argument("--span-yaw", type=float, default=0.06)
    ap.add_argument("--status-file", default="/tmp/loc_status.json")
    a, _ = ap.parse_known_args()

    yml = a.map
    pgm = yml.rsplit(".", 1)[0] + ".pgm"
    t0 = __import__("time").time()
    m = SM.Matcher(pgm, yml)
    if a.start.strip().lower() in ("none", "wait", ""):
        start = None
    else:
        x, y, yaw = [float(v) for v in a.start.split(",")]
        start = (x, y, math.radians(yaw))

    rclpy.init(args=[])
    n = Localizer(m, start, a.rate, a.span_xy, a.span_yaw, a.status_file)
    n.get_logger().info("地图 %s  表面距离场 %.2f s" % (os.path.basename(pgm), __import__("time").time() - t0))
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
