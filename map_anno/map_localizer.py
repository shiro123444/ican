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

锁位姿（现场把摆放往旧图上对、车不动时用）：
    python3 map_localizer.py --map ... --start=none --freeze-flag /tmp/loc_hold
    touch /tmp/loc_hold     # 冻结：不再用扫描改 pose，map→base 固定
    rm /tmp/loc_hold        # 解冻：恢复扫描匹配

只读 + 只发 TF，不发任何运动指令。
"""
import argparse
import json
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
from std_srvs.srv import Trigger  # noqa: E402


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
    def __init__(self, matcher, start, rate, span_xy, span_yaw, status_file="",
                 freeze=False, freeze_flag="", auto_reloc=True,
                 reloc_min_score=0.25, reloc_frames=6, reloc_max_score=0.12,
                 reloc_cooldown=10.0, reloc_margin=0.70,
                 auto_off_flag="/tmp/loc_auto_off", reloc_max_jump=1.2):
        super().__init__("map_localizer")
        self.m = matcher
        self.pose = start                      # map <- base；None = 等 /initialpose
        # 「锁位姿」：车不动、现场在挪东西时用。冻结后不再用扫描改 pose，
        # 每帧用 当前 odom 反算 map→odom，保证 map→base 恒等于 pose。
        # 否则现场挪挡板会被 RF2O 当成"车在动"，位姿越跑越偏。
        self.freeze = bool(freeze)
        self.freeze_flag = freeze_flag or ""
        self._frozen_state = None
        self.min_gap = 1.0 / max(rate, 0.5)
        self.span_xy = span_xy
        self.span_yaw = span_yaw
        self.last_stamp = -1e9
        self.last_odom = None
        self.n_still = 0
        self.last_score = 9.9
        self.last_good = 0.0
        self.last_score_all = 9.9
        self.map_odom = None
        self.n_ok = 0
        self.n_bad = 0
        self.n_scan = 0
        self.n_pts = 0
        self.n_reset = 0
        self.status_file = status_file
        self.laser_off = (0.07, 0.0, 0.0)      # base_footprint <- laser_link（TF: +0.070）

        # ---- 全图重定位（车被搬动/定位跑飞后自动找回）----
        self.last_pts = None
        self.auto_reloc = bool(auto_reloc)
        self.reloc_min_score = float(reloc_min_score)   # 连续这么差就认为丢了
        self.reloc_frames = int(reloc_frames)           # 连续几次算“丢了”
        self.reloc_max_score = float(reloc_max_score)   # 全图搜索要搜到这么贴合才采用
        self.reloc_good_min = 0.40                      # good 低于它 = 定位丢了
        self.reloc_max_jump = float(reloc_max_jump)     # 热启动时允许的最大位移（米）
        self.reloc_cooldown = float(reloc_cooldown)
        self.reloc_margin = float(reloc_margin)         # 最佳要比次优好这么多倍才采用
        self.bad_streak = 0
        self.n_reloc = 0
        self.last_reloc_t = -1e9
        self.last_static_score_t = 0.0
        self.last_reloc_msg = ""
        self.last_big_t = 0.0           # 上次「中窗口」找回的时刻（限流用）
        # 运行时开关：文件存在 = 关掉自动重定位（网页「自动重定位」勾选框直接写它）
        self.auto_off_flag = auto_off_flag or ""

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
        # 全图重定位：手动触发（网页/命令行都能调），也可以自动（见 _check_lost）
        self.create_service(Trigger, "/localizer/relocalize", self.on_relocalize)
        # 20 Hz 把最新解按「当前时间」重发：nav2 的 transformPose 会按 now 查 TF，
        # 只在匹配时（3 Hz）发的话最新数据总比 now 旧 0.3 s，就会 extrapolation 失败。
        self.create_timer(0.05, self.rebroadcast)
        if start is None:
            self.get_logger().info("map_localizer 启动：start=none，等 /initialpose（控制台地图页点位置）"
                                   "  rate=%.1f Hz" % rate)
        else:
            self.get_logger().info("map_localizer 启动：start=(%.2f, %.2f, %.1f°)  rate=%.1f Hz"
                                   % (start[0], start[1], math.degrees(start[2]), rate))
        if self.freeze_flag:
            self.get_logger().info("锁位姿开关：%s 存在时冻结（touch 锁 / rm 解锁）"
                                   % self.freeze_flag)
        elif self.freeze:
            self.get_logger().info("锁位姿：启动即冻结（--freeze）")
        self.get_logger().info(
            "全图重定位：%s（差评阈值 %.2f×%d 次，采用阈值 %.2f/好 %.0f%%，冷却 %.0fs）"
            "  服务 /localizer/relocalize  运行时开关 %s"
            % ("自动+手动" if self.auto_reloc else "仅手动", self.reloc_min_score,
               self.reloc_frames, self.reloc_max_score,
               (1 - self.reloc_margin) * 100, self.reloc_cooldown,
               (self.auto_off_flag or "-") + " (存在=关自动)"))

    # ---------------------------------------------------------------- 全图重定位
    def on_relocalize(self, _req, resp):
        ok, msg = self.relocalize("手动")
        resp.success = bool(ok)
        resp.message = msg
        return resp

    def relocalize(self, why="手动"):
        """全图搜索一次；只有搜到的位姿足够贴合才采用（避免跳到错误位置）。"""
        if not self.last_pts:
            return False, "还没有有效激光帧"
        t0 = time.time()
        try:
            res = self.m.global_match(self.last_pts)
        except Exception as exc:                       # noqa: BLE001
            self.last_reloc_msg = "全图搜索异常: %s" % exc
            self.get_logger().error(self.last_reloc_msg)
            return False, self.last_reloc_msg
        dt = time.time() - t0
        if not res:
            self.last_reloc_msg = "全图搜索没有候选（地图里没有自由格？）"
            return False, self.last_reloc_msg
        bx, by, bw, bsc, bgd = res[0]
        second = res[1][3] if len(res) > 1 else 9.9
        self.last_reloc_t = time.time()
        # 冷启动（还没有位姿）才用「全局最佳」做门槛；热启动下面按「附近候选」判断，
        # 否则全局最佳质量差会把一个本来能用的附近细化也一起否掉。
        if self.pose is None and (bsc > self.reloc_max_score or bgd < 0.4):
            self.last_reloc_msg = ("全图搜索不理想（%s）：最好 score=%.3f good=%.0f%% "
                                   "位置 (%.2f, %.2f, %.1f°) — 没有采用，位姿保持不变"
                                   % (why, bsc, bgd * 100, bx, by, math.degrees(bw)))
            self.get_logger().warn(self.last_reloc_msg)
            return False, self.last_reloc_msg
        # 选候选：策略在 scan_match.pick_reloc_candidate（纯函数，离线可测）
        old = self.pose
        cand, pick = SM.pick_reloc_candidate(
            res, old, self.reloc_max_score, self.reloc_max_jump, self.reloc_margin)
        if cand is None and pick == "ambiguous":
            # score70 只取最好的 70% 点，对“空旷场地里位置整体偏了”不够敏感。
            # 歧义时用**全部点**把前几名复核一遍：那个分数才是真正能分出对错的。
            ranked = []
            for c in res[:4]:
                s_all, _g_all = self.m.score(self.last_pts, c[0], c[1], c[2],
                                             keep=1.0)
                ranked.append((s_all, c))
            ranked.sort(key=lambda t: t[0])
            b_all = ranked[0][0]
            s_all2 = ranked[1][0] if len(ranked) > 1 else 9.9
            if b_all <= self.reloc_max_score and b_all < self.reloc_margin * s_all2:
                cand = ranked[0][1]
                pick = "cold-all"
                self.get_logger().info(
                    "歧义复核：全部点 %.3f < 次优 %.3f × %.2f → 采用 (%.2f, %.2f, %.1f°)"
                    % (b_all, s_all2, self.reloc_margin,
                       cand[0], cand[1], math.degrees(cand[2])))
        if cand is None:
            if pick == "empty":
                self.last_reloc_msg = "全图搜索没有候选（地图里没有自由格？）"
            elif pick == "bad":
                self.last_reloc_msg = (
                    "全图搜索不理想（%s）：最好 score=%.3f good=%.0f%% "
                    "位置 (%.2f, %.2f, %.1f°) — 没有采用，位姿保持不变"
                    % (why, bsc, bgd * 100, bx, by, math.degrees(bw)))
            elif pick == "far":
                d = math.hypot(bx - old[0], by - old[1])
                self.last_reloc_msg = (
                    "全图搜索（%s）：最好的候选 (%.2f, %.2f, %.1f°) 在 %.2f m 外，"
                    "超过 %.1f m 不跳（对称场地容易翻到房间另一头）；"
                    "位姿保持不变。确实搬动过车就手点一次车位 / RViz 2D Pose Estimate。"
                    % (why, bx, by, math.degrees(bw), d, self.reloc_max_jump))
            else:
                sx, sy, sw = res[1][0], res[1][1], res[1][2]
                self.last_reloc_msg = (
                    "全图搜索有歧义（%s）：最好 (%.2f, %.2f, %.1f°) score=%.3f，"
                    "次优 (%.2f, %.2f, %.1f°) score=%.3f（要求好 %.0f%%）"
                    "— 没有采用，位姿保持不变"
                    % (why, bx, by, math.degrees(bw), bsc,
                       sx, sy, math.degrees(sw), second,
                       (1 - self.reloc_margin) * 100))
            self.get_logger().warn(self.last_reloc_msg)
            return False, self.last_reloc_msg
        bx, by, bw, bsc, bgd = cand
        warm = (pick == "warm")
        if warm:
            self.get_logger().info(
                "热启动细化（%s）：(%.2f, %.2f, %.1f°) score=%.3f（离原位置 %.2f m）"
                % (why, bx, by, math.degrees(bw), bsc,
                   math.hypot(bx - old[0], by - old[1])))
        self.pose = (bx, by, SM.wrap(bw))
        self.last_odom = None
        self.map_odom = None
        self.last_stamp = -1e9
        self.n_reset += 1
        self.n_reloc += 1
        self.bad_streak = 0
        self.last_score, self.last_good = bsc, bgd
        try:
            self.last_score_all = self.m.score(self.last_pts, bx, by, bw,
                                               keep=1.0)[0]
        except Exception:  # noqa: BLE001
            self.last_score_all = bsc
        self.publish(None)
        self.last_reloc_msg = (
            "已重定位（%s%s）：(%.2f, %.2f, %.1f°)  score=%.3f good=%.0f%%  次优=%.3f  %.1fs"
            % (why, "·附近细化" if warm else "", bx, by, math.degrees(bw),
               bsc, bgd * 100, second, dt))
        if ambiguous:
            self.last_reloc_msg += "  [前两名同地，按最佳采用]"
        if old is not None:
            self.last_reloc_msg += "  原 (%.2f, %.2f, %.1f°)" % (
                old[0], old[1], math.degrees(old[2]))
        self.get_logger().warn(self.last_reloc_msg)
        return True, self.last_reloc_msg

    def auto_active(self):
        """自动重定位现在有没有开（启动参数 + 运行时开关文件）。"""
        if not self.auto_reloc:
            return False
        if self.auto_off_flag:
            try:
                return not os.path.exists(self.auto_off_flag)
            except OSError:
                return True
        return True

    def _check_lost(self, sc, gd=None, allow=True):
        """连续多帧对不上 → 认为定位丢了；静止且自动模式下跑一次全图重定位。

        判据用 **good**（有多少比例的点离墙 <15 cm），不用 score/all：
        - score70 会丢掉最差的 30%，圆角/空旷场地里位姿偏了它照样 0.05~0.08；
        - all（平均距离）会被“从门口/缝隙射出去、本来就打不到墙”的点污染，
          本站实测：位姿完全正确时 all 也有 0.23。
        good 区分度最好：正确 0.62~0.90，明显偏了 0.09~0.30。
        """
        bad = sc > self.reloc_min_score or (
            gd is not None and gd < self.reloc_good_min)
        if bad:
            self.bad_streak += 1
        else:
            self.bad_streak = 0
        if not allow or not self.auto_active() or self.bad_streak < self.reloc_frames:
            return
        if time.time() - self.last_reloc_t < self.reloc_cooldown:
            return
        self.get_logger().warn("连续 %d 次匹配不佳（score=%.2f）→ 尝试全图重定位"
                               % (self.bad_streak, sc))
        self.relocalize("自动·连续偏")


    # ---------------------------------------------------------------- 锁位姿
    def frozen(self):
        if self.freeze:
            return True
        if self.freeze_flag:
            try:
                return os.path.exists(self.freeze_flag)
            except OSError:
                return False
        return False

    def _log_frozen(self, on):
        if self._frozen_state == on:
            return
        self._frozen_state = on
        if on:
            self.get_logger().warn("已冻结位姿：不再用扫描纠正；map→base 固定在 (%.2f, %.2f, %.1f°)"
                                   % (self.pose[0], self.pose[1], math.degrees(self.pose[2])))
        else:
            self.get_logger().info("已解除冻结：恢复扫描匹配")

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
            d = {
                "t": round(time.time(), 2),
                "waiting": self.pose is None,
                "frozen": self.frozen(),
                "auto": self.auto_active(),
                "x": 0.0 if self.pose is None else round(self.pose[0], 3),
                "y": 0.0 if self.pose is None else round(self.pose[1], 3),
                "yaw": 0.0 if self.pose is None else round(self.pose[2], 4),
                "score": round(self.last_score, 4),
                "good": round(self.last_good, 3),
                "all": round(self.last_score_all, 4),
                "ok": self.n_ok, "bad": self.n_bad, "reset": self.n_reset,
                "reloc": self.n_reloc, "lost": self.bad_streak,
                # 最近一次重定位的结论（网页刷新后也能看到上次结果）
                "msg": self.last_reloc_msg,
            }
            with open(self.status_file, "w", encoding="utf-8") as fh:
                fh.write(json.dumps(d, ensure_ascii=False) + "\n")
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
        # 冻结时必须按「当前 odom」重算，不能只是重发上一帧：
        # 现场挪东西会让 RF2O 输出漂移，重发旧 map→odom 会让 map→base 跟着漂。
        if self.frozen() and self.pose is not None:
            self.publish(None)
            return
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
        self.last_pts = pts

        # 还没位姿：自动模式直接全图找一次（不用人手点位置）
        if self.pose is None:
            if self.auto_active() and time.time() - self.last_reloc_t > 5.0:
                self.relocalize("自动·等初始位姿")
            return

        # 先验：上一帧位姿 + odom 增量
        od = self.odom_base(msg.header.stamp) or self.odom_base()
        prior = self.pose
        od_step = 0.0
        if od is not None and self.last_odom is not None:
            od_step = math.hypot(od[0] - self.last_odom[0],
                                 od[1] - self.last_odom[1])
            prior = compose(self.pose, compose(inv(self.last_odom), od))
        self.last_odom = od

        # 冻结：完全不改 pose，只在固定位姿上打一次分（现场对图时看趋势用）。
        # 注意：这里也不做「静止跳过」那套判断，因为目标就是让位姿一动不动。
        if self.frozen():
            self._log_frozen(True)
            sc, gd = self.m.score(pts, self.pose[0], self.pose[1], self.pose[2])
            self.last_score, self.last_good = sc, gd
            self.n_ok += 1
            self.publish(msg.header.stamp)
            return
        self._log_frozen(False)

        # 车没动就别匹配：走廊这种长直/对称场景里，扫描匹配会**沿墙滑移**——
        # 2026-10-24 21:20 实测车停着（odom 一动不动），位姿却从
        # (-4.68,3.35) 慢慢爬到 (-4.18,2.83)，0.7 m / 4 s。
        # 静止时 odom 先验就是准的，直接保持，等车真动了再匹配。
        if od_step < 0.008:
            self.n_still += 1
        else:
            self.n_still = 0
        if self.n_still >= 3:
            # 车上搬动/被挡住时 odom 往往是静的，位姿就再也纠正不回来了。
            # 所以静止时也要隔一会儿评一次分，连续偏差才触发全图重定位。
            now = time.time()
            if now - self.last_static_score_t > 1.5:
                self.last_static_score_t = now
                sc, gd = self.m.score(pts, self.pose[0], self.pose[1], self.pose[2])
                sc_all, _ = self.m.score(pts, self.pose[0], self.pose[1],
                                         self.pose[2], keep=1.0)
                self.last_score, self.last_good = sc, gd
                self.last_score_all = sc_all
                self._check_lost(sc, gd, allow=True)
            self.n_ok += 1
            self.publish(msg.header.stamp)
            return

        x, y, yaw, sc, gd = self.m.match(pts, prior, span_xy=self.span_xy,
                                         span_yaw=self.span_yaw)
        # 车转得快 / 里程计不准时，小窗口（±10 cm/±3.4°）会跟不上，位姿就滑走了。
        # 这时先在「中窗口」再找一次（±45 cm/±17°，约 0.3~0.8 s），
        # 明显更贴合就用它 —— 比全图搜索快 10 倍，也不会跳到半张图外。
        big = False
        now_m = time.time()
        if sc > 0.15 and now_m - self.last_big_t > 0.6:
            self.last_big_t = now_m
            x2, y2, yaw2, sc2, gd2 = self.m.match(
                pts, prior, span_xy=0.45, span_yaw=0.30,
                step_xy=0.05, step_yaw=0.04)
            if sc2 < sc:
                x, y, yaw, sc, gd = x2, y2, yaw2, sc2, gd2
                big = True
        self.last_score, self.last_good = sc, gd
        # 全部点复核：score70 会丢掉最差的 30%，空旷场地里“整体偏了一点”也能蒙过去。
        # 用全部点算一遍，太差就不更新（防止位姿沿着长墙慢慢滑走）。
        sc_all, _ = self.m.score(pts, x, y, yaw, keep=1.0)
        self.last_score_all = sc_all
        if sc > 0.20 or sc_all > 0.30:
            # 匹配不可信（挡住/打滑/贴墙/换场地）：不采用这次纠正，
            # **但必须把 odom 增量吃进去**。以前这里直接 return，车走了位姿还停在原地，
            # 下一帧的先验就永远落后，越跑越偏；连续几帧差评就直接甩出去几十厘米。
            self.pose = (prior[0], prior[1], wrap(prior[2]))
            self.n_bad += 1
            # 行进中不自动重定位（跳一下会让控制器跟着跳），只累计偏差；
            # 停车后的静止评分会接手触发。
            self._check_lost(sc, gd, allow=False)
            if self.n_bad % 10 == 1:
                self.get_logger().warn("匹配不佳 score=%.2f all=%.2f good=%.0f%%，只走里程计"
                                       % (sc, sc_all, gd * 100))
            self.publish(msg.header.stamp)
            return
        # 单帧跳太远也不信：允许量 = 6 cm + 1.5×odom 本帧位移。
        # 否则一旦匹配落到旁边一条“看起来也像”的走廊，位姿会被拖走。
        shift = math.hypot(x - prior[0], y - prior[1])
        limit = 0.06 + 1.5 * od_step
        if big and sc < 0.10:
            limit = max(limit, 0.60)      # 中窗口明显更贴合：允许一次较大纠正
        if shift > limit:
            # 例外：如果「跳过去」明显比「留在原地」更贴合（同一个地方的两个极小值，
            # 比如车停下后差 15~20 cm），允许原地纠偏。否则会永远卡在差的那个极小值上
            # —— 之前就看到 0.18 m 的跳变每帧被拒、score 在 0.05/0.18 之间来回跳。
            sc_cur, gd_cur = self.m.score(pts, self.pose[0], self.pose[1],
                                          self.pose[2])
            if shift < 0.40 and sc < sc_cur - 0.05:
                self.get_logger().info(
                    "原地纠偏 %.2f m（score %.2f→%.2f）" % (shift, sc_cur, sc))
            else:
                self.n_bad += 1
                self.last_score, self.last_good = sc_cur, gd_cur
                if self.n_bad % 10 == 1:
                    self.get_logger().warn(
                        "匹配跳变 %.2f m（本帧 odom 只走 %.2f m），保持原位姿"
                        % (shift, od_step))
                return
        self.n_ok += 1
        self.bad_streak = 0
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
        self.get_logger().info("收到 %d 帧 / 有效点 %d / 成功 %d / 放弃 %d  位姿 (%.2f, %.2f, %.1f°) "
                               "score=%.3f%s"
                               % (self.n_scan, self.n_pts, self.n_ok, self.n_bad,
                                  self.pose[0], self.pose[1], math.degrees(self.pose[2]),
                                  self.last_score,
                                  "  [冻结·只读评分]" if self.frozen() else ""))
        self.n_scan = self.n_pts = self.n_ok = self.n_bad = 0
        self.n_ok = self.n_bad = 0
        if self.n_reloc:
            self.get_logger().info("全图重定位 %d 次，最近：%s"
                                   % (self.n_reloc, self.last_reloc_msg))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="/home/bianbu/racecar/src/racecar/map/test_map.yaml")
    ap.add_argument("--start", default="-6.98,4.85,-35.1")   # x,y,yaw度；none = 等 /initialpose
    ap.add_argument("--rate", type=float, default=3.0)
    ap.add_argument("--span-xy", type=float, default=0.10)
    ap.add_argument("--span-yaw", type=float, default=0.06)
    ap.add_argument("--status-file", default="/tmp/loc_status.json")
    ap.add_argument("--freeze", action="store_true",
                    help="启动即锁位姿：不再用扫描改 pose（现场对图/挪东西时用）")
    ap.add_argument("--freeze-flag", default="",
                    help="运行中锁位姿开关：该文件存在=冻结，删除=恢复（例如 /tmp/loc_hold）")
    ap.add_argument("--auto-reloc", dest="auto_reloc", action="store_true", default=True,
                    help="静止时连续对不上就自动全图重定位（默认开）")
    ap.add_argument("--no-auto-reloc", dest="auto_reloc", action="store_false",
                    help="关闭自动全图重定位（仍可手动调用 /localizer/relocalize）")
    ap.add_argument("--reloc-min-score", type=float, default=0.25,
                    help="连续差到这个分数就认为定位丢了（默认 0.25）")
    ap.add_argument("--reloc-frames", type=int, default=6,
                    help="连续差几次才触发（默认 6；静止时约 1.5 s 评一次）")
    ap.add_argument("--reloc-max-score", type=float, default=0.12,
                    help="全图搜索要贴合到这个分数才采用（默认 0.12）")
    ap.add_argument("--reloc-cooldown", type=float, default=10.0,
                    help="两次全图重定位最短间隔 s（默认 10）")
    ap.add_argument("--reloc-margin", type=float, default=0.70,
                    help="最佳候选的 score 要小于次优的这个倍数才采用（默认 0.70；防对称歧义）")
    ap.add_argument("--auto-off-flag", default="/tmp/loc_auto_off",
                    help="运行时关自动重定位的开关文件：存在=关（网页勾选框写它）")
    ap.add_argument("--reloc-max-jump", type=float, default=1.2,
                    help="热启动重定位时允许的最大位移 m（默认 1.2；防对称场地翻到另一头）")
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
    n = Localizer(m, start, a.rate, a.span_xy, a.span_yaw, a.status_file,
                  freeze=a.freeze, freeze_flag=a.freeze_flag,
                  auto_reloc=a.auto_reloc, reloc_min_score=a.reloc_min_score,
                  reloc_frames=a.reloc_frames, reloc_max_score=a.reloc_max_score,
                  reloc_cooldown=a.reloc_cooldown, reloc_margin=a.reloc_margin,
                  auto_off_flag=a.auto_off_flag, reloc_max_jump=a.reloc_max_jump)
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
