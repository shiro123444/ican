#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""只读驾驶日志：记录指令、位姿、前向距离和定位 score。

不发布任何控制指令，可以边手动开边记。
输出 CSV 列：
  t, x, y, yaw_deg, cmd_v, cmd_steer, tel_lin, tel_ang, front, score, good

用法：
  python3 drive_logger.py --sec 300
"""
import argparse
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class DriveLogger(Node):
    def __init__(self, args):
        super().__init__("drive_logger")
        self.args = args
        self.cmd_v = 0.0
        self.cmd_steer = 0.0
        self.tel_lin = 1500.0
        self.tel_ang = 90.0
        self.scan = None
        self.scan_time = 0.0
        self.loc_score = None
        self.loc_good = None
        self.next_loc = 0.0
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.create_subscription(Twist, "/car_cmd_vel", self.on_cmd, 10)
        self.create_subscription(Twist, "/teleop_cmd_vel", self.on_tel, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.t0 = time.time()
        self.fh = open(args.out, "w", encoding="utf-8", newline="\n")
        self.fh.write("t,x,y,yaw_deg,ox,oy,oyaw_deg,cmd_v,cmd_steer,"
                      "tel_lin,tel_ang,front,score,good\n")
        self.n = 0
        self.create_timer(1.0 / max(1.0, args.rate), self.tick)
        print("logging -> %s (%.0f s, %.0f Hz)"
              % (args.out, args.sec, args.rate), flush=True)

    def on_cmd(self, m):
        self.cmd_v, self.cmd_steer = float(m.linear.x), float(m.angular.z)

    def on_tel(self, m):
        self.tel_lin, self.tel_ang = float(m.linear.x), float(m.angular.z)

    def on_scan(self, m):
        self.scan = m
        self.scan_time = time.time()

    def front_min(self):
        m = self.scan
        if m is None or time.time() - self.scan_time > 0.6:
            return None
        best = 9.9
        for i, r in enumerate(m.ranges):
            try:
                r = float(r)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(r) or r < 0.12 or r > 6.0:
                continue
            a = m.angle_min + i * m.angle_increment
            if abs(wrap(a)) > math.radians(25.0):
                continue
            if r < best:
                best = r
        return None if best > 8.0 else best

    def loc(self):
        now = time.time()
        if now >= self.next_loc:
            self.next_loc = now + 0.5
            try:
                with open("/tmp/loc_status.json", "r", encoding="utf-8") as fh:
                    d = json.load(fh)
                self.loc_score = d.get("score")
                self.loc_good = d.get("good")
            except (OSError, ValueError):
                pass
        return self.loc_score, self.loc_good

    def tick(self):
        if time.time() - self.t0 >= self.args.sec:
            self.finish()
            return
        x = y = yaw = None
        ox = oy = oyaw = None
        try:
            tr = self.buf.lookup_transform("map", "base_footprint", Time())
            x = tr.transform.translation.x
            y = tr.transform.translation.y
            yaw = math.degrees(yaw_of(tr.transform.rotation))
        except Exception:  # noqa: BLE001
            pass
        try:
            tr = self.buf.lookup_transform("odom", "base_footprint", Time())
            ox = tr.transform.translation.x
            oy = tr.transform.translation.y
            oyaw = math.degrees(yaw_of(tr.transform.rotation))
        except Exception:  # noqa: BLE001
            pass
        sc, gd = self.loc()
        fm = self.front_min()
        self.fh.write("%.2f,%s,%s,%s,%s,%s,%s,%.3f,%+.3f,%.0f,%.0f,%s,%s,%s\n" % (
            time.time() - self.t0,
            ("%.3f" % x) if x is not None else "",
            ("%.3f" % y) if y is not None else "",
            ("%.1f" % yaw) if yaw is not None else "",
            ("%.3f" % ox) if ox is not None else "",
            ("%.3f" % oy) if oy is not None else "",
            ("%.1f" % oyaw) if oyaw is not None else "",
            self.cmd_v, self.cmd_steer, self.tel_lin, self.tel_ang,
            ("%.2f" % fm) if fm is not None else "",
            ("%.4f" % sc) if sc is not None else "",
            ("%.3f" % gd) if gd is not None else ""))
        self.fh.flush()
        self.n += 1

    def finish(self):
        try:
            self.fh.close()
        except OSError:
            pass
        print("done %d samples -> %s" % (self.n, self.args.out), flush=True)
        raise SystemExit(0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/tmp/drive_log.csv")
    ap.add_argument("--sec", type=float, default=300.0)
    ap.add_argument("--rate", type=float, default=10.0)
    a = ap.parse_args()
    rclpy.init()
    n = DriveLogger(a)
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            if not n.fh.closed:
                n.fh.close()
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


if __name__ == "__main__":
    main()
