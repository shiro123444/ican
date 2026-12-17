#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线验证 map_localizer 的「锁位姿」：不需要 ROS、不需要车。

锁位姿要保证两件事：
  1. 冻结期间 `pose` 一个 bit 都不变，且根本不调用扫描匹配；
  2. 冻结期间仍然按「当前 odom」重算 map→odom —— 也就是 map→base 恒定，
     不会因为现场挪东西导致 RF2O 漂移而把位姿带走。
另外测：`--freeze-flag` 文件存在=冻结、删除=恢复；状态文件里有 frozen 字段。

跑法：python map_anno/test_loc_freeze.py
"""
import math
import os
import sys
import tempfile
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


# ---------------------------------------------------------------- 假 ROS
class _Log:
    def __init__(self):
        self.lines = []

    def info(self, s, *a):
        self.lines.append(("info", s % a if a else s))

    def warn(self, s, *a):
        self.lines.append(("warn", s % a if a else s))


class _Clock:
    def now(self):
        return types.SimpleNamespace(to_msg=lambda: "now")


class _Node:
    def __init__(self, *a, **k):
        self._log = _Log()

    def get_logger(self):
        return self._log

    def get_clock(self):
        return _Clock()

    def create_subscription(self, *a, **k):
        return None

    def create_publisher(self, *a, **k):
        return types.SimpleNamespace(publish=lambda *x: None)

    def create_service(self, *a, **k):
        return None

    def create_timer(self, *a, **k):
        return None

    def destroy_node(self):
        pass


class _TransformStamped:
    def __init__(self):
        self.header = types.SimpleNamespace(stamp=None, frame_id="")
        self.child_frame_id = ""
        self.transform = types.SimpleNamespace(
            translation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
            rotation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        )


class _TF:
    def __init__(self, *a, **k):
        pass

    def sendTransform(self, *a, **k):
        pass

    def lookup_transform(self, *a, **k):
        raise RuntimeError("stub")


def _install_stubs():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        for k, v in attrs.items():
            setattr(m, k, v)
        sys.modules[name] = m
        return m

    rclpy = mod("rclpy", init=lambda *a, **k: None,
                shutdown=lambda *a, **k: None,
                spin=lambda *a, **k: None)
    node = mod("rclpy.node", Node=_Node)
    mod("rclpy.time", Time=type("Time", (), {"from_msg": staticmethod(lambda m: m)}))
    rclpy.node = node
    mod("tf2_ros", Buffer=_TF, TransformListener=_TF, TransformBroadcaster=_TF)
    mod("std_srvs")
    mod("std_srvs.srv", Trigger=object)
    mod("sensor_msgs")
    mod("sensor_msgs.msg", LaserScan=object)
    mod("geometry_msgs")
    mod("geometry_msgs.msg", PoseWithCovarianceStamped=object,
        TransformStamped=_TransformStamped)


_install_stubs()
import map_localizer as ML   # noqa: E402


# ---------------------------------------------------------------- 假地图匹配
class FakeMatcher:
    def __init__(self):
        self.n_score = 0
        self.n_match = 0
        self.score_at = None

    def score(self, pts, x, y, yaw, keep=0.7):
        self.n_score += 1
        self.score_at = (x, y, yaw)
        return 0.02, 0.9

    def match(self, pts, prior, span_xy=0.10, span_yaw=0.06,
              step_xy=0.05, step_yaw=0.03):
        self.n_match += 1
        # 小步修正（0.03 m）：超过 0.06 m 会被「单帧跳变」保护拒掉
        return prior[0] + 0.03, prior[1], prior[2], 0.01, 0.99


def scan_msg(stamp=1.0, n=360, r=3.0):
    """一圈等距点，够 on_scan 的 40 点门槛。"""
    return types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=int(stamp),
                                                                nanosec=int((stamp % 1) * 1e9))),
        angle_min=-math.pi,
        angle_increment=2 * math.pi / n,
        ranges=[r] * n,
    )


def compose(a, b):
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return (ax + c * bx - s * by, ay + s * bx + c * by, at + bt)


class FreezeTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="loc_freeze_")
        self.flag = os.path.join(self.tmp, "hold")
        self.status = os.path.join(self.tmp, "loc_status.json")
        self.m = FakeMatcher()

    def make(self, **kw):
        loc = ML.Localizer(self.m, (1.0, 2.0, 0.3), 3.0, 0.10, 0.06,
                           self.status, **kw)
        # 固定 odom，替代 TF
        self.od = (0.5, -0.2, 0.1)
        loc.odom_base = lambda stamp=None: self.od
        return loc

    def tearDown(self):
        import shutil
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_freeze_keeps_pose_and_skips_match(self):
        open(self.flag, "w").close()
        loc = self.make(freeze_flag=self.flag)
        loc.last_odom = (0.4, -0.2, 0.1)     # 上一帧
        self.od = (0.9, 0.0, 0.2)            # 本帧“漂了” 0.5 m

        before = loc.pose
        loc.on_scan(scan_msg(10.0))

        self.assertEqual(loc.pose, before, "冻结期间 pose 不允许变化")
        self.assertEqual(self.m.n_match, 0, "冻结期间不应该调用扫描匹配")
        self.assertEqual(self.m.n_score, 1, "冻结时仍要在固定位姿上打一次分")
        self.assertEqual(self.m.score_at, before)

        # map→base = map→odom ∘ odom→base，必须恒等于冻结时的 pose
        got = compose(loc.map_odom, self.od)
        for a, b in zip(got, before):
            self.assertAlmostEqual(a, b, places=6)

        # 状态文件要带 frozen
        loc.write_status()
        with open(self.status, encoding="utf-8") as fh:
            txt = fh.read()
        self.assertIn('"frozen": true', txt)

    def test_remove_flag_resumes_matching(self):
        open(self.flag, "w").close()
        loc = self.make(freeze_flag=self.flag)
        loc.last_odom = (0.5, -0.2, 0.1)
        loc.on_scan(scan_msg(10.0))
        self.assertEqual(self.m.n_match, 0)

        os.remove(self.flag)
        loc.last_odom = (0.5, -0.2, 0.1)
        before = loc.pose
        loc.on_scan(scan_msg(11.0))

        self.assertEqual(self.m.n_match, 1, "解冻后应恢复扫描匹配")
        self.assertNotEqual(loc.pose, before, "解冻后应按匹配结果更新位姿")

    def test_flag_absent_starts_unfrozen(self):
        loc = self.make(freeze_flag=self.flag)
        self.assertFalse(loc.frozen())
        loc.last_odom = (0.5, -0.2, 0.1)
        loc.on_scan(scan_msg(10.0))
        self.assertEqual(self.m.n_match, 1)

    def test_freeze_flag_bypassed_by_force(self):
        loc = self.make(freeze=True, freeze_flag=self.flag)
        self.assertTrue(loc.frozen())
        loc.last_odom = (0.5, -0.2, 0.1)
        loc.on_scan(scan_msg(10.0))
        self.assertEqual(self.m.n_match, 0)

    def test_no_flag_configured_never_freezes(self):
        loc = self.make()
        self.assertFalse(loc.frozen())
        loc.last_odom = (0.5, -0.2, 0.1)
        loc.on_scan(scan_msg(10.0))
        self.assertEqual(self.m.n_match, 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
