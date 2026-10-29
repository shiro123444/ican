#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""racecar_web._tick / 脚本模式 / 录制钩子的离线测试（PC 上跑，不需要 ROS）。

Windows 上 RosBridge 初始化会因为没有 rclpy 提前返回，但字段都已经建好；
我们在测试里补一个假 publisher 和假 Twist，就能直接调 _tick()。
"""

import os
import sys
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "car"))

import racecar_web as W  # noqa: E402


def ok(cond, msg):
    if not cond:
        raise AssertionError(msg)


class FakeTwist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0)
        self.angular = types.SimpleNamespace(z=0.0)


class FakePub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append((float(m.linear.x), float(m.angular.z)))


class FakeReplay:
    def __init__(self):
        self.calls = []

    def force_stop(self, reason, brake=True):
        self.calls.append((reason, brake))


def make_bridge():
    b = W.RosBridge("/teleop_cmd_vel")
    # 这条测试验证的是“机械量程 54..126 的夹紧”，把单边上限放到 36°
    with W.STEER_LIMITS["lock"]:
        W.STEER_LIMITS["left"] = 36.0
        W.STEER_LIMITS["right"] = 36.0
    b.available = True
    b.topic = "/teleop_cmd_vel"
    b.pub = FakePub()
    b.Twist = FakeTwist
    b.guard = False          # 这条测试不测雷达
    b.safety = True
    b.steer_trim = 0.0
    b._last_cmd = time.monotonic()
    b._pub_until = time.monotonic() + 1.0
    b._move_start = 0.0
    b._capped = False
    b._latched = False
    b.script_mode = False
    b._script_token = 0
    b._last_script_cmd = 0.0
    b._brake_until = 0.0
    b._brake_last = 0.0
    b._m_on = False
    b._m_end = 0.0
    b._m_bad = False
    return b


def tick(b):
    b._tick()
    return b.pub.msgs[-1] if b.pub.msgs else None


def test_script_publish_and_clamp():
    b = make_bridge()
    tok = b.begin_script()
    ok(tok > 0, "begin_script 应返回 token")
    ok(b.script_command(tok, 1560, 110) is True, "脚本指令应接受")
    ok(tick(b) == (1560.0, 110.0), "脚本发布值")
    ok(b.script_command(tok, 9999, 200) is True, "越界脚本指令应被夹紧而不是拒绝")
    ok(tick(b) == (1680.0, 126.0), "脚本发布值应夹紧")
    # 手动指令 = 接管，旧 token 立即失效
    b.set_command(1500, 90)
    ok(b.script_command(tok, 1560, 90) is False, "手动指令后旧 token 应失效")
    ok(b.script_mode is False, "手动指令后 script_mode 应关闭")


def test_manual_safety_cap():
    b = make_bridge()
    b.safety = True
    b.set_command(1560, 90)
    b._move_start = time.monotonic() - 2.0
    tick(b)
    ok(b._lin == 1500.0, "手动连动超 1.5s 应回中：%s" % b._lin)
    ok(b._latched is True, "手动连动超时应 latch")
    ok(b._capped is True, "手动连动超时应 capped")


def test_manual_unlock_not_rearmed():
    b = make_bridge()
    b.set_safety(False, lease_sec=0)
    b._safety_off_t = time.monotonic() - 9999
    b._last_cmd = time.monotonic() - 9999
    tick(b)
    ok(b.safety is False, "「直到手动上锁」不应被空闲安全网回锁")
    ok(b._safety_manual is True, "应记住 manual 标记")

    b2 = make_bridge()
    b2.set_safety(False, lease_sec=900)
    b2._safety_off_t = time.monotonic() - 9999
    b2._last_cmd = time.monotonic() - 9999
    tick(b2)
    ok(b2.safety is False, "选了 15 分钟有效期就不该被 5 分钟空闲安全网提前回锁")


def test_script_bypasses_cap():
    b = make_bridge()
    b.safety = True
    tok = b.begin_script()
    b.script_command(tok, 1560, 90)
    b._move_start = time.monotonic() - 5.0
    tick(b)
    ok(b._lin == 1560.0, "回放不应被 1.5s 限时切断：%s" % b._lin)
    ok(b._capped is False, "回放不应 capped")


def test_script_watchdog():
    b = make_bridge()
    fake = FakeReplay()
    old = W.REPLAY
    W.REPLAY = fake
    try:
        tok = b.begin_script()
        b.script_command(tok, 1560, 90)
        b._last_script_cmd = time.monotonic() - 1.0
        tick(b)
        ok(fake.calls, "脚本看门狗应通知回放器")
        ok(b.script_mode is False, "看门狗应关闭 script_mode")
        ok(b._lin == 1500.0, "看门狗应回中")
        ok(b.script_command(tok, 1560, 90) is False, "看门狗应让旧 token 失效")
    finally:
        W.REPLAY = old


def test_trim_clamp():
    b = make_bridge()
    b.steer_trim = 20.0
    b.set_command(1560, 120)
    ok(tick(b) == (1560.0, 126.0), "trim 后也要夹到 126")


def test_recorder_hook():
    b = make_bridge()
    rec = W.TR.TeleopRecorder(max_sec=10)
    old = W.REC
    W.REC = rec
    try:
        rec.start("t", time.monotonic())
        now = time.monotonic()
        b._lin, b._ang = 1560.0, 110.0
        b._last_cmd = now
        b._pub_until = now + 1.0
        b._tick()
        doc = rec.stop(time.monotonic())
        ok(doc and doc["blocks"], "录制钩子应录到动作")
        ok(doc["blocks"][0]["speed"] == 60, "录制速度：%s" % doc["blocks"][0]["speed"])
        ok(doc["blocks"][0]["steer"] == 20, "录制转向：%s" % doc["blocks"][0]["steer"])
    finally:
        W.REC = old


def test_recorder_ignores_script():
    b = make_bridge()
    rec = W.TR.TeleopRecorder(max_sec=10)
    old = W.REC
    W.REC = rec
    try:
        rec.start("t", time.monotonic())
        tok = b.begin_script()
        b.script_command(tok, 1560, 90)
        now = time.monotonic()
        b._last_cmd = now
        b._pub_until = now + 1.0
        b._tick()
        doc = rec.stop(time.monotonic())
        ok(doc is not None, "录制应生成 doc")
        ok(not doc.get("blocks"), "回放脚本不应被录进新录制：%s" % doc.get("blocks"))
    finally:
        W.REC = old


def main():
    tests = [
        test_script_publish_and_clamp,
        test_manual_safety_cap,
        test_manual_unlock_not_rearmed,
        test_script_bypasses_cap,
        test_script_watchdog,
        test_trim_clamp,
        test_recorder_hook,
        test_recorder_ignores_script,
    ]
    for t in tests:
        t()
        print("OK  %s" % t.__name__)
    print("\n全部 %d 项通过" % len(tests))


if __name__ == "__main__":
    main()
