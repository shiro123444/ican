#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""racecar_web._tick / 脚本模式 / 录制钩子的离线测试（PC 上跑，不需要 ROS）。

Windows 上 RosBridge 初始化会因为没有 rclpy 提前返回，但字段都已经建好；
我们在测试里补一个假 publisher 和假 Twist，就能直接调 _tick()。
"""

import os
import sys
import tempfile
import time
import types
from unittest.mock import patch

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


def test_vehicle_lock_output():
    b = make_bridge()
    b.cmd_pub, b.competition_stop = FakePub(), FakePub()
    b.vehicle = types.SimpleNamespace(mode='idle')
    for mode in ('saving', 'stopped', 'finished'):
        b.set_command(1553, 110, jog_sec=.5)
        b._brake_until = time.monotonic() + .5
        b.vehicle.mode = mode
        ok(tick(b) == (1500, 90), mode + ' 遥控回中')
        ok(not b._brake_until and not b._jog_until, mode + ' 取消残余刹车和点动')
    for mode in ('preparing', 'ready', 'starting', 'running', 'idle'):
        b.vehicle.mode = mode
        tick(b)
    ok(b.pub.msgs == [(1500, 90)] * 3, '发车期间不应抢占遥控，解锁后不能恢复点动')
    for pub in (b.cmd_pub, b.competition_stop):
        ok(pub.msgs == [(0, 0)] * 3, '仅在停车锁定或保存地图时持续发零速')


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


def test_return_kick_and_preemption():
    b = make_bridge()
    b.safety = False
    b.steer_trim = -1.0  # 校准后中位 89.0° (PWM ~1511)
    if b._return_comp is not None:
        b._return_comp.update_config({
            "enabled": True, "kick_pwm": 11,
            "move_sec": 0.20, "stop_sec": 0.25, "min_turn_deg": 2.0,
        })
    # 1) 左转 (ang=64 < 90) -> 松方向继续前进 (ang=90) -> 应发一次 +0.99° 反向脉冲再归中
    b.set_command(1550, 64)
    ok(tick(b) == (1550.0, 63.0), "左转叠 trim=-1° 应为 63°")
    b.set_command(1550, 90)
    lin1, ang1 = tick(b)
    ok(lin1 == 1550.0 and abs(ang1 - 89.99) < 1e-3,
       f"左转回中应发 89.0+0.99=89.99°，实际 {(lin1, ang1)}")
    time.sleep(0.22)
    b._last_cmd = time.monotonic()
    lin2, ang2 = tick(b)
    ok(lin2 == 1550.0 and abs(ang2 - 89.0) < 1e-3,
       f"脉冲到期后应回到 89.0° 且不重触发，实际 {(lin2, ang2)}")

    # 2) 右转 (ang=116 > 90) -> 回正后立刻又打左转 -> 必须立即抢占不滞留
    b.set_command(1550, 116)
    ok(tick(b) == (1550.0, 115.0), "右转叠 trim=-1° 应为 115°")
    b.set_command(1550, 90)
    _, ang_r = tick(b)
    ok(abs(ang_r - 88.01) < 1e-3, f"右转回中应发 89.0-0.99=88.01°，实际 {ang_r}")
    b.set_command(1550, 70)
    ok(tick(b) == (1550.0, 69.0), "新转向指令必须立即抢占反向脉冲")


def test_forward_to_reverse_neutral_dwell_and_jog():
    b = make_bridge()
    b.safety = False
    old_dwell = W.CONFIG.get("reverse_neutral_dwell", 0.32)
    old_rb = W.CONFIG.get("reverse_boost", 80.0)
    old_to = W.CONFIG.get("cmd_timeout", 0.3)
    W.CONFIG["reverse_neutral_dwell"] = 0.15
    W.CONFIG["reverse_boost"] = 80.0
    W.CONFIG["cmd_timeout"] = 0.12
    try:
        # 刚前进 -> 立刻切后退：先发 1500 中位过渡，随后自动触发倒车起步与持续后退
        b.set_command(1555, 90)
        ok(tick(b)[0] == 1555.0, "前进输出 1555")
        b.set_command(1405, 90)
        ok(tick(b)[0] == 1500.0, "前进刚切倒车应先自动发 1500 中位防电调锁刹车")
        time.sleep(0.17)
        b._last_cmd = time.monotonic()
        rev_out = tick(b)[0]
        ok(rev_out <= 1405.0 and rev_out < 1499.0,
           f"中立过渡结束后应自动进入倒车（含起步补偿），实际 {rev_out}")

        # 静止已满中立时长 -> 直接倒车无额外等待，且 jog 租约不被短 cmd_timeout 提前掐断
        b.stop_command()
        tick(b)
        time.sleep(0.17)
        b.jog_command(1405, 90, 0.25)
        ok(tick(b)[0] <= 1405.0, "静止点动后退应立即输出倒车 PWM")
        time.sleep(0.16)  # 已超过 cmd_timeout=0.12s，但仍在 jog 0.25s 租约内
        ok(tick(b)[0] <= 1405.0, "jog 租约期内不应被 cmd_timeout 提前掐回 1500")
    finally:
        W.CONFIG["reverse_neutral_dwell"] = old_dwell
        W.CONFIG["reverse_boost"] = old_rb
        W.CONFIG["cmd_timeout"] = old_to


def reverse_bridge():
    b = make_bridge()
    b._steer_return_cfg = dict(W.MM.DEFAULT_STEER_RETURN)
    b._return_comp.update_config(b._steer_return_cfg)
    b.guard = True
    b._scan_time = time.time()
    b._sector_net = lambda *args: (0, 2.0)
    return b


def test_ground_reverse_sequence():
    with patch.object(time, "monotonic", return_value=70.0) as now:
        b = reverse_bridge()
        b.jog_command(1395, 90, 1.0)
        for t, expected in ((0, 1395), (.15, 1500), (.34, 1500),
                            (.41, 1395), (1.36, 1395), (1.41, 1500)):
            now.return_value = 70.0 + t
            ok(tick(b) == (expected, 90), f"倒车点动 {t}s 应输出 {expected}")
        b.jog_command(1395, 90, 1.0)
        now.return_value += .25
        ok(tick(b)[0] == 1395, "连续倒车无需再次换向")
        b.stop_command()
        tick(b)
        b.set_command(1553, 90)
        ok(tick(b)[0] == 1553, "前进测试档")
        b.stop_command()
        tick(b)
        now.return_value += 8
        b.jog_command(1395, 90, 1.0)
        ok(tick(b)[0] == 1395, "前进后即使停了很久仍需换向")
        now.return_value += .16
        ok(tick(b)[0] == 1500, "松油门")
        b.stop_command()
        now.return_value += .28
        ok(tick(b)[0] == 1500 and not b._jog_until, "停车必须撤销待执行的倒车")


def test_ground_reverse_fails_closed():
    for cause in ("obstacle", "stale", "empty", "brake_off_guard", "cap", "lost", "takeover"):
        with patch.object(time, "monotonic", return_value=80.0) as now:
            b = reverse_bridge()
            if cause == "lost":
                b._client_remote_mesh = True
                b.set_command(1395, 90)
            else:
                b.jog_command(1395, 90, 1.0)
            ok(tick(b)[0] == 1395, cause)
            now.return_value += .16
            ok(tick(b)[0] == 1500, cause)
            if cause == "obstacle":
                b._sector_net = lambda *args: (5, .3)
            elif cause == "stale":
                b._scan_time -= 1
            elif cause == "empty":
                b._sector_net = lambda *args: (0, None)
            elif cause == "brake_off_guard":
                b.guard = False
            elif cause == "cap":
                b._move_start -= 1.5
            elif cause == "takeover":
                b.set_command(1500, 80)
            now.return_value += .28
            ok(tick(b)[0] == 1500, f"{cause} 应取消倒车")
            b._sector_net = lambda *args: (0, 2.0)
            b.guard = True
            b._scan_time = time.time()
            now.return_value += .2
            ok(tick(b)[0] == 1500, f"{cause} 消失后不能自行恢复")


def test_reverse_steering_calibration():
    with tempfile.TemporaryDirectory() as ws, patch.dict(W.CONFIG, workspace=ws), \
            patch.object(time, "monotonic", return_value=120.0) as now:
        b = reverse_bridge()
        ok(b.steer_return_status()["reverse_servo_pwm"] == 1500, "未标定车辆默认直行")
        for pwm in (1464, 1536, 1523.5, True, "bad"):
            try:
                b.set_steer_return(reverse_servo_pwm=pwm)
            except ValueError:
                continue
            raise AssertionError(f"意外接受非法 PWM {pwm}")
        b.set_steer_return(reverse_servo_pwm="1524")
        b.set_steer_return(kick_pwm=11)
        ok(W.read_steer_return_from_disk()[0]["reverse_servo_pwm"] == 1524, "保存回正不能覆盖倒车标定")
        ok(not b.pub.msgs, "保存配置不得发运动命令")
        b.jog_command(1395, 90, 1.0)
        for t, motor, servo in ((0, 1395, 1524), (.16, 1500, 1524),
                                (.43, 1395, 1524), (.96, 1395, 1524),
                                (1.41, 1500, 1489), (1.91, 1500, 1500)):
            now.return_value = 120.0 + t
            lin, ang = tick(b)
            ok((lin, W.MM.trim_deg_to_pwm(ang - 90)) == (motor, servo), f"换向输出错误 {t}s")
        b.set_command(1553, 90)
        ok(tick(b) == (1553, 90), "倒车校准不应改变前进中位")
        try:
            b.set_steer_return(reverse_servo_pwm=1500)
        except ValueError:
            pass
        else:
            raise AssertionError("行驶中不能修改倒车舵角")


def test_reverse_steering_scope():
    for mode, expected in (("hold", 87.84), ("right", 94), ("left", 86),
                           ("trim", 91), ("script", 90), ("short", 90),
                           ("other_speed", 90), ("off", 90), ("blocked", 90)):
        b = reverse_bridge()
        b._steer_return_cfg["reverse_servo_pwm"] = 1524
        b._steer_return_cfg["enabled"] = mode != "off"
        b._return_comp.update_config(b._steer_return_cfg)
        if mode == "trim":
            b.steer_trim = 1
        if mode == "blocked":
            b._sector_net = lambda *args: (4, .31)
        if mode == "script":
            b.script_command(b.begin_script(), 1395, 90)
        elif mode == "short":
            b.jog_command(1395, 90, .15)
        else:
            b.set_command(1400 if mode == "other_speed" else 1395,
                          {"left": 86, "right": 94}.get(mode, 90))
        lin, ang = tick(b)
        ok(abs(ang - expected) < .001, f"{mode} 意外改变舵角 {ang}")
        if mode == "blocked":
            ok(lin == 1500 and not b._rev_phase, "遇障取消倒车")


def main():
    tests = [
        test_vehicle_lock_output,
        test_script_publish_and_clamp,
        test_manual_safety_cap,
        test_manual_unlock_not_rearmed,
        test_script_bypasses_cap,
        test_script_watchdog,
        test_trim_clamp,
        test_recorder_hook,
        test_recorder_ignores_script,
        test_return_kick_and_preemption,
        test_forward_to_reverse_neutral_dwell_and_jog,
        test_ground_reverse_sequence,
        test_ground_reverse_fails_closed,
        test_reverse_steering_calibration,
        test_reverse_steering_scope,
    ]
    for t in tests:
        t()
        print("OK  %s" % t.__name__)
    print("\n全部 %d 项通过" % len(tests))


if __name__ == "__main__":
    main()
