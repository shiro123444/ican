#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""常驻回放服务 replayd 的离车测试（不需要 ROS）。

用假 publisher / 假 Twist 验证：
  * 回放线程按 20 Hz 发遥控语义值；
  * token 失效/手动接管后不再发布；
  * 外部手动指令会立即接管；
  * 心跳超时自动停；
  * 开始前“还有人手动开”会拒绝；
  * 状态字段。
"""

import json
import os
import shutil
import sys
import tempfile
import threading
import time
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "car"))

import replayd  # noqa: E402


def ok(cond, msg):
    if not cond:
        raise AssertionError(msg)


class FakeTwist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0)
        self.angular = SimpleNamespace(z=0.0)


class FakePub:
    def __init__(self):
        self.msgs = []
        self.lock = threading.Lock()

    def publish(self, msg):
        with self.lock:
            self.msgs.append((float(msg.linear.x), float(msg.angular.z)))

    def snapshot(self):
        with self.lock:
            return list(self.msgs)


class Msg:
    def __init__(self, lin, ang):
        self.linear = SimpleNamespace(x=lin)
        self.angular = SimpleNamespace(z=ang)


def make_bridge():
    b = replayd.ReplayBridge("/teleop_cmd_vel", ".")
    b.available = True
    b.Twist = FakeTwist
    b._pub = FakePub()
    # 不连 ROS，但让回放线程的健康检查通过
    b.subscribers = lambda: 1
    b._scan_time = 0.0
    return b


def start_ticker(bridge):
    stop = threading.Event()

    def loop():
        while not stop.is_set():
            try:
                bridge._tick()
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.02)
    t = threading.Thread(target=loop, daemon=True)
    t.start()
    return stop


def wait_until(fn, timeout=2.0, step=0.02):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if fn():
            return True
        time.sleep(step)
    return False


def write_rec(d, name="t", blocks=None):
    doc = {
        "version": 1, "name": name, "created_at": "test",
        "blocks": blocks or [{"speed": 60, "steer": 0, "dur": 0.5, "gap": 0}],
        "raw": [],
    }
    with open(os.path.join(d, name + ".json"), "w", encoding="utf-8") as fh:
        json.dump(doc, fh, ensure_ascii=False)
    return doc


def make_service(tmp, blocks=None, name="t"):
    write_rec(tmp, name, blocks)
    b = make_bridge()
    svc = replayd.ReplayService(b, tmp, max_sec=120.0, pause_max_sec=10.0)
    stop = start_ticker(b)
    return b, svc, stop


def test_bridge_token_and_publish():
    b = make_bridge()
    stop = start_ticker(b)
    try:
        tok = b.begin_script()
        ok(b.script_command(tok, 1560, 90.0), "有效 token 应成功")
        ok(wait_until(lambda: any(x[0] > 1500 for x in b._pub.snapshot())),
           "应发布前进指令")
        b.invalidate_script()
        ok(not b.script_command(tok, 1560, 90.0), "失效 token 应失败")
        b.stop_command()
        time.sleep(0.1)
        b._pub.snapshot()
        ok(True, "stop_command 不抛异常")
    finally:
        stop.set()


def test_service_start_stop():
    tmp = tempfile.mkdtemp(prefix="replayd_")
    try:
        b, svc, stop = make_service(tmp)
        try:
            summ = svc.start({"name": "t", "beat_timeout": 0, "forced": True})
            ok(summ["total"] > 0, "摘要应有总时长")
            ok(wait_until(lambda: svc.replay.running()), "应进入回放")
            ok(wait_until(lambda: any(x[0] > 1500 for x in b._pub.snapshot())),
               "应发布非中值指令")
            st = svc.status()
            ok(st["service"] == "daemon" and st["online"], "状态字段")
            svc.stop("测试停止")
            ok(not svc.replay.running(), "停止后不应 running")
        finally:
            stop.set()
            try:
                svc.stop("清理")
            except Exception:  # noqa: BLE001
                pass
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_takeover_stops_publishing():
    tmp = tempfile.mkdtemp(prefix="replayd_")
    try:
        b, svc, stop = make_service(
            tmp, blocks=[{"speed": 60, "steer": 0, "dur": 3.0, "gap": 0}])
        try:
            svc.start({"name": "t", "beat_timeout": 0, "forced": True})
            ok(wait_until(lambda: svc.replay.running()), "应进入回放")
            time.sleep(0.25)
            svc.takeover("测试接管")
            ok(not svc.replay.running(), "接管后不应 running")
            time.sleep(0.15)
            n0 = len(b._pub.snapshot())
            time.sleep(0.25)
            n1 = len(b._pub.snapshot())
            ok(n1 == n0, "接管后不应继续发布（%d -> %d）" % (n0, n1))
        finally:
            stop.set()
            svc.stop("清理")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_foreign_manual_command_takes_over():
    tmp = tempfile.mkdtemp(prefix="replayd_")
    try:
        b, svc, stop = make_service(
            tmp, blocks=[{"speed": 60, "steer": 0, "dur": 3.0, "gap": 0}])
        try:
            svc.start({"name": "t", "beat_timeout": 0, "forced": True})
            ok(wait_until(lambda: svc.replay.running()), "应进入回放")
            time.sleep(0.15)
            b._on_teleop(Msg(1540, 100.0))
            ok(wait_until(lambda: not svc.replay.running(), 2.0),
               "外部手动指令应接管")
        finally:
            stop.set()
            svc.stop("清理")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_heartbeat_timeout():
    tmp = tempfile.mkdtemp(prefix="replayd_")
    try:
        b, svc, stop = make_service(
            tmp, blocks=[{"speed": 60, "steer": 0, "dur": 3.0, "gap": 0}])
        try:
            svc.start({"name": "t", "beat_timeout": 0.5, "forced": True})
            ok(wait_until(lambda: svc.replay.running()), "应进入回放")
            ok(wait_until(lambda: not svc.replay.running(), 2.0),
               "心跳超时应停止")
            st = svc.status()
            ok("断线" in (st.get("reason") or ""), "原因应含断线：%s"
               % st.get("reason"))
        finally:
            stop.set()
            svc.stop("清理")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_manual_quiet_guard():
    tmp = tempfile.mkdtemp(prefix="replayd_")
    try:
        b, svc, stop = make_service(tmp)
        try:
            b._foreign_cmd_t = time.time()
            try:
                svc.start({"name": "t", "beat_timeout": 0, "forced": True})
                ok(False, "刚有人在手动开时应拒绝")
            except RuntimeError as exc:
                ok("手动" in str(exc) or "松手" in str(exc), str(exc))
        finally:
            stop.set()
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_rejects_stale_scan():
    tmp = tempfile.mkdtemp(prefix="replayd_")
    try:
        b, svc, stop = make_service(tmp)
        try:
            try:
                svc.start({"name": "t", "beat_timeout": 0})
                ok(False, "激光不新鲜时应拒绝")
            except RuntimeError as exc:
                ok("激光" in str(exc), str(exc))
        finally:
            stop.set()
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_own_publish_ignored():
    b = make_bridge()
    b._last_pub = (1560.0, 90.0, time.monotonic())
    b._on_teleop(Msg(1560.0, 90.0))
    ok(b.foreign_cmd_age() > 100, "自己的发布不应被当手动指令")
    b._on_teleop(Msg(1540.0, 100.0))
    ok(b.foreign_cmd_age() < 1.0, "别人的非中值应被记录")


if __name__ == "__main__":
    tests = [(k, v) for k, v in sorted(globals().items())
             if k.startswith("test_") and callable(v)]
    for name, fn in tests:
        fn()
        print("OK  %s" % name)
    print("\n全部 %d 项通过" % len(tests))
