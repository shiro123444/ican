#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""运行开关持久化 / 到期回默认 / /api/switches 的离线测试（PC 上跑，不需要 ROS）。

覆盖：
  * 默认值快照
  * TTL 落盘 → 重启恢复剩余时间
  * “直到手动”（lease=0）跨重启保留
  * 到期回默认、时钟倒退回默认
  * 文件损坏自动备份
  * “全部恢复默认”保留避障距离等参数
  * remote / viz 的永不过期语义
  * HTTP /api/switches 的读写与 localhost 限制
"""

import json
import os
import shutil
import sys
import tempfile
import threading
import time
import urllib.parse
import urllib.request
from http.server import ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "car"))

import racecar_web as W  # noqa: E402


def ok(cond, msg):
    if not cond:
        raise AssertionError(msg)


class FakeBridge:
    available = True
    safety = True
    guard = True
    guard_dist = 0.8
    guard_angle = 35.0
    brake_on = True
    brake_pwm = 150.0
    brake_sec = 0.3
    _lease = 300.0

    def set_safety(self, on, src=None, lease_sec=None):
        self.safety = bool(on)
        if lease_sec is not None:
            self._lease = float(lease_sec)

    def lock_state(self):
        return {"safety": self.safety, "latched": False,
                "lease_sec": self._lease,
                "lease_left": (None if self.safety else self._lease),
                "manual": self._lease <= 0}

    def set_guard(self, on=None, dist=None, angle=None, brake=None,
                  brake_pwm=None, brake_sec=None):
        if on is not None:
            self.guard = bool(on)
        if dist is not None:
            self.guard_dist = float(dist)
        if angle is not None:
            self.guard_angle = float(angle)
        if brake is not None:
            self.brake_on = bool(brake)
        if brake_pwm is not None:
            self.brake_pwm = float(brake_pwm)
        if brake_sec is not None:
            self.brake_sec = float(brake_sec)
        return {"on": self.guard, "dist": self.guard_dist,
                "angle": self.guard_angle, "brake": self.brake_on,
                "brake_pwm": self.brake_pwm, "brake_sec": self.brake_sec}

    def restore_safety(self, on, item=None):
        self.safety = bool(on)

    def force_relock(self):
        self.safety = True


def make_store(root, calls=None):
    calls = calls if calls is not None else []
    st = W.SwitchStore(os.path.join(root, "runtime_switches.json"))
    for name in W.SWITCH_ORDER:
        st.register(name, lambda on, item, n=name: calls.append(
            (n, bool(on), float(item.get("until") or 0))))
    return st, calls


def call(path, method="GET", body=None):
    url = "http://127.0.0.1:18091" + path
    data = None
    headers = {}
    if body is not None:
        data = json.dumps(body).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=8) as r:
            return r.status, json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode("utf-8"))


def test_defaults_and_ttl(root):
    st, calls = make_store(root)
    snap = st.snapshot()
    ok(snap["safety"]["on"] is False and snap["safety"]["default"] is False,
       "安全锁默认应为关（解锁）")
    ok(snap["guard"]["on"] is False and snap["guard"]["default"] is False,
       "避障默认应为关")
    ok(snap["brake"]["on"] is False and snap["brake"]["default"] is False,
       "主动刹车默认应为关")
    ok(snap["near"]["on"] is False, "视觉近障默认应为关")
    ok(snap["remote"]["on"] is True, "远程动作默认应为开")
    ok(snap["term"]["on"] is True, "浏览器终端默认应为开")
    ok(snap["camera"]["on"] is True, "摄像头默认应为开")

    st2, _ = make_store(root)
    st2.remember("guard", True, lease=60, src="10.0.0.9",
                 meta={"dist": 0.7})
    snap = st2.snapshot()["guard"]
    ok(snap["on"] is True and snap["changed"] is True, "避障开启应记为非默认")
    ok(0 < (snap["left"] or 0) <= 60, "应剩余约 60 秒：%s" % snap)
    ok(snap["meta"]["dist"] == 0.7, "避障距离应保存")

    st3, calls3 = make_store(root)
    changed = st3.restore()
    names = {x["name"] for x in changed}
    ok("guard" in names, "重启后应恢复避障开启：%s" % names)
    ok(any(n == "guard" and on is True for n, on, _ in calls3),
       "恢复时应应用 guard=True：%s" % calls3)
    ok(st3.snapshot()["guard"]["meta"]["dist"] == 0.7, "重启后距离应保留")


def test_manual_and_expiry(root):
    root2 = os.path.join(root, "manual")
    os.makedirs(root2, exist_ok=True)
    st, _ = make_store(root2)
    st.remember("remote", False, lease=0, src="10.0.0.9")
    snap = st.snapshot()["remote"]
    ok(snap["on"] is False and snap["manual"] is True and snap["until"] == 0,
       "直到手动应保留 until=0：%s" % snap)

    st2, calls = make_store(root2)
    changed = st2.restore()
    ok(any(x["name"] == "remote" for x in changed), "重启后远程授权应恢复")
    ok(any(n == "remote" and on is False for n, on, _ in calls), "应应用 remote=False")

    # 到期回默认（默认关）
    root3 = os.path.join(root, "expire")
    os.makedirs(root3, exist_ok=True)
    st3, calls3 = make_store(root3)
    st3.remember("guard", True, lease=60)
    with st3.lock:
        st3.items["guard"]["until"] = time.time() - 1
        st3.save()
    changed = st3.expire()
    ok(changed == ["guard"], "到期应只回退 guard：%s" % changed)
    ok(st3.snapshot()["guard"]["on"] is False, "到期后避障应回关")
    ok(any(n == "guard" and on is False for n, on, _ in calls3), "应应用默认值")


def test_clock_backward_and_corrupt(root):
    # 时钟倒退：文件里的 saved_at 在未来 → 一律回默认（安全方向）
    root4 = os.path.join(root, "clock")
    os.makedirs(root4, exist_ok=True)
    p = os.path.join(root4, "runtime_switches.json")
    doc = {"version": 1, "saved_at": time.time() + 3600,
           "items": {"guard": {"on": True, "lease": 600,
                               "until": time.time() + 600, "off_at": time.time()}}}
    with open(p, "w", encoding="utf-8") as fh:
        json.dump(doc, fh)
    st, _ = make_store(root4)
    st.load()
    ok(st.snapshot()["guard"]["on"] is False, "时钟倒退时避障应回默认关")

    # 损坏文件：备份 .bad，按默认启动
    root5 = os.path.join(root, "bad")
    os.makedirs(root5, exist_ok=True)
    p5 = os.path.join(root5, "runtime_switches.json")
    with open(p5, "w", encoding="utf-8") as fh:
        fh.write("{broken")
    st5, _ = make_store(root5)
    st5.load()
    ok(st5.snapshot()["safety"]["on"] is False, "损坏文件应按默认启动（安全锁关）")
    ok(os.path.exists(p5 + ".bad"), "损坏文件应备份为 .bad")


def test_reset_keeps_meta(root):
    root6 = os.path.join(root, "reset")
    os.makedirs(root6, exist_ok=True)
    st, _ = make_store(root6)
    st.remember("guard", True, lease=60, meta={"dist": 0.6, "angle": 25})
    st.remember("brake", True, lease=0, meta={"brake_pwm": 120})
    st.reset_all()
    snap = st.snapshot()
    ok(snap["guard"]["on"] is False and snap["brake"]["on"] is False,
       "全部恢复默认后保护应回默认关")
    ok(snap["guard"]["meta"]["dist"] == 0.6, "恢复默认不应丢避障距离")
    ok(snap["brake"]["meta"]["brake_pwm"] == 120, "恢复默认不应丢刹车力度")


def test_release_locks(root):
    rootr = os.path.join(root, "release")
    os.makedirs(rootr, exist_ok=True)
    st, calls = make_store(rootr)
    for name in W.LOCK_SWITCHES:
        meta = {"thr": 0.9} if name == "near" else None
        st.remember(name, True, lease=0, src="10.0.0.9", meta=meta)
    st.remember("remote", True, lease=0)
    calls.clear()
    snap = st.release_locks(src="10.0.0.8")
    ok(all(snap[name]["on"] is False for name in W.LOCK_SWITCHES),
       "一键释放后所有锁应为关：%s" % {n: snap[n]["on"] for n in W.LOCK_SWITCHES})
    ok(all(not snap[name]["changed"] for name in W.LOCK_SWITCHES),
       "释放后都应回到默认值")
    applied = {n for n, on, _ in calls if on is False}
    ok(set(W.LOCK_SWITCHES) <= applied, "释放应逐项应用到 live：%s" % calls)
    ok(snap["near"]["meta"]["thr"] == 0.9, "释放不应丢视觉近障阈值")
    ok(snap["remote"]["on"] is True, "释放锁不应改动远程动作等其他开关")


def test_remote_viz_forever(root):
    # remote 的 sec=0 = 直到手动
    W.REMOTE_LOCK.update({"allow": False, "until": 0.0, "sec": 300.0,
                          "forever": False})
    st, _ = make_store(root)
    W.SWITCHES = st
    W.set_remote(True, 0)
    ok(W.remote_state()["forever"] is True, "remote sec=0 应永不过期")
    ok(W.remote_allowed() is True, "remote 应允许")
    W.set_remote(False)

    # viz 永不过期：文件写 -1
    old_file = W.VIZ_UNTIL_FILE
    W.VIZ_UNTIL_FILE = os.path.join(root, "publish_until")
    try:
        st.remember("viz", False, lease=0)
        W.set_viz_publish(True, 0)
        ok(W.viz_publish_state()["forever"] is True, "viz sec=0 应永不过期")
        ok(W.viz_publish_state()["allow"] is True, "viz 应允许")
        ok(st.snapshot()["viz"]["manual"] is True, "viz 应落盘为手动")
        W.set_viz_publish(False)
    finally:
        W.VIZ_UNTIL_FILE = old_file
    W.SWITCHES = None


def test_http_switches(root):
    root7 = os.path.join(root, "http")
    os.makedirs(root7, exist_ok=True)
    W.CONFIG["workspace"] = root7
    st, calls = make_store(root7)
    W.SWITCHES = st
    W.RACE.update({"mode": False, "running": False})
    srv = ThreadingHTTPServer(("127.0.0.1", 18091), W.make_handler(None, FakeBridge()))
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        stt, r = call("/api/switches")
        ok(stt == 200 and r["ok"] and r["switches"]["safety"]["on"] is False
           and r["switches"]["safety"]["default"] is False,
           "GET /api/switches：%s %s" % (stt, r))

        stt, r = call("/api/switches?name=guard&on=1&sec=60", "POST")
        ok(stt == 200 and r["ok"] and r["switch"]["on"] is True,
           "POST guard：%s %s" % (stt, r))
        ok(r["switch"]["meta"]["dist"] == 0.8, "应记录当前避障距离")

        # 旧接口也要落盘
        stt, r = call("/api/guard?on=1&sec=60", "POST")
        ok(stt == 200 and r["on"] is True, "POST /api/guard：%s %s" % (stt, r))
        ok(st.snapshot()["guard"]["on"] is True, "/api/guard 应写入统一开关表")

        # sec=0 = 直到手动：到期看门狗不能把它自动关掉
        stt, r = call("/api/guard?on=1&sec=0", "POST")
        ok(stt == 200 and r["on"] is True, "POST /api/guard sec=0：%s %s" % (stt, r))
        ok(st.snapshot()["guard"]["manual"] is True,
           "sec=0 应记为直到手动：%s" % st.snapshot()["guard"])
        st.expire()
        ok(st.snapshot()["guard"]["on"] is True,
           "「直到手动」不应被到期看门狗自动关掉")

        # 只改距离/角度不带 sec：不能把「直到手动」变成计时，也不能重置倒计时
        stt, r = call("/api/guard?on=1&dist=0.7", "POST")
        ok(stt == 200 and r["on"] is True and abs(r["dist"] - 0.7) < 1e-6,
           "只改避障距离：%s %s" % (stt, r))
        ok(st.snapshot()["guard"]["manual"] is True,
           "改距离不应改动时长：%s" % st.snapshot()["guard"])

        stt, r = call("/api/safety?on=1", "POST")
        ok(stt == 200 and r["safety"] is True, "POST /api/safety 上锁：%s %s" % (stt, r))
        ok(st.snapshot()["safety"]["on"] is True,
           "/api/safety 上锁应落盘：%s" % st.snapshot()["safety"])
        stt, r = call("/api/safety?on=0&lease=60", "POST")
        ok(stt == 200 and r["safety"] is False, "POST /api/safety 解锁：%s %s" % (stt, r))
        ok(st.snapshot()["safety"]["on"] is False
           and st.snapshot()["safety"]["changed"] is False,
           "/api/safety 解锁应回到默认关：%s" % st.snapshot()["safety"])

        stt, r = call("/api/switches?name=guard&on=1&sec=900", "POST")
        ok(stt == 200 and 800 < (r["switch"]["left"] or 0) <= 900,
           "改时长应重新计时：%s" % r["switch"])

        for name in W.LOCK_SWITCHES:
            call("/api/switches?name=" + name + "&on=1&sec=0", "POST")
        ok(all(st.snapshot()[n]["on"] is True for n in W.LOCK_SWITCHES),
           "释放前锁应全部打开")
        stt, r = call("/api/switches?release=1", "POST")
        ok(stt == 200 and r["ok"]
           and all(r["switches"][n]["on"] is False for n in W.LOCK_SWITCHES),
           "一键释放所有锁：%s %s" % (stt, r))

        stt, r = call("/api/switches?name=remote&on=1&sec=0", "POST")
        ok(stt == 403, "localhost 不应能开远程动作：%s %s" % (stt, r))

        stt, r = call("/api/switches?reset=1", "POST")
        ok(stt == 200 and r["ok"] and r["switches"]["guard"]["on"] is False,
           "全部恢复默认（锁默认关）：%s %s" % (stt, r))

        stt, r = call("/api/switches?name=nope&on=1", "POST")
        ok(stt == 400, "未知开关应 400：%s %s" % (stt, r))
    finally:
        srv.shutdown()
        W.SWITCHES = None


def main():
    root = os.path.join(tempfile.gettempdir(), "opencode", "runtime_switches_test")
    shutil.rmtree(root, ignore_errors=True)
    os.makedirs(root, exist_ok=True)
    W.CONFIG["workspace"] = root
    test_defaults_and_ttl(root)
    test_manual_and_expiry(root)
    test_clock_backward_and_corrupt(root)
    test_reset_keeps_meta(root)
    test_release_locks(root)
    test_remote_viz_forever(root)
    test_http_switches(root)
    print("运行开关测试全部通过")


if __name__ == "__main__":
    main()
