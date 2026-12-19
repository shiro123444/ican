#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""录制/回放 HTTP 接口的端到端离车测试（PC 上跑，不需要 ROS）。

做法：用 racecar_web.make_handler() 起一个真 HTTP 服务，但把 RosBridge
换成一个假桥（记录指令、脚本 token、刹车），这样能验证：
  * /api/record/start|stop 的落盘
  * /api/replay/preflight|start|status|stop 的完整时间线
  * /api/recording/save|resegment|delete|download
"""

import json
import math
import os
import shutil
import sys
import tempfile
import threading
import time
import urllib.error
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
    """只实现录制/回放用到的接口。"""

    available = True
    safety = True
    guard = True
    guard_angle = 35.0
    guard_dist = 0.8
    guard_min_points = 2
    steer_trim = 0.0
    guard_yaw_offset = 0.0
    off = {"front": 0.0, "rear": 0.0, "left": 0.0, "right": 0.0}
    off_cal = {}
    topic = "/teleop_cmd_vel"
    _scan_time = time.time()

    def __init__(self):
        self.lock = threading.Lock()
        self.token = 0
        self.script = False
        self.commands = []
        self.brake_count = 0
        self.stop_count = 0
        self.blocked = False
        self._lin = 1500.0
        self._ang = 90.0
        self._last_script = 0.0

    # ---- 遥控 ----
    def set_command(self, lin, ang):
        with self.lock:
            self.token += 1
            self.script = False
            self._lin, self._ang = float(lin), float(ang)
            self.commands.append((time.monotonic(), float(lin), float(ang)))

    def stop_command(self):
        with self.lock:
            self.token += 1
            self.script = False
            self.stop_count += 1
            self._lin, self._ang = 1500.0, 90.0
            self.commands.append((time.monotonic(), 1500.0, 90.0))

    def set_trim(self, deg):
        self.steer_trim = float(deg)
        return self.steer_trim

    _lease = 300.0

    def set_safety(self, on, src=None, lease_sec=None):
        self.safety = bool(on)
        if lease_sec is not None:
            self._lease = float(lease_sec)

    def lock_state(self):
        return {"safety": self.safety, "latched": False, "capped": False,
                "move_seconds": 0.0, "since_last_cmd": 0.0,
                "lease_sec": self._lease,
                "lease_left": (self._lease if not self.safety else None)}

    # ---- 回放脚本 ----
    def begin_script(self):
        with self.lock:
            self.token += 1
            self.script = True
            self._last_script = time.monotonic()
            return self.token

    def script_command(self, token, lin, ang):
        with self.lock:
            if token != self.token:
                return False
            self.script = True
            self._last_script = time.monotonic()
            self._lin, self._ang = float(lin), float(ang)
            self.commands.append((time.monotonic(), float(lin), float(ang)))
            return True

    def end_script(self, token):
        with self.lock:
            if token == self.token:
                self.token += 1
                self.script = False

    def invalidate_script(self):
        with self.lock:
            self.token += 1
            self.script = False

    def brake_now(self, sec=0.3, pwm=None):
        with self.lock:
            self.brake_count += 1
        return {"sec": sec}

    def path_blocked(self, fwd=True):
        return {"why": "测试障碍"} if self.blocked else None

    def subscribers(self):
        return 1

    def lookup_2d(self, parent, child):
        return None

    def _car_ang(self, a):
        return a

    scan_net = (0, 2.0)
    scan_min = None

    def _snap(self):
        return None

    def _sector_min(self, center, half, snap=None):
        return self.scan_min

    def _sector_net(self, center, half, dist, snap=None):
        if callable(self.scan_net):
            return self.scan_net(center, half)
        return self.scan_net

    # ---- 单点导航 / 全图重定位（离车测试的假实现）----
    map = None
    nav_ok = False
    nav = None
    reloc_ok = True
    reloc_msg = "已重定位（手动）：(1.53, -1.21, -91.7°)  score=0.045 good=76%  次优=0.092"

    def has_map(self):
        return bool(self.map)

    def map_free_at(self, x, y, slack=1):
        if not self.map:
            return None
        m = self.map
        res = float(m["resolution"])
        c = int(round(float(x) / res))
        r = int(round(float(y) / res))
        if not (0 <= c < m["width"] and 0 <= r < m["height"]):
            return False
        return m["data"][r * m["width"] + c] < 50

    def nav_ready(self):
        return bool(self.nav_ok)

    def nav_state(self):
        return dict(self.nav or {"state": "idle", "active": False})

    def send_nav_goal(self, x, y, yaw):
        self.sent_goal = (x, y, yaw)
        if not self.nav_ok:
            return False, "Nav2 还没就绪（/navigate_to_pose 没有 action server）"
        self.nav = {"state": "executing", "active": True,
                    "x": x, "y": y, "yaw": yaw,
                    "distance_remaining": 1.0, "elapsed": 0.0,
                    "message": "行驶中"}
        return True, "已发送"

    def cancel_nav_goal(self, why="手动停车"):
        self.nav = {"state": "canceled", "active": False, "message": why}
        return True, "已取消（补零速 3 帧）"

    def relocalize_call(self, timeout=15.0):
        self.reloc_calls = getattr(self, "reloc_calls", 0) + 1
        return self.reloc_ok, self.reloc_msg


def call(path, method="GET", body=None, raw=False):
    url = "http://127.0.0.1:18089" + path
    data = None
    headers = {}
    if body is not None:
        data = json.dumps(body).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, method=method, headers=headers)
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            payload = r.read()
            if raw:
                return r.status, payload
            return r.status, json.loads(payload.decode("utf-8"))
    except urllib.error.HTTPError as exc:
        payload = exc.read()
        if raw:
            return exc.code, payload
        try:
            return exc.code, json.loads(payload.decode("utf-8"))
        except Exception:  # noqa: BLE001
            return exc.code, {"ok": False, "msg": payload.decode("utf-8", "replace")}


def wait_until(cond, timeout=4.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.03)
    return False


def main():
    root = os.path.join(tempfile.gettempdir(), "opencode", "rec_api_test")
    shutil.rmtree(root, ignore_errors=True)
    os.makedirs(root, exist_ok=True)
    W.CONFIG["workspace"] = root
    W.CONFIG["recordings_dir"] = ""
    W.CONFIG["replay_max_sec"] = 120.0
    W.CONFIG["replay_pause_max_sec"] = 60.0
    W.CONFIG["record_max_sec"] = 300.0
    W.set_remote(True, 300)
    W.RACE.update({"mode": False, "running": False})
    W.NEARFIELD = None

    bridge = FakeBridge()
    W.REC = W.TR.TeleopRecorder(max_sec=300)
    W.REPLAY = W.TR.ReplayPlayer(bridge, max_sec=120, pause_max_sec=60)

    # 模拟一直有新鲜激光，否则回放的 0.8s 健康检查会判“激光停发”
    stop_hb = threading.Event()

    def lidar_heartbeat():
        while not stop_hb.is_set():
            bridge._scan_time = time.time()
            time.sleep(0.1)

    hb = threading.Thread(target=lidar_heartbeat, daemon=True)
    hb.start()

    srv = ThreadingHTTPServer(("127.0.0.1", 18089), W.make_handler(None, bridge))
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        # 0. 空列表
        st, r = call("/api/recordings")
        ok(st == 200 and r["ok"] and not r["items"], "初始录制列表应为空")

        # 1. 录制 start（假桥）→ 手动喂采样 → stop 落盘
        st, r = call("/api/record/start?name=" +
                     urllib.parse.quote("接口测试"), "POST")
        ok(st == 200 and r["ok"], "录制 start：%s %s" % (st, r))
        rec_name = r["name"]
        t0 = time.monotonic()
        for i in range(12):
            W.REC.sample(t0 + i * 0.05, 60 if i < 8 else 0, 0, {})
        st, r = call("/api/record/stop", "POST")
        ok(st == 200 and r["ok"], "录制 stop：%s %s" % (st, r))
        ok(r["blocks"] >= 1, "应录到至少 1 段：%s" % r)
        ok(os.path.isfile(os.path.join(W.recordings_dir(), rec_name + ".json")),
           "录制文件应存在")

        st, r = call("/api/recordings")
        ok(st == 200 and len(r["items"]) == 1, "列表应有 1 个录制：%s" % r)
        st, r = call("/api/recording?name=" + urllib.parse.quote(rec_name))
        ok(st == 200 and r["ok"] and r["recording"]["blocks"], "读取录制")

        # 2. 改动作表并保存
        blocks = [{"speed": 60, "steer": 0, "dur": 0.4, "gap": 0},
                  {"speed": 60, "steer": -20, "dur": 0.4, "gap": 0.4}]
        st, r = call("/api/recording/save?name=" + urllib.parse.quote(rec_name),
                     "POST", {"blocks": blocks})
        ok(st == 200 and r["ok"] and len(r["blocks"]) == 2,
           "保存编辑：%s %s" % (st, r))
        st, r = call("/api/recording?name=" + urllib.parse.quote(rec_name))
        ok(st == 200 and r["recording"].get("seg", {}).get("custom") is True,
           "手动保存后应隐藏恢复按钮：%s" % r.get("recording", {}).get("seg"))
        st, r = call("/api/recordings")
        ok(st == 200 and isinstance(r["items"][0].get("seg"), dict),
           "列表应返回 seg：%s" % r["items"][0])
        st, r = call("/api/replay/plan?from=1&to=2&scale=1", "POST",
                     {"blocks": blocks})
        ok(st == 200 and r["ok"] and r["doc_ok"], "草稿时间线：%s %s" % (st, r))
        ok(abs(r["total"] - 1.2) < 0.01, "草稿总时长 %.2f" % r["total"])
        ok(len(r["steps"]) == 3 and r["steps"][1]["kind"] == "gap",
           "草稿 steps 应含停顿：%s" % r["steps"])
        ok(r.get("hw_checked") is False, "草稿不应假装硬件已检查")
        st, r = call("/api/replay/preflight?name=" + urllib.parse.quote(rec_name) +
                     "&from=1&to=2")
        ok(st == 200 and r["ok"] and r["doc_ok"] and r["hw_ok"],
           "回放预检：%s %s" % (st, r))
        ok(abs(r["total"] - 1.2) < 0.01, "预检总时长 %.2f" % r["total"])
        ok(len(r.get("steps") or []) == 3, "预检应返回 steps：%s" % r.get("steps"))
        ok(r.get("hw_checked") is True, "预检应标记硬件已检查")

        # 2b. 避障关掉后不能再拿 0.45m 硬拦；无回波不能显示成 0.00m 有东西。
        def fake_scan(center, half):
            # 窄锥（正前方）清空，大扇区（±35°）扫到车侧/地面
            return (5, 0.28) if half > 22 else (0, 2.09)

        bridge.scan_net = fake_scan
        st, r = call("/api/replay/preflight?name=" + urllib.parse.quote(rec_name) +
                     "&from=1&to=2")
        ok(r["hw_ok"] is False and "立刻暂停" in r["hw_msg"],
           "避障开且大扇区有回波应拦：%s" % r["hw_msg"])
        ok(r["hw"]["front"] >= 2.0 and r["hw"]["front_wide"] < 0.45,
           "窄锥/大扇区应分开：%s" % r["hw"])

        bridge.guard = False
        st, r = call("/api/replay/preflight?name=" + urllib.parse.quote(rec_name) +
                     "&from=1&to=2")
        ok(r["hw_ok"] is True, "避障关时 0.45m 不应硬拦：%s %s" % (r["hw_msg"], r["hw"]))
        ok(any("避障已关" in str(w) for w in r["warnings"]),
           "应提示避障已关：%s" % r["warnings"])
        bridge.guard = True

        bridge.scan_net = (0, None)
        st, r = call("/api/replay/preflight?name=" + urllib.parse.quote(rec_name) +
                     "&from=1&to=2")
        ok(r["hw_ok"] is True and r["hw"].get("front") is None,
           "无回波不应显示 0.00m：%s" % r["hw"])
        ok(not any("0.00 m 有东西" in str(w) for w in r["warnings"]),
           "无回波不应报 0.00 有东西：%s" % r["warnings"])
        bridge.scan_net = (0, 2.0)

        # 2c. 剔除抖动是「回放时」的过滤器，不改动作表。
        sblocks = [
            {"speed": 60, "steer": 0, "dur": 0.05, "gap": 0.3},
            {"speed": 60, "steer": 0, "dur": 0.5, "gap": 0.3},
        ]
        st, r = call("/api/replay/plan?from=1&to=2&drop_jitter=1", "POST",
                     {"blocks": sblocks})
        ok(st == 200 and r["skipped"] == 1 and r["blocks"] == 1,
           "剔除抖动应跳过短块：%s" % r)
        ok(all(s.get("block") != 1 for s in r["steps"]),
           "短块不应进 steps：%s" % r["steps"])
        ok(abs(r["total"] - 0.5) < 0.01, "剔除后总时长 %.2f" % r["total"])
        st, r0 = call("/api/replay/plan?from=1&to=2&drop_jitter=0", "POST",
                      {"blocks": sblocks})
        ok(r0["skipped"] == 0 and r0["blocks"] == 2,
           "关掉剔除应保留短块：%s" % r0)
        ok(abs(r0["total"] - 0.85) < 0.02, "不剔除总时长 %.2f" % r0["total"])

        st, r = call("/api/recording/prefs?name=" + urllib.parse.quote(rec_name) +
                     "&drop_jitter=0", "POST")
        ok(st == 200 and r["drop_jitter"] is False, "prefs 关掉剔除：%s" % r)
        st, r = call("/api/recording?name=" + urllib.parse.quote(rec_name))
        ok(r["recording"]["drop_jitter"] is False
           and len(r["recording"]["blocks"]) == 2,
           "prefs 不应改动作表：%s" % r["recording"].get("blocks"))
        call("/api/recording/prefs?name=" + urllib.parse.quote(rec_name) +
             "&drop_jitter=1", "POST")

        # 2d. 预检不是强制的：硬件没过时 force=1 可以显式跳过。
        bridge.scan_net = (3, 0.2)
        st, r = call("/api/replay/preflight?name=" + urllib.parse.quote(rec_name) +
                     "&from=1&to=2")
        ok(r["hw_ok"] is False and r["can_force"] is True,
           "预检应允许强制：%s" % r)
        st, r = call("/api/replay/start?name=" + urllib.parse.quote(rec_name) +
                     "&from=1&to=2&scale=1&beat=0&on_block=abort&force=1", "POST")
        ok(st == 200 and r["ok"], "force 应允许启动：%s %s" % (st, r))
        ok((r.get("preflight") or {}).get("forced") is True, "启动应标记已跳过预检")
        ok(wait_until(lambda: not W.REPLAY.running(), 5.0), "强制回放应结束")
        bridge.scan_net = (0, 2.0)

        # 2e. 安全锁解锁有效期（服务端记录 lease，到点自动上锁在 RosBridge 里执行）
        st, r = call("/api/safety?on=0&lease=60", "POST")
        ok(st == 200 and r["ok"] and r["safety"] is False, "安全锁解锁：%s" % r)
        ok(r.get("lease_sec") == 60 and abs((r.get("lease_left") or 0) - 60) < 2,
           "解锁有效期：%s" % r)
        st, r = call("/api/safety?on=1", "POST")
        ok(st == 200 and r["safety"] is True, "安全锁重新上锁：%s" % r)

        # 3. 整体回放（beat=0 关闭断线心跳，避免测试里没有 beat）
        st, r = call("/api/replay/start?name=" + urllib.parse.quote(rec_name) +
                     "&from=1&to=2&scale=1&beat=0&on_block=abort", "POST")
        ok(st == 200 and r["ok"], "回放 start：%s %s" % (st, r))
        ok(wait_until(lambda: not W.REPLAY.running(), 5.0), "回放应结束")
        st, r = call("/api/replay/status")
        ok(st == 200 and r["state"] == "done", "回放状态：%s %s" % (st, r))
        ok(bridge.brake_count >= 1, "回放结束应点刹")

        # 4. 手动接管：长动作 + teleop，应立刻中止回放
        st, r = call("/api/replay/start?name=" + urllib.parse.quote(rec_name) +
                     "&from=1&to=2&scale=1&beat=0&on_block=abort", "POST")
        ok(st == 200 and r["ok"], "第二次回放 start")
        time.sleep(0.15)
        st, r = call("/api/teleop?lin=1560&ang=90", "POST")
        ok(st == 200 and r["ok"], "手动遥控")
        ok(wait_until(lambda: W.REPLAY.status()["state"] == "aborted", 2.0),
           "手动接管应中止回放：%s" % W.REPLAY.status().get("state"))
        ok("手动接管" in W.REPLAY.status().get("reason", ""), "中止原因")

        # 5. 暂停/继续（用长一点的录制）
        st, r = call('/api/replay/start', 'POST')
        ok(st == 409 and not r['ok'], '持有遥控权时禁止启动回放')
        st, r = call('/api/teleop/stop', 'POST')
        ok(st == 200 and r['ok'], '松开遥控再回放')
        long_blocks = [{"speed": 60, "steer": 0, "dur": 1.2, "gap": 0}]
        st, r = call("/api/recording/save?name=" + urllib.parse.quote(rec_name),
                     "POST", {"blocks": long_blocks})
        ok(st == 200 and r["ok"], "保存长动作")
        st, r = call("/api/replay/start?name=" + urllib.parse.quote(rec_name) +
                     "&from=1&to=1&scale=1&beat=0&on_block=pause", "POST")
        ok(st == 200 and r["ok"], "暂停测试 start")
        time.sleep(0.2)
        st, r = call("/api/replay/pause", "POST")
        ok(st == 200 and r["ok"], "暂停：%s %s" % (st, r))
        time.sleep(0.2)
        st, r = call("/api/replay/resume", "POST")
        ok(st == 200 and r["ok"], "继续：%s %s" % (st, r))
        st, r = call("/api/replay/stop", "POST")
        ok(st == 200, "停止回放：%s %s" % (st, r))
        ok(wait_until(lambda: not W.REPLAY.running(), 3.0), "停止后应退出")

        # 6. 重新分段 / 下载 / 删除
        st, r = call("/api/recording/resegment?name=" + urllib.parse.quote(rec_name),
                     "POST")
        ok(st == 200 and r["ok"], "重新分段：%s %s" % (st, r))
        st, data = call("/api/recording/download?name=" +
                        urllib.parse.quote(rec_name), raw=True)
        ok(st == 200 and data.startswith(b"{"), "下载 JSON")
        st, r = call("/api/recording/delete?name=" + urllib.parse.quote(rec_name),
                     "POST")
        ok(st == 200 and r["ok"], "删除：%s %s" % (st, r))
        st, r = call("/api/recordings")
        ok(st == 200 and not r["items"], "删除后列表应为空")

        # 7. 抖动/短停顿：恢复与取消恢复（keep_short）
        jitter_name = "抖动恢复测试"
        W.save_recording_doc({
            "version": 1, "name": jitter_name,
            "created_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "duration": 1.25,
            "raw": [[0.5, 60, 0], [0.05, -60, 0], [0.2, 0, 0],
                    [0.5, 60, -20]],
            "blocks": [], "warnings": [], "events": [], "meta": {},
            "source": "test",
        })
        jitter_q = "/api/recording/resegment?name=" + urllib.parse.quote(jitter_name)
        st, r = call(jitter_q, "POST")
        ok(st == 200 and r["ok"], "默认重新分段：%s %s" % (st, r))
        ok(len(r["blocks"]) == 2, "默认应剔除短抖动：%s" % r["blocks"])
        ok(r["seg"]["glitch"] == 1 and r["seg"]["keep_short"] is False,
           "默认分段状态：%s" % r["seg"])

        st, r = call(jitter_q + "&keep_short=1", "POST")
        ok(st == 200 and r["ok"], "恢复抖动：%s %s" % (st, r))
        ok(len(r["blocks"]) == 3, "恢复后应保留 3 段：%s" % r["blocks"])
        ok(r["seg"]["keep_short"] is True and r["seg"]["glitch"] == 1,
           "恢复后的分段状态：%s" % r["seg"])
        ok(any("已恢复被剔除" in w for w in r["warnings"]),
           "恢复提示：%s" % r["warnings"])

        st, r = call(jitter_q, "POST")
        ok(st == 200 and r["ok"], "无参数重新分段：%s %s" % (st, r))
        ok(len(r["blocks"]) == 3 and r["seg"]["keep_short"] is True,
           "无参数应沿用当前「保留碎片」：%s %s" % (r["blocks"], r["seg"]))

        st, r = call(jitter_q + "&keep_short=0", "POST")
        ok(st == 200 and r["ok"] and len(r["blocks"]) == 2,
           "取消恢复：%s %s" % (st, r))
        ok(r["seg"]["keep_short"] is False, "取消恢复后的状态：%s" % r["seg"])

        st, r = call("/api/recording/delete?name=" +
                     urllib.parse.quote(jitter_name), "POST")
        ok(st == 200 and r["ok"], "删除抖动测试录制")

        # 8. 导航转向补偿（relay.py 的配置接口）
        st, r = call("/api/nav_steer_comp")
        ok(st == 200 and r["ok"] and r.get("available") is True,
           "读取转向补偿：%s %s" % (st, r))
        ok(r["config"]["enabled"] is False, "默认应关闭：%s" % r["config"])

        st, r = call("/api/nav_steer_comp?enabled=1&left=306&right=215"
                     "&left_max=400&right_max=300", "POST")
        ok(st == 200 and r["ok"], "保存转向补偿：%s %s" % (st, r))
        ok(r["comp"]["config"]["enabled"] is True
           and r["comp"]["config"]["left_pwm_per_rad_s"] == 306
           and r["comp"]["config"]["right_max_pwm"] == 300,
           "保存后的值：%s" % r["comp"]["config"])
        ok(os.path.exists(os.path.join(root, "nav_steer_comp.json")),
           "nav_steer_comp.json 应落盘")

        st, r = call("/api/nav_steer_comp?right_max=999", "POST")
        ok(st == 400 and r["ok"] is False, "越界值应拒绝：%s %s" % (st, r))
        st, r = call("/api/nav_steer_comp?left=abc", "POST")
        ok(st == 400 and r["ok"] is False, "非数字应拒绝：%s %s" % (st, r))

        nc = W.read_nav_comp()
        ok(nc.get("available") is True and nc["config"]["enabled"] is True,
           "状态快照应带转向补偿：%s" % nc)

        st, r = call("/api/nav_steer_comp?enabled=0", "POST")
        ok(st == 200 and r["ok"] and r["comp"]["config"]["enabled"] is False,
           "关闭转向补偿：%s %s" % (st, r))

        # 9. 单点导航 / 自动定位接口
        W.LOC_AUTO_OFF_FILE = os.path.join(root, "loc_auto_off")
        st, r = call("/api/nav/state")
        ok(st == 200 and r["ok"] and "goal" in r and "loc" in r,
           "导航状态：%s %s" % (st, r))
        ok(r["action_server"] is False, "假桥默认没有 action server：%s" % r)

        st, r = call("/api/nav/goal?x=1&y=2&yaw=0", "POST")
        ok(st == 409 and r.get("need_confirm") is True,
           "没勾「场地无人」应拒绝：%s %s" % (st, r))
        st, r = call("/api/nav/goal?x=abc&y=2", "POST")
        ok(st == 400, "非数字坐标应 400：%s %s" % (st, r))
        st, r = call("/api/nav/goal?x=1&y=2&yaw=0&safe=1", "POST")
        ok(st == 409 and "action server" in r.get("msg", ""),
           "Nav2 没起来应拒绝：%s %s" % (st, r))

        # 定位没跑 → 拒绝
        bridge.nav_ok = True
        st, r = call("/api/nav/goal?x=1&y=2&yaw=0&safe=1", "POST")
        ok(st == 409 and "定位" in r.get("msg", ""),
           "定位没跑应拒绝：%s %s" % (st, r))

        # 临时把定位状态换成“可信”
        orig_loc = W.read_loc_status
        W.read_loc_status = lambda: {
            "running": True, "waiting": False, "frozen": False, "stale": False,
            "x": 0.0, "y": 0.0, "yaw": 0.0, "score": 0.03, "good": 0.8,
            "reloc": 1, "lost": 0, "auto": True, "msg": ""}
        try:
            st, r = call("/api/nav/state")
            ok(st == 200 and r["action_server"] is True and r["loc"]["score"] == 0.03,
               "状态应带定位与 action server：%s %s" % (st, r))

            st, r = call("/api/nav/goal?x=1&y=2&yaw=90&safe=1", "POST")
            ok(st == 200 and r["ok"] and r["goal"]["state"] == "executing",
               "发目标：%s %s" % (st, r))
            ok(abs(bridge.sent_goal[2] - math.radians(90)) < 1e-6,
               "yaw 应转成弧度：%s" % (bridge.sent_goal,))

            st, r = call("/api/nav/cancel", "POST")
            ok(st == 200 and r["goal"]["state"] == "canceled",
               "取消目标：%s %s" % (st, r))

            # 目标点在地图障碍里 → 拒绝（假地图：2x2，分辨率 1 m，全 100 = 障碍）
            bridge.map = {"width": 2, "height": 2, "resolution": 1.0,
                          "origin_x": 0.0, "origin_y": 0.0,
                          "data": bytes([100, 100, 100, 100])}
            st, r = call("/api/nav/goal?x=1&y=1&yaw=0&safe=1", "POST")
            ok(st == 409 and "可通行" in r.get("msg", ""),
               "障碍点应拒绝：%s %s" % (st, r))
            bridge.map = None

            st, r = call("/api/loc/relocalize", "POST")
            ok(st == 200 and r["ok"] and bridge.reloc_calls == 1,
               "全图重定位：%s %s" % (st, r))
            bridge.reloc_ok = False
            bridge.reloc_msg = "全图搜索有歧义（自动）：最好 (0.5,0.5,0°) score=0.033，次优 score=0.038"
            st, r = call("/api/loc/relocalize", "POST")
            ok(st == 409 and "歧义" in r["msg"], "重定位失败应 409：%s %s" % (st, r))

            st, r = call("/api/loc/auto?on=0", "POST")
            ok(st == 200 and r["auto"] is False
               and os.path.exists(W.LOC_AUTO_OFF_FILE),
               "关自动重定位应写开关文件：%s %s" % (st, r))
            st, r = call("/api/loc/auto?on=1", "POST")
            ok(st == 200 and r["auto"] is True
               and not os.path.exists(W.LOC_AUTO_OFF_FILE),
               "开自动重定位应删开关文件：%s %s" % (st, r))
        finally:
            W.read_loc_status = orig_loc
            bridge.nav_ok = False
            bridge.reloc_ok = True

        # 远程未授权时，发目标必须被挡（和遥控同级）
        W.set_remote(False)
        st, r = call("/api/nav/goal?x=1&y=2&yaw=0&safe=1", "POST")
        ok(st == 403 and r.get("remote_blocked") is True,
           "远程未授权应拒绝发目标：%s %s" % (st, r))
        W.set_remote(True, 300)

        print("全部 HTTP 接口测试通过")
    finally:
        stop_hb.set()
        srv.shutdown()
        srv.server_close()
        W.set_remote(False)


if __name__ == "__main__":
    main()
