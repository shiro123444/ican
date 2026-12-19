#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""网页 ↔ 常驻服务（replayd / blackboxd）代理接口的离车测试。

用两个假 HTTP 服务模拟常驻进程，验证：
  * /api/replay/* 走代理；
  * 回放中录制被拒；
  * /api/blackbox/* 启停/状态/列表/下载；
  * 黑匣子 start 不被运动冲突拦截。
"""

import json
import os
import shutil
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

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
    guard_angle = 35.0
    guard_dist = 0.8
    guard_min_points = 2
    steer_trim = 0.0
    guard_yaw_offset = 0.0
    off = {"front": 0.0, "rear": 0.0, "left": 0.0, "right": 0.0}
    off_cal = {}
    topic = "/teleop_cmd_vel"
    _scan_time = time.time()
    scan_net = (0, 2.0)
    scan_min = None

    def __init__(self):
        self.quiet_count = 0
        self.stop_count = 0
        self.commands = []
        self.message = None
        self.nav = {"state": "idle", "active": False}
        self.map = None

    def quiet(self):
        self.quiet_count += 1

    def stop_command(self):
        self.stop_count += 1
        self.commands.append((1500.0, 90.0))

    def set_command(self, lin, ang):
        self.commands.append((float(lin), float(ang)))

    def subscribers(self):
        return 1

    def _snap(self):
        return None

    def _sector_net(self, center, half, dist, snap=None):
        return self.scan_net

    def _sector_min(self, center, half, snap=None):
        return self.scan_min

    def _car_ang(self, a):
        return a

    def gui_state(self):
        return {}

    def guard_status(self):
        return {"on": True, "dist": 0.8, "angle": 35.0,
                "min_points": 2, "yaw": 0.0, "hard": 0.4,
                "blocked": None, "front": 2.0, "rear": 2.0,
                "sectors": {}, "off": self.off, "scan": False}

    def lock_state(self):
        return {"safety": True, "latched": False, "capped": False,
                "move_seconds": 0.0, "since_last_cmd": 0.0,
                "lease_sec": 300.0, "lease_left": None,
                "script_mode": False}

    def has_map(self):
        return bool(self.map)

    def nav_state(self):
        return dict(self.nav)

    def nav_ready(self):
        return False

    def drift_status(self):
        return {}


class FakeDaemon(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _send(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n <= 0:
            return {}
        return json.loads(self.rfile.read(n).decode())

    def do_GET(self):
        path = urllib.parse.urlparse(self.path).path
        st = self.server.state
        if path == "/health":
            return self._send({"ok": True, "version": 1})
        if path == "/status":
            return self._send({"ok": True, **st})
        if path == "/list":
            return self._send({"ok": True, "items": self.server.items})
        return self._send({"ok": False, "msg": "no"}, 404)

    def do_POST(self):
        path = urllib.parse.urlparse(self.path).path
        body = self._body()
        self.server.calls.append((path, body))
        st = self.server.state
        if path == "/start":
            if getattr(self.server, "kind", "") == "blackbox":
                st.update({"running": True, "rows": 0, "bytes": 0,
                           "elapsed": 0.0,
                           "note": body.get("note", "")})
                return self._send({"ok": True, **st})
            st.update({"running": True, "state": "playing",
                       "name": body.get("name", "test"),
                       "from": body.get("from", 1), "to": body.get("to", 1),
                       "block": body.get("from", 1), "block_total": 1,
                       "total": 1.0, "elapsed": 0.0, "progress": 0.0,
                       "on_block": body.get("on_block", "pause"),
                       "beat_timeout": body.get("beat_timeout", 15),
                       "reason": ""})
            return self._send({"ok": True, "name": st["name"], "from": 1, "to": 1,
                               "blocks": 1, "total": 1.0, "move_total": 1.0,
                               "gap_total": 0.0, "scale": 1.0,
                               "on_block": st["on_block"],
                               "beat_timeout": st["beat_timeout"]})
        if path in ("/stop", "/takeover"):
            st.update({"running": False,
                       "state": "aborted" if path == "/takeover" else "idle"})
            return self._send({"ok": True, **st})
        if path == "/beat":
            self.server.beats += 1
            return self._send({"ok": True, **st})
        if path == "/pause":
            st["state"] = "paused_user"
            return self._send({"ok": True, "msg": ""})
        if path == "/resume":
            st["state"] = "playing"
            return self._send({"ok": True, "msg": ""})
        if path == "/config":
            return self._send({"ok": True, "config": {}})
        if path == "/mark":
            self.server.marks.append(body)
            return self._send({"ok": True})
        return self._send({"ok": False, "msg": "no"}, 404)


def make_daemon(port, state, items=None, kind="replay"):
    srv = ThreadingHTTPServer(("127.0.0.1", port), FakeDaemon)
    srv.daemon_threads = True
    srv.state = state
    srv.items = items or []
    srv.calls = []
    srv.beats = 0
    srv.marks = []
    srv.kind = kind
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def request(base, path, method="GET", body=None):
    url = base + path
    data = None
    headers = {}
    if body is not None:
        data = json.dumps(body).encode()
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, method=method, headers=headers)
    try:
        with urllib.request.urlopen(req, timeout=15) as r:
            return r.status, json.loads(r.read().decode())
    except urllib.error.HTTPError as exc:
        try:
            return exc.code, json.loads(exc.read().decode())
        except Exception:  # noqa: BLE001
            return exc.code, {}


def write_rec(root, name):
    doc = {"version": 1, "name": name,
           "blocks": [{"speed": 60, "steer": 0, "dur": 1.0, "gap": 0}],
           "raw": []}
    with open(os.path.join(root, name + ".json"), "w", encoding="utf-8") as fh:
        json.dump(doc, fh, ensure_ascii=False)


def main():
    root = os.path.join(tempfile.gettempdir(), "opencode", "daemon_api_test")
    shutil.rmtree(root, ignore_errors=True)
    os.makedirs(root, exist_ok=True)
    rec_dir = os.path.join(root, "recordings")
    bb_dir = os.path.join(root, "blackbox")
    os.makedirs(rec_dir, exist_ok=True)
    os.makedirs(bb_dir, exist_ok=True)
    W.CONFIG["workspace"] = root
    W.CONFIG["ui_file"] = os.path.join(HERE, "..", "car", "racecar_ui.html")
    W.CONFIG["recordings_dir"] = rec_dir
    W.CONFIG["blackbox_dir"] = bb_dir
    W.CONFIG["replay_max_sec"] = 120.0
    W.CONFIG["replay_pause_max_sec"] = 60.0
    W.NEARFIELD = None
    W.set_remote(True, 300)

    rep_state = {"online": True, "service": "daemon", "running": False,
                 "state": "idle", "reason": "", "name": "", "available": True}
    bb_state = {"online": True, "version": 1, "running": False,
                "session": None, "name": "", "note": "", "elapsed": 0.0,
                "rows": 0, "bytes": 0, "drops": 0, "current": None,
                "dir": bb_dir, "disk_free_mb": 1000.0}
    rep = make_daemon(0, rep_state)
    bb = make_daemon(0, bb_state, items=[
        {"name": "bb_20260101_000000_t_p01.csv", "base": "bb_20260101_000000_t_p01",
         "size": 123, "time": "2026-01-01 00:00:00", "duration": 1.0,
         "rows": 10, "note": "t", "running": False, "incomplete": False}
    ], kind="blackbox")
    # 下载用的真实文件
    with open(os.path.join(bb_dir, "bb_20260101_000000_t_p01.csv"), "wb") as fh:
        fh.write(b"a,b\n1,2\n")

    bridge = FakeBridge()
    stop_hb = threading.Event()

    def lidar_heartbeat():
        while not stop_hb.is_set():
            bridge._scan_time = time.time()
            time.sleep(0.1)

    threading.Thread(target=lidar_heartbeat, daemon=True).start()
    W.REPLAY = W.ReplayProxy(
        bridge, W.HttpDaemon("replayd", f"http://127.0.0.1:{rep.server_port}"), 120.0, 60.0)
    W.BLACKBOX = W.BlackboxProxy(
        W.HttpDaemon("blackboxd", f"http://127.0.0.1:{bb.server_port}"), bb_dir)
    W.REC = W.TR.TeleopRecorder(max_sec=300)
    W.RACE.update({"mode": False, "running": False})

    srv = ThreadingHTTPServer(("127.0.0.1", 0), W.make_handler(None, bridge))
    base = f'http://127.0.0.1:{srv.server_port}'
    def call(path, method='GET', body=None):
        return request(base, path, method, body)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        write_rec(rec_dir, "代理测试")
        time.sleep(0.7)   # 等代理首次轮询
        with urllib.request.urlopen(base + '/', timeout=10) as resp:
            html = resp.read().decode("utf-8", "replace")
        ok('id="bbCard"' in html and 'id="bbTop"' in html,
           "UI 应包含黑匣子卡片/角标")
        ok('id="simZebra"' in html and 'id="camHud"' in html and 'id="percHud"' in html,
           "UI 应包含模拟识别按钮/摄像头 HUD")
        ok('id="ptBtns"' in html and 'data-pt="6"' in html,
           "UI 应包含路径点 1-6 容器")
        st, r = call("/api/status")
        ok(st == 200 and "blackbox" in r and "replay" in r,
           "status 应包含 blackbox/replay")
        ok(st == 200 and isinstance(r.get("sim"), dict),
           "status 应包含 sim")
        st, r = call("/api/sim")
        ok(st == 200 and r.get("kind") is None, "模拟状态初始应为空：%s %s" % (st, r))
        st, r = call("/api/sim?kind=red", "POST")
        ok(st == 200 and r.get("kind") == "red", "模拟红灯：%s %s" % (st, r))
        st, r = call("/api/sim?kind=zebra", "POST")
        ok(st == 200 and r.get("kind") == "zebra" and r.get("light") == "red",
           "斑马线应临时覆盖红灯：%s %s" % (st, r))
        st, r = call("/api/sim?kind=green", "POST")
        ok(st == 200 and r.get("kind") == "green" and r.get("zebra") is False,
           "手动切绿灯应取消斑马线：%s %s" % (st, r))
        st, r = call("/api/sim?kind=green", "POST")
        ok(st == 200 and r.get("kind") is None, "再点绿灯应取消：%s %s" % (st, r))
        st, r = call("/api/sim?kind=red", "POST")
        st, r = call("/api/sim?kind=zebra", "POST")
        W.SIM["zebra_until"] = time.time() - 0.1
        st, r = call("/api/sim")
        ok(st == 200 and r.get("kind") == "red" and r.get("zebra") is False,
           "斑马线到期应恢复红灯：%s %s" % (st, r))
        st, r = call("/api/sim?kind=clear", "POST")
        ok(st == 200 and r.get("kind") is None, "清空模拟状态：%s %s" % (st, r))
        st, r = call("/api/sim?kind=flash", "POST")
        ok(st == 200 and r.get("flash_seq", 0) >= 1,
           "摄像头页空格闪光事件：%s %s" % (st, r))
        st, r = call("/api/sim?kind=point&n=3", "POST")
        ok(st == 200 and r.get("point") == 3, "显示路径点 3：%s %s" % (st, r))
        st, r = call("/api/sim?kind=point&n=4", "POST")
        ok(st == 200 and r.get("point") == 4, "切换路径点 4：%s %s" % (st, r))
        st, r = call("/api/sim?kind=point&n=4", "POST")
        ok(st == 200 and r.get("point") is None, "再按路径点 4 取消：%s %s" % (st, r))
        st, r = call("/api/sim/stage?kind=point&n=5", "POST")
        ok(st == 200 and r.get("point") == 5 and r.get("light") is None,
           "全屏序列路径点独占：%s %s" % (st, r))
        st, r = call("/api/sim/stage?kind=zebra&hold=1", "POST")
        ok(st == 200 and r.get("zebra") and r.get("zebra_left", 0) > 60,
           "全屏序列斑马线保持：%s %s" % (st, r))
        st, r = call("/api/sim/stage?kind=clear", "POST")
        ok(st == 200 and r.get("kind") is None and r.get("point") is None,
           "全屏序列清空：%s %s" % (st, r))

        # 路径点 1-6：用假定位位姿标记/读取/清空
        old_loc = W.read_loc_status
        W.read_loc_status = lambda: {"x": 1.25, "y": -2.5, "yaw": 0.5,
                                     "stale": False}
        try:
            call("/api/points/clear?all=1", "POST")
            st, r = call("/api/points/mark?n=2", "POST")
            ok(st == 200 and r.get("ok") and r["point"]["x"] == 1.25,
               "标记路径点 2：%s %s" % (st, r))
            st, r = call("/api/points")
            ok(st == 200 and "2" in r.get("points", {}),
               "读取路径点：%s %s" % (st, r))
            st, r = call("/api/status")
            ok(st == 200 and "2" in (r.get("points") or {}).get("points", {}),
               "status 应包含路径点")
            st, r = call("/api/points/mark?n=7", "POST")
            ok(st == 400, "路径点编号越界应拒绝：%s %s" % (st, r))
            st, r = call("/api/points/clear?all=1", "POST")
            ok(st == 200 and not r.get("points"), "清空路径点：%s %s" % (st, r))
        finally:
            W.read_loc_status = old_loc

        st, r = call("/api/replay/status")
        ok(st == 200 and r.get("online") is True, "回放状态应在线：%s %s" % (st, r))

        st, r = call("/api/replay/start?name=" + urllib.parse.quote("代理测试") +
                     "&from=1&to=1&beat=15", "POST")
        ok(st == 200 and r.get("ok"), "回放 start：%s %s" % (st, r))
        ok(any(p == "/start" for p, _ in rep.calls), "应调用 daemon /start")
        ok(bridge.quiet_count >= 1, "开始前应 quiet 网页侧")
        st, r = call("/api/replay/status")
        ok(r.get("running") is True, "回放状态应 running：%s" % r)

        st, r = call("/api/record/start?name=x", "POST")
        ok(st == 409, "回放中录制应被拒：%s %s" % (st, r))

        st, r = call("/api/replay/beat", "POST")
        ok(st == 200 and rep.beats >= 1, "beat 应转发")
        st, r = call("/api/replay/stop", "POST")
        ok(st == 200, "回放 stop：%s %s" % (st, r))
        ok(any(p == "/stop" for p, _ in rep.calls), "应调用 daemon /stop")

        # 黑匣子：回放中也能 start（只读）
        rep_state.update({"running": True, "state": "playing"})
        st, r = call("/api/blackbox/start?hz=20&note=" +
                     urllib.parse.quote("只读"), "POST")
        ok(st == 200 and r.get("ok"), "黑匣子 start：%s %s" % (st, r))
        ok(bb_state["running"] is True, "假 daemon 应进入记录")
        st, r = call("/api/blackbox/status")
        ok(st == 200 and r.get("running") is True, "黑匣子状态 running")
        st, r = call("/api/blackbox/list")
        ok(st == 200 and r["items"] and r["items"][0]["rows"] == 10,
           "黑匣子列表：%s" % r)
        # 下载是 CSV，不能走 JSON 解析
        req = urllib.request.Request(
            base + "/api/blackbox/download?name=" +
            urllib.parse.quote("bb_20260101_000000_t_p01.csv"))
        with urllib.request.urlopen(req, timeout=10) as resp:
            data = resp.read()
        ok(data.startswith(b"a,b"), "下载内容")
        st, r = call("/api/blackbox/mark?label=mark&note=hi", "POST")
        ok(st == 200 and bb.marks, "标记应转发")
        st, r = call("/api/blackbox/stop", "POST")
        ok(st == 200 and bb_state["running"] is False, "黑匣子 stop")
    finally:
        stop_hb.set()
        srv.shutdown()
        rep.shutdown()
        bb.shutdown()
        shutil.rmtree(root, ignore_errors=True)
    print("全部代理接口测试通过")


if __name__ == "__main__":
    main()
