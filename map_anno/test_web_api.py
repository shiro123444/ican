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

    def set_safety(self, on, src=None):
        self.safety = bool(on)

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

    def _sector_net(self, center, half, dist, snap=None):
        return 0, 2.0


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

        print("全部 HTTP 接口测试通过")
    finally:
        stop_hb.set()
        srv.shutdown()
        srv.server_close()
        W.set_remote(False)


if __name__ == "__main__":
    main()
