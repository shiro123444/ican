#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地图页「建图 / 存图」HTTP 接口回归（不需要车/ROS，用假 bridge + 假 map_saver）。

跑：python test_web_api.py
"""
import json
import os
import shutil
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "car"))

import racecar_web as W  # noqa: E402

PASS, FAIL = [], []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(("✔ " if cond else "✘ ") + name + (("  " + str(detail)) if detail and not cond else ""))


class FakeBridge:
    available = True

    def __init__(self):
        self._map_time = time.time()

    def pub_count(self, topic):
        return 1


class FakeProc:
    label = "fake"

    def __init__(self, key="fake"):
        self.key = key
        self.started = 0
        self.stopped = 0
        self.is_running = False
        self.cmd = ["bash", "map_static.sh"]

    def running(self):
        return self.is_running

    def external_running(self):
        return False

    def start(self):
        self.started += 1
        self.is_running = True
        return True, "已启动 pid=1"

    def stop(self):
        self.stopped += 1
        self.is_running = False
        return True, "已停止"

    def stop_external(self):
        return self.stop()

    def tail(self, n=200):
        return []


def write_map(d, name, w=4, h=3):
    with open(os.path.join(d, name + ".pgm"), "wb") as fh:
        fh.write(("P5\n%d %d\n255\n" % (w, h)).encode("ascii"))
        fh.write(bytes(range(w * h)))
    with open(os.path.join(d, name + ".yaml"), "w", encoding="utf-8") as fh:
        fh.write("image: %s.pgm\nresolution: 0.05\norigin: [-9.03, -7.22, 0]\n"
                 "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n" % name)


def main():
    tmp = tempfile.mkdtemp(prefix="webapi_")
    old_ws = W.CONFIG["workspace"]
    old_procs = W.PROCESSES
    old_follow = W.FOLLOW
    old_save = W.save_map_as
    srv = None
    try:
        W.CONFIG["workspace"] = tmp
        d = W.map_dir()
        os.makedirs(d)
        write_map(d, "test_map")
        W.PROCESSES = {"mapstatic": FakeProc("mapstatic"), "loc": FakeProc("loc"),
                       "gmapping": FakeProc("gmapping")}
        W.FOLLOW = None

        def fake_save(name, runner=None):
            write_map(d, name, w=7, h=5)
            return {"ok": True, "name": name, "rc": 0, "secs": 0.01,
                    "log": "", "map": W.read_map_info(name), "target": name}

        W.save_map_as = fake_save

        def req(path, method="GET"):
            data = b"" if method == "POST" else None
            r = urllib.request.Request(BASE + path, data=data, method=method)
            try:
                with urllib.request.urlopen(r, timeout=10) as resp:
                    return resp.status, resp.read().decode("utf-8", "replace"), dict(resp.headers)
            except urllib.error.HTTPError as exc:
                return exc.code, exc.read().decode("utf-8", "replace"), dict(exc.headers)

        srv = ThreadingHTTPServer(("127.0.0.1", 0), W.make_handler(None, FakeBridge()))
        BASE = "http://127.0.0.1:%d" % srv.server_address[1]
        threading.Thread(target=srv.serve_forever, daemon=True).start()

        code, body, _ = req("/api/maps")
        j = json.loads(body)
        check("GET /api/maps", code == 200 and j["ok"] and j["active"] == "test_map"
              and [m["name"] for m in j["maps"]] == ["test_map"], body)

        code, body, hdr = req("/api/map/file?name=test_map&ext=yaml")
        check("下载 yaml", code == 200 and "image: test_map.pgm" in body
              and "attachment" in hdr.get("Content-Disposition", ""), body[:80])
        code, body, _ = req("/api/map/file?name=../x&ext=yaml")
        check("下载非法图名 → 400", code == 400, code)

        code, body, _ = req("/api/map/save?name=field_new", "POST")
        j = json.loads(body)
        check("存新图", code == 200 and j["ok"] and os.path.isfile(os.path.join(d, "field_new.pgm")),
              body)
        check("没勾设为当前就不切", W.read_active_map() == "test_map", W.read_active_map())

        code, body, _ = req("/api/map/save?name=field_new", "POST")
        j = json.loads(body)
        check("同名不覆盖 → 409 + exists", code == 409 and j.get("exists"), body)

        code, body, _ = req("/api/map/save?name=field_new&overwrite=1&set_active=1", "POST")
        j = json.loads(body)
        check("覆盖并设为当前", code == 200 and j["ok"] and W.read_active_map() == "field_new",
              body)

        code, body, _ = req("/api/map/save?name=a%20b", "POST")
        check("非法图名 → 400", code == 400, body)

        code, body, _ = req("/api/map/delete?name=field_new", "POST")
        check("当前地图不能删 → 409", code == 409, body)

        code, body, _ = req("/api/map/delete?name=test_map", "POST")
        j = json.loads(body)
        check("删非当前图", code == 200 and j["ok"] and
              not os.path.isfile(os.path.join(d, "test_map.pgm")), body)

        code, body, _ = req("/api/map/activate?name=field_new", "POST")
        j = json.loads(body)
        check("加载选中图（起 mapstatic）", code == 200 and j["ok"] and
              j["active"] == "field_new" and j["need_pose"] is False and
              W.PROCESSES["mapstatic"].started == 1, body)
        check("加载后列表只剩 field_new",
              [m["name"] for m in W.list_saved_maps()] == ["field_new"],
              str(W.list_saved_maps()))

        code, body, _ = req("/api/map/slam?engine=nope&on=1", "POST")
        check("未知建图引擎 → 400", code == 400, body)
        code, body, _ = req("/api/start/gmapping", "POST")
        check("动作卡：加载图在跑时建图 → 409", code == 409, body)
        W.PROCESSES["gmapping"].is_running = True
        code, body, _ = req("/api/map/activate?name=field_new", "POST")
        check("建图在跑时切图 → 409", code == 409, body)
        code, body, _ = req("/api/start/loc", "POST")
        check("建图在跑时启动定位 → 409", code == 409, body)
        W.PROCESSES["gmapping"].is_running = False
        # 地图页的建图接口会自动停掉 mapstatic/loc，应该能直接起来
        code, body, _ = req("/api/map/slam?engine=gmapping&on=1", "POST")
        check("地图页建图会自动停掉图/定位", code == 200 and json.loads(body)["ok"]
              and W.PROCESSES["gmapping"].is_running, body)
        W.PROCESSES["gmapping"].is_running = False
        code, body, _ = req("/api/map/slam?engine=gmapping&on=0", "POST")
        check("停止建图（没在跑也 ok）", code == 200 and json.loads(body)["ok"], body)
    finally:
        if srv is not None:
            srv.shutdown()
            srv.server_close()
        W.CONFIG["workspace"] = old_ws
        W.PROCESSES = old_procs
        W.FOLLOW = old_follow
        W.save_map_as = old_save
        shutil.rmtree(tmp, ignore_errors=True)

    print("\n通过 %d 项，失败 %d 项" % (len(PASS), len(FAIL)))
    return 0 if not FAIL else 1


if __name__ == "__main__":
    sys.exit(main())
