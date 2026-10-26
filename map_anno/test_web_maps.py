#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地图页「建图 / 存图」后端纯函数回归（不需要车、不需要 ROS）。

跑：python test_web_maps.py
"""
import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "car"))

import racecar_web as W  # noqa: E402

PASS = []
FAIL = []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(("✔ " if cond else "✘ ") + name + (("  " + detail) if detail and not cond else ""))


def write_map(d, name, w=4, h=3, res=0.05, origin="-9.03, -7.22, 0"):
    pgm = os.path.join(d, name + ".pgm")
    yml = os.path.join(d, name + ".yaml")
    with open(pgm, "wb") as fh:
        fh.write(("P5\n%d %d\n255\n" % (w, h)).encode("ascii"))
        fh.write(bytes(range(w * h)))
    with open(yml, "w", encoding="utf-8") as fh:
        fh.write("image: %s.pgm\nresolution: %s\norigin: [%s]\n"
                 "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
                 % (name, res, origin))
    return pgm, yml


def main():
    old_ws = W.CONFIG["workspace"]
    tmp = tempfile.mkdtemp(prefix="webmaps_")
    try:
        W.CONFIG["workspace"] = tmp
        d = W.map_dir()
        os.makedirs(d)
        check("map_dir 指向 workspace/src/racecar/map",
              os.path.normpath(d).endswith(os.path.normpath("src/racecar/map")))

        # ---- 图名 ----
        check("图名：英数下划线短横线", W.sanitize_map_name("field_2026-10-26") == "field_2026-10-26")
        check("图名：中文也允许", W.sanitize_map_name("场地_东") == "场地_东")
        for bad in ("../x", "a b", "a/b", "", "x" * 49):
            try:
                W.sanitize_map_name(bad)
                check("拒绝非法图名 %r" % bad, False)
            except ValueError:
                check("拒绝非法图名 %r" % bad, True)
        check("默认图名格式", W.MAP_NAME_RE.match(W.default_map_name()) is not None,
              W.default_map_name())

        # ---- 列表 / 元数据 ----
        write_map(d, "test_map")
        write_map(d, "field_a", w=6, h=5, res=0.1)
        info = W.read_map_info("field_a")
        check("读 yaml：分辨率", info and abs(info["resolution"] - 0.1) < 1e-6, str(info))
        check("读 yaml：原点", info and info["origin"] == [-9.03, -7.22, 0.0], str(info))
        check("读 pgm：尺寸", info and (info["width"], info["height"]) == (6, 5), str(info))
        names = [m["name"] for m in W.list_saved_maps()]
        check("列表包含两张图", set(names) == {"test_map", "field_a"}, str(names))
        check("缺 yaml 不算一张图",
              (os.remove(os.path.join(d, "field_a.yaml")) is None) and
              "field_a" not in [m["name"] for m in W.list_saved_maps()])

        # ---- 当前地图 ----
        check("没有 .active_map → 回退 test_map", W.read_active_map() == "test_map",
              W.read_active_map())
        write_map(d, "field_b")
        W.write_active_map("field_b")
        check("写/读 .active_map", W.read_active_map() == "field_b", W.read_active_map())
        W.write_active_map("no_such_map")
        check("当前图被删/不存在 → 回退 test_map", W.read_active_map() == "test_map")

        # ---- 存图 ----
        calls = []

        def fake_ok(cmd):
            calls.append(cmd)
            pgm, yml = write_map(d, "field_new", w=8, h=7)
            with open(yml, "w", encoding="utf-8") as fh:
                fh.write("image: %s\nresolution: 0.05\norigin: [-9.03, -7.22, 0]\n"
                         "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n" % pgm)
            return 0, "saved"

        r = W.save_map_as("field_new", runner=fake_ok)
        check("save：成功", r["ok"] and r["map"]["width"] == 8, str(r))
        check("save：yaml image 改成相对名", r["map"]["image"] == "field_new.pgm",
              str(r["map"]))
        check("save：调的是 map_saver_cli",
              "map_saver_cli" in " ".join(calls[0]) and
              ('field_new"' in calls[0][-1]),
              str(calls))
        r = W.save_map_as("field_fail", runner=lambda cmd: (1, "boom"))
        check("save：失败要报错", (not r["ok"]) and r["rc"] == 1 and "boom" in r["log"], str(r))

        # ---- 删除 ----
        W.write_active_map("test_map")
        try:
            W.delete_map_files("test_map")
            check("当前地图不能删", False)
        except ValueError:
            check("当前地图不能删", True)
        moved = W.delete_map_files("field_b")
        trash = os.path.join(d, ".trash")
        check("删除是挪到 .trash", bool(moved) and os.path.isdir(trash) and
              all(os.path.isfile(os.path.join(trash, m)) for m in moved), str(moved))
        check("删除后列表里没有它", "field_b" not in [m["name"] for m in W.list_saved_maps()])
        try:
            W.delete_map_files("field_b")
            check("删不存在的图要报错", False)
        except FileNotFoundError:
            check("删不存在的图要报错", True)

        # ---- 状态包 ----
        st = W.maps_state(None)
        check("maps_state 有列表/当前图/默认名",
              st["ok"] and st["active"] == "test_map" and isinstance(st["maps"], list)
              and st["default"] and st["live"] == -1, str(st))
    finally:
        W.CONFIG["workspace"] = old_ws
        shutil.rmtree(tmp, ignore_errors=True)

    print("\n通过 %d 项，失败 %d 项" % (len(PASS), len(FAIL)))
    return 0 if not FAIL else 1


if __name__ == "__main__":
    sys.exit(main())
