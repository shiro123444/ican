#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""黑匣子记录器（blackboxd.BlackBox）的离车测试，不需要 ROS。"""

import csv
import json
import os
import queue
import shutil
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "car"))

import blackboxd as BB  # noqa: E402


def ok(cond, msg):
    if not cond:
        raise AssertionError(msg)


def _sample(i):
    return {
        "map_x": 1.0 + i * 0.01, "map_y": 2.0, "map_yaw": 0.1,
        "map_src": "amcl", "map_age": 0.01,
        "odom_x": 1.0, "odom_y": 2.0, "odom_yaw": 0.1, "odom_age": 0.01,
        "cmd_v": 0.0, "cmd_w": 0.0, "cmd_age": 0.2,
        "tel_lin": 1560.0, "tel_ang": 90.0, "tel_age": 0.01, "source": "teleop",
        "front": 1.2, "rear": 2.0, "left": 0.8, "right": 0.9,
        "front_rule": 1.3,
        "guard": True, "blocked_dir": "", "blocked_dist": None, "brake": False,
        "safety": True, "latched": False, "capped": False,
        "nav_state": "", "nav_remaining": None,
        "rec_running": False, "replay_state": "", "race_mode": False,
        "line_running": False,
        "load1": 0.5, "mem_free_mb": 1000.0, "disk_free_mb": 5000.0,
        "event": "", "event_note": "",
    }


def _make(tmp, **kw):
    kw.setdefault("segment_sec", 30.0)
    kw.setdefault("low_disk_bytes", 0)
    return BB.BlackBox(tmp, **kw)


def test_csv_roundtrip():
    tmp = tempfile.mkdtemp(prefix="bb_")
    try:
        rec = _make(tmp)
        rec.start("测试", hz=20, note="单元测试")
        for i in range(10):
            rec.sample(_sample(i))
        rec.stop("测完")
        csvs = [n for n in os.listdir(tmp) if n.endswith(".csv")]
        jsons = [n for n in os.listdir(tmp) if n.endswith(".json")]
        ok(len(csvs) == 1, "应有一个 csv：%s" % csvs)
        ok(len(jsons) == 1, "应有一个 json")
        with open(os.path.join(tmp, csvs[0]), "r", encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        ok(len(rows) == 10, "行数 %d" % len(rows))
        ok(list(rows[0].keys()) == BB.COLUMNS, "表头")
        ok(abs(float(rows[0]["tel_lin"]) - 1560.0) < 1e-6, "值")
        with open(os.path.join(tmp, jsons[0]), "r", encoding="utf-8") as fh:
            meta = json.load(fh)
        ok(meta["rows"] == 10, "元数据行数")
        ok(not meta["incomplete"], "正常停止不应标记 incomplete")
        items = rec.list()
        ok(items and items[0]["rows"] == 10, "列表行数")
        ok(not rec.running, "停止后 running=False")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_duplicate_start_and_stop():
    tmp = tempfile.mkdtemp(prefix="bb_")
    try:
        rec = _make(tmp)
        rec.start("a")
        try:
            rec.start("b")
            ok(False, "重复 start 应该失败")
        except RuntimeError:
            pass
        rec.stop()
        rec.stop()      # 幂等
        ok(not rec.running, "stop 幂等")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_mark_event():
    tmp = tempfile.mkdtemp(prefix="bb_")
    try:
        rec = _make(tmp)
        rec.start("事件")
        rec.sample(_sample(0))
        time.sleep(0.05)
        rec.mark("test", "这里有一个标记")
        rec.sample(_sample(1))
        rec.stop()
        csvs = [n for n in os.listdir(tmp) if n.endswith(".csv")]
        with open(os.path.join(tmp, csvs[0]), "r", encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        marks = [r for r in rows if r.get("event") == "test"]
        ok(marks and marks[0]["event_note"] == "这里有一个标记", "事件行")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_segment_rotation():
    tmp = tempfile.mkdtemp(prefix="bb_")
    try:
        rec = _make(tmp, segment_sec=1.0)
        rec.start("分段")
        t0 = time.monotonic()
        i = 0
        while time.monotonic() - t0 < 2.6:
            rec.sample(_sample(i))
            i += 1
            time.sleep(0.02)
        rec.stop()
        csvs = [n for n in os.listdir(tmp) if n.endswith(".csv")]
        ok(len(csvs) >= 2, "应自动分段：%s" % csvs)
        for n in csvs:
            side = n[:-4] + ".json"
            ok(os.path.exists(os.path.join(tmp, side)), "每段应有 sidecar")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_retention():
    tmp = tempfile.mkdtemp(prefix="bb_")
    try:
        rec = _make(tmp, max_files=3, max_total_bytes=10 ** 9)
        for i in range(5):
            fp = os.path.join(tmp, "bb_20260101_0000%02d.csv" % i)
            with open(fp, "w", encoding="utf-8") as fh:
                fh.write("x" * 10)
            os.utime(fp, (1000 + i, 1000 + i))
        rec._retention()
        left = sorted(n for n in os.listdir(tmp) if n.endswith(".csv"))
        ok(len(left) == 3, "应保留 3 个：%s" % left)
        ok("bb_20260101_000000.csv" not in left, "应删最旧")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_recover_part():
    tmp = tempfile.mkdtemp(prefix="bb_")
    try:
        part = os.path.join(tmp, "bb_old_p01.csv.part")
        with open(part, "w", encoding="utf-8") as fh:
            fh.write("t_wall\n1\n")
        rec = _make(tmp)
        ok(not os.path.exists(part), "启动时应把 .part 收尾")
        csvs = [n for n in os.listdir(tmp) if n.endswith(".csv")]
        ok(csvs, "应生成 .csv")
        meta = json.load(open(os.path.join(tmp, csvs[0][:-4] + ".json"),
                              "r", encoding="utf-8"))
        ok(meta.get("incomplete") is True, "恢复文件应标记 incomplete")
        ok(rec.list(), "列表应能读到")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_queue_drop():
    tmp = tempfile.mkdtemp(prefix="bb_")
    try:
        rec = _make(tmp)
        rec._running = True
        rec._q = queue.Queue(maxsize=1)
        rec._q.put_nowait({"x": 1})
        rec.sample(_sample(0))
        rec.sample(_sample(1))
        ok(rec._drops >= 1, "队列满时应计丢样")
        rec._running = False
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_low_disk_refuses_start():
    tmp = tempfile.mkdtemp(prefix="bb_")
    try:
        rec = _make(tmp, low_disk_bytes=10 ** 18)
        try:
            rec.start("没空间")
            ok(False, "低磁盘应拒绝开始")
        except RuntimeError as exc:
            ok("空间" in str(exc), str(exc))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    tests = [(k, v) for k, v in sorted(globals().items())
             if k.startswith("test_") and callable(v)]
    for name, fn in tests:
        fn()
        print("OK  %s" % name)
    print("\n全部 %d 项通过" % len(tests))
