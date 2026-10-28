#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""teleop_record.py 的离线回归测试（不依赖 ROS，PC 上直接跑）。

用法：
    python test_teleop_record.py
"""

import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "car"))

import teleop_record as TR  # noqa: E402


# ---------------------------------------------------------------------------
# 断言
# ---------------------------------------------------------------------------
def ok(cond, msg):
    if not cond:
        raise AssertionError(msg)


def close(a, b, eps=0.06):
    return abs(float(a) - float(b)) <= eps


def test_clamp():
    ok(TR.clamp_speed(999) == 180, "speed 上限")
    ok(TR.clamp_speed(-999) == -170, "speed 下限")
    ok(TR.clamp_steer(99) == 36.0, "steer 右")
    ok(TR.clamp_steer(-99) == -36.0, "steer 左")
    lin, ang = TR.clamp_lin_ang(9999, -100)
    ok(lin == 1680 and ang == 54, "clamp_lin_ang：%s %s" % (lin, ang))
    lin, ang = TR.clamp_lin_ang(-9999, 999)
    ok(lin == 1330 and ang == 126, "clamp_lin_ang 反向：%s %s" % (lin, ang))
    ok(TR.speed_hint(0).startswith("不走"), "0 速度提示")
    ok("死区" in TR.speed_hint(30), "死区提示")
    ok("可靠" in TR.speed_hint(60), "可靠提示")


def test_rle():
    samples = [(0.0, 0, 0), (0.05, 0, 0), (0.1, 60, 0),
               (0.15, 60, 0), (0.2, 60, -20), (0.25, 0, 0)]
    runs = TR.rle_samples(samples)
    ok(len(runs) == 3, "rle 段数 %d" % len(runs))
    ok(close(runs[0][0], 0.1), "rle 第一段 %.2f" % runs[0][0])
    ok(runs[0][1] == 0 and runs[0][2] == 0, "rle 第一段值")
    ok(runs[1][1] == 60 and runs[1][2] == 0, "rle 第二段值")
    ok(runs[2][2] == -20, "rle 第三段转向")
    ok(close(sum(r[0] for r in runs), 0.2), "rle 总时长")


def test_segment_basic():
    runs = [[0.5, 0, 0], [0.5, 60, 0], [0.4, 0, 0],
            [0.5, 60, -20], [0.3, 0, 0]]
    blocks, warn = TR.segment(runs)
    ok(len(blocks) == 2, "基础分段：%d 段" % len(blocks))
    ok(blocks[0]["speed"] == 60 and blocks[0]["steer"] == 0, "第一段值")
    ok(close(blocks[0]["gap"], 0.0), "第一段 gap 应为 0")
    ok(blocks[1]["speed"] == 60 and blocks[1]["steer"] == -20, "第二段值")
    ok(close(blocks[1]["gap"], 0.4), "第二段 gap %.2f" % blocks[1]["gap"])
    ok(blocks[0]["id"] == 1 and blocks[1]["id"] == 2, "id 编号")


def test_segment_short_pause():
    # 0.05s 的停顿夹在两个相同动作之间：并成一段
    runs = [[0.5, 60, 0], [0.05, 0, 0], [0.5, 60, 0]]
    blocks, _ = TR.segment(runs)
    ok(len(blocks) == 1, "短停顿应合并：%d 段" % len(blocks))
    ok(close(blocks[0]["dur"], 1.05), "合并后时长 %.2f" % blocks[0]["dur"])


def test_segment_short_glitch():
    # 0.05s 的反向抖动：丢掉，不应产生倒车动作
    runs = [[0.5, 60, 0], [0.05, -60, 0], [0.5, 60, 0]]
    blocks, _ = TR.segment(runs)
    ok(len(blocks) == 1, "短抖动应丢弃：%d 段" % len(blocks))
    ok(blocks[0]["speed"] == 60, "抖动后方向")


def test_segment_keep_short():
    # 阈值设 0：短抖动和短停顿都保留，可逆地恢复原始操作
    runs = [[0.5, 60, 0], [0.05, -60, 0], [0.5, 60, 0]]
    blocks, warn = TR.segment(runs, min_action=0, min_pause=0)
    ok(len(blocks) == 3, "保留短抖动：%d 段" % len(blocks))
    ok(blocks[1]["speed"] == -60 and close(blocks[1]["dur"], 0.05),
       "保留的反向碎片：%s" % blocks[1])
    ok(warn["glitch"] == 0, "不剔除就不该有 glitch 计数")

    runs = [[0.5, 60, 0], [0.05, 0, 0], [0.5, 60, 0]]
    blocks, _ = TR.segment(runs, min_action=0, min_pause=0)
    ok(len(blocks) == 2, "保留短停顿：%d 段" % len(blocks))
    ok(close(blocks[1]["gap"], 0.05), "短停顿应成为 gap：%.2f" % blocks[1]["gap"])

    # 默认阈值下仍然合并/剔除，切回去结果可复现
    blocks, warn = TR.segment([[0.5, 60, 0], [0.05, 0, 0], [0.5, 60, 0]])
    ok(len(blocks) == 1 and close(blocks[0]["dur"], 1.05), "默认短停顿合并")
    ok(warn["short_pause"] == 0, "夹在同动作间的停顿应并入而非丢弃")


def test_segment_warnings_and_meta():
    w = TR.segment_warnings({"glitch": 2, "short_pause": 3})
    ok(any("已忽略 2 个" in x and "0.12" in x for x in w), "抖动提示：%s" % w)
    ok(any("已忽略 3 个" in x and "0.20" in x for x in w), "停顿提示：%s" % w)
    w2 = TR.segment_warnings({"glitch": 2, "short_pause": 3}, keep_short=True)
    ok(any("已恢复" in x and "2 个" in x and "3 个" in x for x in w2),
       "恢复提示：%s" % w2)
    m = TR.seg_meta({"glitch": 2, "short_pause": 3, "split": 1}, keep_short=True)
    ok(m["keep_short"] is True and m["glitch"] == 2 and m["short_pause"] == 3,
       "seg 元数据：%s" % m)
    ok(TR.is_stale_warning("已忽略 1 个 <0.12s 的抖动动作"), "旧抖动提示可覆盖")
    ok(TR.is_stale_warning("2 段速度低于死区（<44），回放时可能不动"),
       "死区提示可覆盖")
    ok(not TR.is_stale_warning("这条提示别删"), "未知提示应保留")


def test_segment_direction():
    runs = [[0.5, 60, 0], [0.5, -60, 0]]
    blocks, _ = TR.segment(runs)
    ok(len(blocks) == 2, "方向改变应分两段")
    ok(blocks[0]["speed"] == 60 and blocks[1]["speed"] == -60, "正负方向")


def test_segment_pure_steer():
    runs = [[0.5, 0, -20]]
    blocks, _ = TR.segment(runs)
    ok(len(blocks) == 1, "只转向应保留一段")
    ok(blocks[0]["speed"] == 0 and blocks[0]["steer"] == -20, "只转向值")


def test_segment_long_and_gap():
    runs = [[0.5, 60, 0], [40, 0, 0], [0.5, 60, 0]]
    blocks, warn = TR.segment(runs)
    ok(len(blocks) == 2, "长停顿两侧两段")
    ok(close(blocks[1]["gap"], 30.0), "长停顿应截到 30s：%.1f" % blocks[1]["gap"])
    ok(warn["gap_cap"] >= 1, "gap_cap 警告")

    runs = [[61, 60, 0]]
    blocks, warn = TR.segment(runs)
    ok(len(blocks) == 3, "61s 应拆成 3 段：%d" % len(blocks))
    ok(close(blocks[0]["dur"], 30) and close(blocks[2]["dur"], 1),
       "拆分时长 %s" % [b["dur"] for b in blocks])
    ok(warn["split"] >= 2, "split 警告")


def test_validate_blocks():
    blocks = [
        {"speed": 999, "steer": 99, "dur": 0, "gap": -1},
        {"speed": 0, "steer": 0, "dur": 0.5, "gap": 0.2},
        {"speed": 60, "steer": 0, "dur": 1.0, "gap": 0.5},
        {"speed": 60, "steer": 0, "dur": 0.5, "gap": 0.0},
    ]
    cleaned, warns, err = TR.validate_blocks(blocks)
    ok(err is None, "校验报错：%s" % err)
    ok(cleaned[0]["speed"] == 180 and cleaned[0]["steer"] == 36, "越界夹紧")
    ok(cleaned[0]["dur"] == 0.05 and cleaned[0]["gap"] == 0, "时长/停顿夹紧")
    # 纯中性段变成下一段的 gap，且同状态无停顿段合并
    ok(len(cleaned) == 2, "清洗后段数 %d" % len(cleaned))
    ok(close(cleaned[1]["gap"], 0.2 + 0.5 + 0.5), "中性段转停顿 %.2f"
       % cleaned[1]["gap"])
    ok(close(cleaned[1]["dur"], 1.5), "同状态合并 %.2f" % cleaned[1]["dur"])
    ok(any("修正" in w for w in warns), "应有修正警告")


def test_timeline():
    blocks = [
        {"id": 1, "speed": 60, "steer": 0, "dur": 1.0, "gap": 2.0},
        {"id": 2, "speed": 60, "steer": -20, "dur": 0.5, "gap": 0.5},
        {"id": 3, "speed": -60, "steer": 0, "dur": 1.0, "gap": 0.0},
    ]
    steps, total, move, gap, fi, ti, sc = TR.build_timeline(
        blocks, 2, 3, time_scale=2.0, include_first_gap=False)
    ok(fi == 2 and ti == 3 and sc == 2.0, "范围/倍率")
    ok(len(steps) == 2, "时间线步数 %d" % len(steps))
    ok(steps[0]["kind"] == "move" and close(steps[0]["dur"], 1.0),
       "第一段（跳过起始停顿、2x 时长）")
    ok(close(total, 3.0), "总时长 %.2f" % total)
    ok(close(move, 3.0) and close(gap, 0.0), "移动/停顿拆分")

    # 包含起始停顿时应多一个 gap
    steps2, total2, move2, gap2, _, _, _ = TR.build_timeline(
        blocks, 2, 3, time_scale=1.0, include_first_gap=True)
    ok(len(steps2) == 3, "含起始停顿的步数 %d" % len(steps2))
    ok(steps2[0]["kind"] == "gap" and close(steps2[0]["dur"], 0.5),
       "起始停顿 0.5s")
    ok(close(total2, 2.0) and close(gap2, 0.5), "含停顿总时长 %.2f" % total2)

    s = TR.timeline_summary(blocks, 1, 3, 1.0, True)
    ok(s["blocks"] == 3 and close(s["total"], 5.0), "摘要总时长")
    ok(s["deadzone_blocks"] == 0, "摘要死区")
    ok(s["max_speed"] == 60 and s["min_speed"] == -60, "摘要速度范围")

    blocks2 = [{"id": 1, "speed": 30, "steer": 0, "dur": 0.5, "gap": 0}]
    s2 = TR.timeline_summary(blocks2, 1, 1)
    ok(s2["deadzone_blocks"] == 1, "死区段统计")
    ok(any("死区" in w for w in s2["warnings"]), "死区警告")


def test_filter_jitter():
    blocks = [
        {"id": 1, "speed": 60, "steer": 0, "dur": 0.05, "gap": 0.5},
        {"id": 2, "speed": 60, "steer": 0, "dur": 0.5, "gap": 0.1},
        {"id": 3, "speed": 0, "steer": 0, "dur": 0.4, "gap": 0.3},
    ]
    out = TR.filter_jitter(blocks)
    ok("_skip" not in blocks[0], "过滤不能改原动作表")
    ok(out[0].get("_skip") is True, "短动作应标记跳过")
    ok(out[1]["gap"] == 0.0, "短停顿归零")
    ok(close(out[2]["gap"], 0.3), "长停顿保留")
    steps, total, move, gap, _, _, _ = TR.build_timeline(
        out, 1, 3, 1.0, include_first_gap=False)
    ok(not any(s.get("block") == 1 for s in steps), "跳过的块不应进时间线")
    ok(close(total, 1.2), "过滤后总时长 %.2f" % total)
    s = TR.timeline_summary(out, 1, 3)
    ok(s["blocks"] == 2, "摘要只数实际执行的段：%s" % s)


def test_recorder_autosave():
    rec = TR.TeleopRecorder(max_sec=0.5)
    t0 = 200.0
    rec.start("到上限", t0)
    rec.sample(t0 + 0.1, 60, 0)
    rec.sample(t0 + 0.6, 60, 0)   # 超过 0.5s → 自动停
    ok(rec.status()["auto_stopped"] is True, "超过上限应 auto_stopped")
    ok(rec.need_autosave() is True, "应需要自动保存")
    doc = rec.take_auto_doc(t0 + 0.7)
    ok(doc is not None and doc["blocks"], "自动保存应生成动作")
    ok(close(doc["duration"], 0.5, 0.02), "自动保存时长应截到上限：%.2f"
       % doc["duration"])
    # 名字不匹配（期间开始了新录制）时不能把状态写到新录制上
    ok(rec.mark_saved(True, name="别的") is False, "名字不匹配应拒绝 mark_saved")
    ok(rec.mark_saved(True, name=doc["name"]) is True, "名字匹配应 mark_saved")
    ok(rec.status()["last_saved"] == doc["name"], "last_saved 应更新")


def test_recorder():
    rec = TR.TeleopRecorder(max_sec=10)
    t0 = 100.0
    rec.start("测试", t0)
    # 0.45s 中位
    for i in range(9):
        rec.sample(t0 + i * 0.05, 0, 0)
    # 0.5s 前进
    for i in range(10):
        rec.sample(t0 + 0.5 + i * 0.05, 60, 0)
    # 0.4s 停顿
    for i in range(8):
        rec.sample(t0 + 1.0 + i * 0.05, 0, 0)
    # 0.5s 前进+左
    for i in range(10):
        rec.sample(t0 + 1.4 + i * 0.05, 60, -20)
    doc = rec.stop(t0 + 2.0)
    ok(doc is not None, "录制应有 doc")
    ok(len(doc["blocks"]) == 2, "录制分段 %d" % len(doc["blocks"]))
    ok(doc["blocks"][0]["speed"] == 60 and doc["blocks"][0]["steer"] == 0,
       "录制第一段")
    ok(close(doc["blocks"][1]["gap"], 0.4, 0.1),
       "录制停顿 %.2f" % doc["blocks"][1]["gap"])
    ok(close(doc["duration"], 2.0, 0.1), "录制总时长 %.2f" % doc["duration"])
    ok(doc.get("seg") and doc["seg"].get("blocks_mode") == "full"
       and doc["seg"]["keep_short"] is True,
       "录制应保存完整动作表（抖动留到回放再决定）：%s" % doc.get("seg"))
    ok(doc.get("drop_jitter") is True, "新录制默认回放剔除抖动")
    ok(rec.status()["running"] is False, "录制应停止")


# ---------------------------------------------------------------------------
# 回放：FakeBridge
# ---------------------------------------------------------------------------
class FakeBridge:
    def __init__(self):
        self.available = True
        self._scan_time = time.time()
        self.token = 0
        self.script = False
        self.lock = threading.Lock()
        self.commands = []
        self.brake_count = 0
        self.stop_count = 0
        self.blocked = False

    def begin_script(self):
        with self.lock:
            self.token += 1
            self.script = True
            return self.token

    def script_command(self, token, lin, ang):
        with self.lock:
            if token != self.token:
                return False
            self.script = True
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

    def stop_command(self):
        with self.lock:
            self.token += 1
            self.script = False
            self.commands.append((time.monotonic(), 1500.0, 90.0))
            self.stop_count += 1

    def brake_now(self, sec=0.3):
        with self.lock:
            self.brake_count += 1

    def path_blocked(self, fwd=True):
        return {"why": "测试障碍", "dist": 0.3, "points": 3} if self.blocked else None

    def subscribers(self):
        return 1

    def lookup_2d(self, parent, child):
        return None


def wait_until(cond, timeout=4.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_player_done():
    br = FakeBridge()
    p = TR.ReplayPlayer(br, max_sec=10, pause_max_sec=2)
    blocks = [{"id": 1, "speed": 60, "steer": 0, "dur": 0.25, "gap": 0},
              {"id": 2, "speed": 60, "steer": -20, "dur": 0.25, "gap": 0.1}]
    info = p.start(blocks, 1, 2, 1.0, "pause", 0, False, name="t")
    ok(info["total"] > 0, "回放总时长")
    ok(wait_until(lambda: not p.running(), 4.0), "回放应结束")
    st = p.status()
    ok(st["state"] == "done", "回放完成状态：%s" % st["state"])
    ok(st["progress"] == 1.0, "进度应为 1")
    ok(any(c[1] != 1500 for c in br.commands), "应发过动作指令")
    ok(any(c[1] == 1500 for c in br.commands), "应发过中位")
    ok(br.script is False, "脚本模式应关闭")
    ok(br.brake_count >= 1, "结束应点刹")


def test_player_takeover():
    br = FakeBridge()
    p = TR.ReplayPlayer(br, max_sec=10, pause_max_sec=2)
    blocks = [{"id": 1, "speed": 60, "steer": 0, "dur": 2.0, "gap": 0}]
    p.start(blocks, 1, 1, 1.0, "pause", 0, False, name="t")
    time.sleep(0.15)
    p.abort("手动接管", takeover=True)
    ok(wait_until(lambda: not p.running(), 2.0), "接管后应退出")
    st = p.status()
    ok(st["state"] == "aborted", "接管状态：%s" % st["state"])
    ok("手动接管" in st["reason"], "接管原因：%s" % st["reason"])
    # 接管时不应该再覆盖手动指令（不点刹、不 stop_command）
    ok(br.brake_count == 0, "接管不应点刹：%d" % br.brake_count)
    ok(br.stop_count == 0, "接管不应 stop_command：%d" % br.stop_count)


def test_player_obstacle_pause():
    br = FakeBridge()
    br.blocked = True
    p = TR.ReplayPlayer(br, max_sec=10, pause_max_sec=3)
    blocks = [{"id": 1, "speed": 60, "steer": 0, "dur": 0.5, "gap": 0}]
    p.start(blocks, 1, 1, 1.0, "pause", 0, False, name="t")
    ok(wait_until(lambda: p.status()["state"] == "paused_obstacle", 2.0),
       "应进入障碍暂停：%s" % p.status()["state"])
    # 障碍还在时不能继续
    ok(p.resume()[0] is False, "障碍还在时应拒绝继续")
    br.blocked = False
    ok(p.resume()[0] is True, "障碍清后应允许继续")
    ok(wait_until(lambda: not p.running(), 2.0), "继续后应跑完")
    ok(p.status()["state"] == "done", "障碍暂停后完成：%s" % p.status()["state"])


def test_player_pause_heartbeat():
    br = FakeBridge()
    p = TR.ReplayPlayer(br, max_sec=10, pause_max_sec=5)
    blocks = [{"id": 1, "speed": 60, "steer": 0, "dur": 3.0, "gap": 0}]
    p.start(blocks, 1, 1, 1.0, "pause", 0.6, False, name="t")
    time.sleep(0.15)
    ok(p.pause()[0] is True, "应能暂停")
    ok(wait_until(lambda: p.status()["state"] == "paused_user", 1.0),
       "应进入手动暂停")
    # 暂停期间不发心跳：必须自动中止，不能等 auto 模式自己恢复
    ok(wait_until(lambda: p.status()["state"] == "aborted", 2.0),
       "暂停中断线应中止：%s" % p.status())
    ok("网页断线" in p.status().get("reason", ""),
       "暂停断线原因：%s" % p.status().get("reason"))


def main():
    tests = [
        test_clamp,
        test_rle,
        test_segment_basic,
        test_segment_short_pause,
        test_segment_short_glitch,
        test_segment_keep_short,
        test_segment_warnings_and_meta,
        test_segment_direction,
        test_segment_pure_steer,
        test_segment_long_and_gap,
        test_validate_blocks,
        test_timeline,
        test_filter_jitter,
        test_recorder_autosave,
        test_recorder,
        test_player_done,
        test_player_takeover,
        test_player_obstacle_pause,
        test_player_pause_heartbeat,
    ]
    for t in tests:
        t()
        print("OK  %s" % t.__name__)
    print("\n全部 %d 项通过" % len(tests))


if __name__ == "__main__":
    main()
