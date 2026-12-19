#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""车一上线就能跑的「快速试跑」编排（直发循迹，不用 Nav2）。

设计原则（和 2026-10-30 的计划一致）：
  * **不碰定位**：不上传本地 map_localizer.py，用车上 src/racecar/scripts/ 的版本
    （通过网页动作 POST /api/start/loc 启动）；
  * **不改控制代码**：只调用 run_task1.py 的 --follow / --stop；
  * 每一步都有判据，不过就停，不“再试一次看看”。

阶梯：
  0. 预检（只读）：车在不在、驱动/定位/预设状态
  1. 切 tuned（280）+ 重起底盘（驱动只在构造时读一次增益）
  2. 起定位（车上版本），等 score/good 达标
  3. 人工确认：激光压墙 / 1500 前轮正 / 增益 280
  4. 3 m 试跑（巡航 0.52）→ 判据全过
  5. 全程 31.7 m

用法:
    python quick_run.py                 # 完整阶梯（中间停两次等你回车）
    python quick_run.py --status        # 只看状态（只读）
    python quick_run.py --stop          # 急停
    python quick_run.py --dry           # 只打印会做什么，不连车
    python quick_run.py --selftest      # 离线测判据（不连车）
    python quick_run.py --install-follow  # 只同步循迹 4 文件到车上（不碰定位）
    python quick_run.py --prep-only     # 准备到「地图页可以发车」，不发速度

注意：--yes 会跳过所有回车确认（包括人工三项），只在无人值守时用。
"""
import argparse
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
RT = os.path.join(HERE, "run_task1.py")
DEFAULT_WEB_PORT = 8088

SCALE_TARGET = 280.0
# 2026-10-30 定位判据（commit 6dca0f0）：发车 score<=0.10、good>=50%、all<=0.45
LOC_SCORE_MAX = 0.10
LOC_GOOD_MIN = 0.50
LOC_ALL_MAX = 0.45
M3_OFF_MAX = 0.15
FULL_OFF_MAX = 0.30
FOLLOW_HZ_MIN = 10.0
IMU_JUMPS_MAX = 2
M3_TRAVEL = 3.0
LOC_WAIT_S = 90.0
CAR_WAIT_S = 120.0
M3_TIMEOUT_S = 90.0
FULL_TIMEOUT_S = 240.0
# 0.60 指令实测 ~1.2 m/s，刹停要 ~1.9 m；发车前必须留出这段
BRAKE_MARGIN_M = 2.0
FULL_START_CLEAR_M = 3.0

# 只同步「循迹」要用的文件；绝不包含 map_localizer.py / scan_match.py（定位正在修）
FOLLOW_FILES = (
    ("waypoint_follower.py", "waypoint_follower.py"),
    ("ackermann.py", "ackermann.py"),
    ("car_params.json", "car_params.json"),
)
ROUTE_LOCAL = os.path.join(HERE, "out", "test_map_run_smooth.csv")

YES = False


# --------------------------------------------------------------------------- 输出
def log(*a):
    print(*a, flush=True)


def hr(title=""):
    log("")
    log("=" * 68)
    if title:
        log(title)
        log("-" * 68)


def die(msg, code=1):
    log("")
    log("✘ " + msg)
    sys.exit(code)


def ask(msg, default_yes=False):
    if YES:
        log("  [--yes] 跳过确认：%s" % msg)
        return True
    tail = " [Y/n] " if default_yes else " [y/N] "
    try:
        s = input(msg + tail).strip().lower()
    except EOFError:
        return False
    if not s:
        return default_yes
    return s in ("y", "yes", "是")


def fmt(x, n=2):
    try:
        return ("%%.%df" % n) % float(x)
    except (TypeError, ValueError):
        return "-"


# --------------------------------------------------------------------------- HTTP
class Car:
    """车端 8088 的只读/动作接口（和网页用同一套）。"""

    def __init__(self, host, port=DEFAULT_WEB_PORT, timeout=20.0):
        self.host = host
        self.port = int(port)
        self.base = "http://%s:%d" % (host, int(port))
        self.timeout = timeout
        # 局域网直连：不要走系统代理
        self.opener = urllib.request.build_opener(
            urllib.request.ProxyHandler({}))

    def _req(self, path, method="GET", timeout=None, retries=3):
        url = self.base + path
        last = None
        for i in range(max(1, retries)):
            try:
                req = urllib.request.Request(url, method=method)
                with self.opener.open(req, timeout=timeout or self.timeout) as r:
                    raw = r.read()
                return json.loads(raw.decode("utf-8", "replace"))
            except urllib.error.HTTPError as exc:
                # 4xx/5xx 是接口问题，重试没用
                raise RuntimeError("%s %s 失败：HTTP %s" % (method, path, exc.code))
            except (urllib.error.URLError, OSError, ValueError) as exc:
                last = exc
                if i < retries - 1:
                    time.sleep(1.0 + i)
        raise RuntimeError("%s %s 失败：%s" % (method, path, last))

    def get(self, path, retries=3):
        return self._req(path, "GET", retries=retries)

    def post(self, path):
        return self._req(path, "POST")

    def ping(self):
        return self._req("/api/ping", "GET", timeout=6.0, retries=1)


_NAV_STATE_API = {"ok": True}


def nav_state(car):
    """优先用轻量接口；老版本 Web 没有就退回 /api/status（只探测一次）。"""
    if _NAV_STATE_API["ok"]:
        try:
            return car.get("/api/nav/state", retries=1)
        except RuntimeError as exc:
            if "HTTP 404" not in str(exc):
                raise
            _NAV_STATE_API["ok"] = False
            log("  （车端 Web 没有 /api/nav/state，退回 /api/status）")
    s = car.get("/api/status")
    loc = s.get("loc") or {}
    return {
        "ok": True,
        "ros": bool(s.get("teleop")),
        "car_running": bool(s.get("driver_ready")),
        "loc_running": bool(loc.get("running")),
        "driver_ready": bool(s.get("driver_ready")),
        "scan": int((s.get("sensors") or {}).get("scan", 0) or 0),
        "loc": loc,
        "nav_running": any(
            a.get("key") == "nav" and (a.get("running") or a.get("external"))
            for a in (s.get("actions") or [])),
        "_fallback": True,
    }


# --------------------------------------------------------------------------- 判据
def loc_ok(st):
    """定位是否可用于发车。返回 (ok, [问题])。"""
    bad = []
    if not st:
        return False, ["没有定位状态"]
    if st.get("stale", True):
        bad.append("定位状态不新鲜（节点没在写 /tmp/loc_status.json）")
    if st.get("waiting"):
        bad.append("还在等初始位姿（全图搜索未完成）")
    score = float(st.get("score") or 9.9)
    good = float(st.get("good") or 0.0)
    allv = float(st.get("all") or 0.0)
    if score > LOC_SCORE_MAX:
        bad.append("score %.3f > %.2f" % (score, LOC_SCORE_MAX))
    if good < LOC_GOOD_MIN:
        bad.append("good %.0f%% < %.0f%%" % (good * 100, LOC_GOOD_MIN * 100))
    if allv > LOC_ALL_MAX:
        bad.append("all %.2f > %.2f" % (allv, LOC_ALL_MAX))
    return (not bad), bad


def follow_ok(st, phase):
    """phase = '3m' / 'full'。返回 (ok, [问题], 汇总 dict)。"""
    bad = []
    st = st or {}
    done = bool(st.get("done") or st.get("state") in ("DONE", "STOP"))
    reason = str(st.get("reason") or "")
    hz = float(st.get("hz") or 0.0)
    imu = st.get("imu") or {}
    jumps = int(imu.get("jumps") or 0)
    off = float(st.get("off_max") if st.get("off_max") is not None
                else (st.get("off") or 9.9))

    if not done:
        bad.append("没结束（done=false）")
    if phase == "3m":
        if "限距" not in reason:
            bad.append("停车原因不是限距：%r" % reason)
    else:
        if not reason.startswith("到终点"):
            bad.append("没到终点：%r" % reason)
    if hz < FOLLOW_HZ_MIN:
        bad.append("发布频率 %.1f Hz < %.0f" % (hz, FOLLOW_HZ_MIN))
    if not imu.get("ready"):
        bad.append("IMU 没就绪")
    if jumps > IMU_JUMPS_MAX:
        bad.append("imu.jumps %d > %d" % (jumps, IMU_JUMPS_MAX))
    off_max = M3_OFF_MAX if phase == "3m" else FULL_OFF_MAX
    if off > off_max:
        bad.append("最大横向偏差 %.2f m > %.2f" % (off, off_max))

    summary = {
        "reason": reason, "hz": hz, "jumps": jumps,
        "off_max": off, "imu_ready": bool(imu.get("ready")),
        "s": st.get("s"), "total": st.get("total"),
        "front": st.get("front"), "v": st.get("v"),
    }
    return (not bad), bad, summary


# --------------------------------------------------------------------------- 状态
def show_status(car):
    st = nav_state(car)
    loc = st.get("loc") or {}
    try:
        pr = car.get("/api/presets")
    except RuntimeError:
        pr = {}
    log("  车在线        : 是")
    log("  底盘/驱动     : %s" % ("已就绪" if st.get("driver_ready") else "未就绪"))
    log("  /scan 发布者  : %s" % st.get("scan"))
    log("  定位进程      : %s" % ("在跑" if st.get("loc_running") else "没跑"))
    if loc:
        log("  定位质量      : score %s · good %s%% · all %s%s"
            % (fmt(loc.get("score"), 3), fmt(float(loc.get("good") or 0) * 100, 0),
               fmt(loc.get("all"), 3), "（不新鲜）" if loc.get("stale") else ""))
        if loc.get("msg"):
            log("  定位消息      : %s" % loc.get("msg"))
    log("  预设          : active=%s pending=%s"
        % (pr.get("active"), pr.get("pending")))
    tun = pr.get("tuning") or {}
    log("  tuning.json   : steering_scale=%s · scan_delay=%s · launch读tuning=%s"
        % (tun.get("navigation_steering_scale"), tun.get("scan_delay"),
           pr.get("launch_reads_tuning")))
    log("  Nav2          : %s" % ("在跑（试跑用不到，会挡底盘启动）"
                                  if st.get("nav_running") else "没跑"))
    return st, pr


def wait_until(fn, timeout, what, interval=1.0):
    t0 = time.time()
    last = None
    while time.time() - t0 < timeout:
        try:
            ok, info = fn()
        except RuntimeError as exc:
            ok, info = False, str(exc)
        last = info
        if ok:
            return True, info
        time.sleep(interval)
    return False, last


# --------------------------------------------------------------------------- 各阶段
def phase_clean(car):
    """开始前清场：停掉上一轮可能还在发 /car_cmd_vel 的东西。"""
    hr("0/4 清场（停上一轮的循迹 / nav / go / relay）")
    log("  只发零速 + 停进程，不会让车走；车保持静止即可。")
    do_stop(car, "开始前清场")
    time.sleep(1)


def phase_prep(car, cfg):
    hr("1/4 切 tuned（280）+ 重起底盘")
    st, pr = show_status(car)

    if not pr.get("launch_reads_tuning"):
        die("Run_car.launch.py 没读 tuning.json —— 切预设不会改驱动增益。\n"
            "  先在车端跑：python3 ~/racecar/preset_apply.py fix-launch\n"
            "  再重跑本脚本。")

    tun = pr.get("tuning") or {}
    scale = float(tun.get("navigation_steering_scale") or 0.0)
    need_apply = (pr.get("active") != "tuned") or abs(scale - SCALE_TARGET) > 0.5
    if need_apply:
        log("  当前 active=%s scale=%s → 需要切 tuned"
            % (pr.get("active"), scale))
        if not ask("现在切 tuned（280 / scan_delay 0.15）？", True):
            die("没切就发车，舵机增益可能是 1300。")
        r = car.post("/api/presets/apply?id=tuned")
        if not r.get("ok"):
            die("切预设失败：%s" % (r.get("msg") or r))
        log("  ✔ 已写 tuned（steering_scale=%s）" % r.get("steering_scale"))
    else:
        log("  ✔ 已经是 tuned / 280")

    if st.get("nav_running"):
        if not ask("Nav2 正在跑，试跑用不到，先停掉？", True):
            die("Nav2 和底盘会抢资源，先停。")
        car.post("/api/stop/nav")
        time.sleep(2)

    if st.get("loc_running"):
        log("  先停旧定位…")
        car.post("/api/stop/loc")
        time.sleep(1)

    need_restart = bool(st.get("car_running"))
    if need_restart and cfg is not None:
        # 驱动已经在 280 就不用重起，省 30-60 s；只有确认过才跳过
        ok, val = live_scale(cfg)
        if ok:
            log("  ✔ 驱动实时增益已经是 280，不重起底盘")
            need_restart = False
        else:
            log("  驱动实时增益不是 280（%s）→ 需要重起" % val)

    if need_restart:
        log("  底盘在跑：需要重起才能吃到新的 tuning.json")
        if not ask("重起底盘？前方留 2.5 m，手放急停。", True):
            die("不重起的话驱动还是旧增益。")
        car.post("/api/stop/car")
        time.sleep(3)

    log("")
    log("  ⚠ 接下来启动底盘，车可能会动一下（10-29 实测一次约 2.3 m）。")
    log("    前方清空、人站稳、物理急停在手。")
    if not ask("准备好了吗？", True):
        die("先清场。")

    if st.get("car_running") and not need_restart:
        log("  沿用正在跑的底盘（不重启）")
    else:
        r = car.post("/api/start/car")
        if not r.get("ok") and (r.get("conflict")
                                or "正在运行" in str(r.get("msg") or "")):
            log("  还有冲突，等 5 s 再试一次…（%s）" % (r.get("msg") or ""))
            time.sleep(5)
            r = car.post("/api/start/car")
        if not r.get("ok"):
            msg = r.get("msg") or str(r)
            if "正在运行" in msg or r.get("conflict"):
                die("启动底盘被拦：%s\n  先把冲突的动作停掉再重跑。" % msg)
            die("启动底盘失败：%s" % msg)

    def car_ready():
        st2 = nav_state(car)
        ok = bool(st2.get("driver_ready")) and int(st2.get("scan") or 0) > 0
        return ok, st2

    ok, info = wait_until(car_ready, CAR_WAIT_S, "底盘就绪", interval=2.0)
    if not ok:
        die("底盘/雷达 %ds 内没就绪：driver_ready=%s scan=%s\n"
            "  看车上 car.log；雷达卡死时先清孤儿节点。"
            % (CAR_WAIT_S, info.get("driver_ready"), info.get("scan")))
    log("  ✔ 底盘/雷达就绪（/scan 发布者 %s）" % info.get("scan"))

    if cfg is None:
        log("  ⚠ 没有 car.json，跳过实时增益核对；请在网页「设置·状态」看 280")
        return
    ok, out = live_scale(cfg)
    if not ok:
        die("实时增益核对失败：%s\n"
            "  在车端执行：ros2 param get /racecar_driver navigation_steering_scale\n"
            "  不是 280 就别发车。" % out)
    log("  ✔ 驱动实时增益 = %s" % out)


def live_scale(cfg):
    """SSH 读驱动的实时参数（tuning.json 只证明文件，不证明进程）。"""
    try:
        import serve as S
    except Exception as exc:  # noqa: BLE001
        return False, "导入 serve 失败：%s" % exc
    ws = (cfg or {}).get("remote_ws") or "/home/bianbu/racecar"
    cmd = ("cd %s && . /opt/ros/humble/setup.bash 2>/dev/null; "
           ". install/setup.bash 2>/dev/null; "
           "timeout 20 ros2 param get /racecar_driver navigation_steering_scale" % ws)
    try:
        rc, out = S.car_plink(cfg, cmd, timeout=55)
    except Exception as exc:  # noqa: BLE001
        return False, "SSH 失败：%s" % exc
    text = (out or "").strip()
    m = re.search(r"value is:\s*(-?\d+(?:\.\d+)?)", text)
    if rc != 0 or not m:
        return False, (text[-300:] or "rc=%s" % rc)
    val = float(m.group(1))
    if abs(val - SCALE_TARGET) > 0.5:
        return False, "= %g（应为 %g）" % (val, SCALE_TARGET)
    return True, "%g" % val


def phase_map(car):
    """地图页要 /map：确保 nav2_map_server（mapstatic）在跑。不参与控制。"""
    hr("加载地图给地图页（map_server）")
    try:
        m = car.get("/api/maps")
    except RuntimeError as exc:
        log("  ⚠ 读 /api/maps 失败：%s（地图页可能看不到底图）" % exc)
        return
    if m.get("mapstatic") and int(m.get("live") or 0) > 0:
        log("  ✔ 地图已在 /map（%s）" % (m.get("active") or "?"))
        return
    r = car.post("/api/start/mapstatic")
    if not r.get("ok"):
        log("  ⚠ 启动 mapstatic 失败：%s（循迹不受影响，但地图页没有底图）"
            % (r.get("msg") or r))
        return
    for _ in range(15):
        time.sleep(1.5)
        try:
            m = car.get("/api/maps")
        except RuntimeError:
            continue
        if m.get("mapstatic") and int(m.get("live") or 0) > 0:
            log("  ✔ 地图已发布：%s（%s）"
                % (m.get("active") or "?", "mapstatic"))
            return
    log("  ⚠ mapstatic 起了但 /map 还没数据；看车端 mapstatic 日志")


def phase_loc(car):
    hr("2/4 起定位（用车上版本，不上传本地文件）")
    r = car.post("/api/start/loc")
    if not r.get("ok"):
        msg = r.get("msg") or str(r)
        if "未知动作" in msg:
            die("车上 Web 没有 /api/start/loc。\n"
                "  用地图页「启动定位」手动起，或升级车端 Web 后重跑。")
        die("启动定位失败：%s" % msg)

    log("  等全图搜索收敛（最多 %ds）…" % int(LOC_WAIT_S))

    def good():
        st = nav_state(car)
        loc = st.get("loc") or {}
        ok, bad = loc_ok(loc)
        return ok, (loc, bad)

    ok, info = wait_until(good, LOC_WAIT_S, "定位收敛", interval=2.0)
    loc, bad = info if isinstance(info, tuple) else ({}, [str(info)])
    if ok:
        log("  ✔ 定位就绪：score %s · good %s%% · all %s · (%s)"
            % (fmt(loc.get("score"), 3), fmt(float(loc.get("good") or 0) * 100, 0),
               fmt(loc.get("all"), 3),
               "%.2f, %.2f, %.1f°" % (loc.get("x", 0), loc.get("y", 0),
                                       math.degrees(loc.get("yaw", 0) or 0))))
        return
    log("  ✘ 没达标：%s" % "；".join(bad))
    if loc.get("msg"):
        log("    定位消息：%s" % loc.get("msg"))
    log("  处理：地图页点车位 → 应用（重新定位），或点「全图重定位」。")
    while True:
        try:
            s = input("  处理完按回车重查（q 退出）: ").strip().lower()
        except EOFError:
            s = "q"
        if s == "q":
            die("定位不可用，先别发车。")
        st = nav_state(car)
        loc = st.get("loc") or {}
        ok, bad = loc_ok(loc)
        if ok:
            log("  ✔ 定位就绪")
            return
        log("  仍不达标：%s" % "；".join(bad))


def phase_manual(car):
    hr("3/4 人工确认（脚本不能替代）")
    st = nav_state(car)
    loc = st.get("loc") or {}
    log("  定位：score %s · good %s%% · all %s"
        % (fmt(loc.get("score"), 3), fmt(float(loc.get("good") or 0) * 100, 0),
           fmt(loc.get("all"), 3)))
    log("  增益：驱动应为 280（上一步已核对）")
    log("")
    log("  [ ] 地图页：红色激光点压在黑墙上，蓝色车头三角在路线上")
    log("  [ ] 遥控页按 C（或发 1500）：前轮基本正，左右各打 26° 基本对称")
    log("  [ ] 前方 3 m 清空，物理急停在手边")
    log("")
    if not ask("三项都确认了吗？", False):
        die("先处理再跑，别硬发。")


def run_follow(car, extra):
    """调 run_task1.py --follow（会把本地循迹文件传到 /tmp）。"""
    before = {}
    try:
        before = car.get("/api/follow/status") or {}
    except RuntimeError:
        pass
    prev_t = before.get("t")
    cmd = [sys.executable, "-u", RT, "--follow=" + extra]
    log("  $ python run_task1.py --follow=\"%s\"" % extra)
    rc = subprocess.call(cmd, cwd=HERE)
    if rc != 0:
        log("  ✘ run_task1 --follow 返回 %s（上传/启动失败）" % rc)
    return prev_t, rc


def watch_follow(car, prev_t, timeout, phase):
    """轮询 /api/follow/status，返回累计判据用的 dict。"""
    t0 = time.time()
    off_max = 0.0
    hz_min = 99.0
    jumps = 0
    last = {}
    last_print = 0.0
    off_bad = 0
    while time.time() - t0 < timeout:
        try:
            st = car.get("/api/follow/status") or {}
        except RuntimeError as exc:
            log("  … 读状态失败：%s" % exc)
            time.sleep(2)
            continue
        fresh = (st.get("t") != prev_t)
        if not fresh or (st.get("stale") and not st.get("done")):
            time.sleep(0.5)
            continue
        last = st
        off = float(st.get("off") or 0.0)
        off_max = max(off_max, off)
        hz = float(st.get("hz") or 0.0)
        if hz > 0:
            hz_min = min(hz_min, hz)
        jumps = max(jumps, int((st.get("imu") or {}).get("jumps") or 0))

        now = time.time()
        if now - last_print >= 2.0:
            last_print = now
            log("  %s  s %s/%s · off %.2f · v %s · hz %s · front %s"
                % ("3m  " if phase == "3m" else "全程",
                   fmt(st.get("s"), 1), fmt(st.get("total"), 1), off,
                   fmt(st.get("v"), 2), fmt(hz, 1), fmt(st.get("front"), 2)))

        if phase == "full" and off > 0.50:
            off_bad += 1
            if off_bad >= 2:
                log("  !! 横向偏差连续 >0.50 m，主动停车")
                do_stop(car, "全程横向偏差过大")
                last = dict(st)
                last.update({"done": True, "state": "STOP",
                             "reason": "主动停车（横向偏差连续 >0.50 m）",
                             "_stopped": True})
                break
        else:
            off_bad = 0

        if st.get("done") or st.get("state") in ("DONE", "STOP"):
            break
        time.sleep(0.6)

    st = dict(last)
    st["off_max"] = round(off_max, 3)
    if hz_min < 99.0:
        st["hz"] = min(float(st.get("hz") or 99.0), hz_min)
    st["imu"] = dict(st.get("imu") or {})
    st["imu"]["jumps"] = max(int(st["imu"].get("jumps") or 0), jumps)
    return st


def print_summary(summary):
    log("  停车原因 : %s" % (summary.get("reason") or "-"))
    log("  最大偏差 : %.2f m" % float(summary.get("off_max") or 0))
    log("  频率     : %.1f Hz" % float(summary.get("hz") or 0))
    log("  IMU      : ready=%s jumps=%s"
        % (summary.get("imu_ready"), summary.get("jumps")))
    log("  走完     : %s / %s m"
        % (fmt(summary.get("s"), 1), fmt(summary.get("total"), 1)))


def clearance_gate(car, vcruise, max_travel):
    """发车前用网页同一套 preflight 看前方净空。

    0.60 指令实测约 1.2 m/s，刹停要 ~1.9 m（2026-10-30 撞车实测），
    所以目标距离之外必须再留 BRAKE_MARGIN_M。
    """
    q = "/api/follow/preflight?vcruise=%.2f" % vcruise
    if max_travel:
        q += "&max_travel=%.1f" % max_travel
    try:
        p = car.get(q)
    except RuntimeError as exc:
        die("发车前预检失败：%s" % exc)
    info = p.get("preflight") or {}
    if not p.get("ok"):
        die("发车前预检不过：%s" % (p.get("msg") or p))
    front = info.get("front")
    need = (float(max_travel) + BRAKE_MARGIN_M) if max_travel else FULL_START_CLEAR_M
    if front is None:
        die("读不到前方净空（/scan），不发车。")
    if float(front) < need:
        die("前方净空 %.2f m < 需要 %.1f m"
            "（目标 %.1f m + 刹停余量 %.1f m）。\n"
            "  先把车挪到更长的直道/把挡板移开；0.60 指令实际约 1.2 m/s，"
            "刹停要 ~1.9 m。"
            % (float(front), need, float(max_travel or 0), BRAKE_MARGIN_M))
    log("  ✔ 净空 %.2f m ≥ 需要 %.1f m" % (float(front), need))


def phase_run(car, vcruise, max_travel, phase, timeout):
    label = "3 m" if phase == "3m" else "全程"
    clearance_gate(car, vcruise, max_travel)
    extra = "--vcruise %.2f" % vcruise
    if max_travel:
        extra += " --max-travel %.1f" % max_travel
    prev_t, rc = run_follow(car, extra)
    if rc != 0:
        do_stop(car, "%s 启动失败（run_task1 返回 %s）" % (label, rc))
        return None
    st = watch_follow(car, prev_t, timeout, phase)
    ok, bad, summary = follow_ok(st, phase)
    print_summary(summary)
    if not ok:
        if st.get("_stopped"):
            log("（已主动停车，不再重复急停）")
        else:
            do_stop(car, "%s 判据不过：%s" % (label, "；".join(bad)))
        log("")
        log("✘ %s 不通过：" % label)
        for b in bad:
            log("   - " + b)
        log("")
        log("  先别跑全程。可看：python run_task1.py --status")
        return None
    log("  ✔ %s 判据全过" % label)
    return summary


def do_stop(car, reason):
    log("")
    log("!! 急停：%s" % reason)
    try:
        subprocess.call([sys.executable, "-u", RT, "--stop"], cwd=HERE)
    except Exception as exc:  # noqa: BLE001
        log("  急停脚本失败：%s（请立刻按物理急停）" % exc)


# --------------------------------------------------------------------------- 主流程
def md5_file(path):
    h = hashlib.md5()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def install_follow(cfg):
    """只把循迹要用的 4 个文件同步到车端 scripts/，不碰定位。

    地图页「跑车」卡片跑的是车端脚本；CLI --follow 跑的是 /tmp 上传版。
    想在地图页发车，就要先把这 4 个文件换成当前版本。
    """
    hr("同步循迹文件到车上（不碰定位）")
    if cfg is None:
        die("没有 car.json，无法 SSH。")
    try:
        import serve as S
    except Exception as exc:  # noqa: BLE001
        die("导入 serve 失败：%s" % exc)
    ws = cfg.get("remote_ws") or "/home/bianbu/racecar"
    target = ws + "/src/racecar/scripts"
    names = [n for _, n in FOLLOW_FILES] + ["out_smooth.csv"]
    pairs = [(os.path.join(HERE, l), n) for l, n in FOLLOW_FILES]
    pairs.append((ROUTE_LOCAL, "out_smooth.csv"))
    for local, name in pairs:
        if not os.path.isfile(local):
            die("缺本地文件：%s" % local)

    ts = time.strftime("%Y%m%d_%H%M%S")
    cmd = ("cd %s && for f in %s; do [ -f \"$f\" ] && cp -f \"$f\" \"$f.bak_quickrun_%s\"; done; echo OK"
           % (target, " ".join(names), ts))
    rc, out = S.car_plink(cfg, cmd, timeout=60)
    if rc != 0 or "OK" not in (out or ""):
        die("车端备份失败：%s" % (out or "rc=%s" % rc))
    log("  已备份到 *.bak_quickrun_%s" % ts)

    for local, name in pairs:
        rc, out = S.car_pscp(cfg, local, "%s/%s" % (target, name), timeout=180)
        if rc != 0:
            die("上传 %s 失败：%s" % (name, (out or "").strip()[-200:]))
        log("  %-24s ✔" % name)

    rc, out = S.car_plink(
        cfg, "md5sum " + " ".join("%s/%s" % (target, n) for n in names), timeout=60)
    remote = {}
    for line in (out or "").splitlines():
        parts = line.split()
        if len(parts) >= 2:
            remote[os.path.basename(parts[-1])] = parts[0]
    bad = [n for local, n in pairs if remote.get(n) != md5_file(local)]
    if bad:
        die("md5 不一致：%s（别在地图页发车）" % "、".join(bad))
    log("  ✔ md5 全部一致；map_localizer.py / scan_match.py 未动")


def prep_only(car, cfg):
    """只做到「可以在地图页发车」为止，不发速度。"""
    hr("准备（不发速度）：清场 → 280 → 底盘 → 定位 → 人工确认")
    st = nav_state(car)
    if not st.get("ros"):
        die("车的 ROS 没起来（web 连不上 ROS）。先看车端 web.log / 重启控制台。")
    phase_clean(car)
    phase_prep(car, cfg)
    phase_map(car)
    phase_loc(car)
    phase_manual(car)

    try:
        p = car.get("/api/follow/preflight?vcruise=0.60&max_travel=1.0")
        info = p.get("preflight") or {}
        front = info.get("front")
        if front is not None:
            log("")
            log("  当前前方净空：%.2f m" % float(front))
            log("  跑 1 m 至少 3.0 m；跑 3 m 至少 5.0 m（0.60 实测 ~1.2 m/s，刹停 ~1.9 m）")
            if float(front) < 3.0:
                log("  ⚠ 不够：先在页面把挡板移开/把车挪到更长的直道，不要发车")
    except RuntimeError:
        pass

    hr("准备完成：去地图页发车")
    log("  打开 http://%s:%d → 地图页 →「跑车（循迹，不用 nav2）」"
        % (car.host, car.port))
    log("  1. 航点表选 out_smooth.csv")
    log("  2. 巡航速度填 0.52")
    log("  3. 本次走多远填 3 → 发车")
    log("     看卡片里的「横向偏差 ≤0.15」「状态：已停：到了限距」")
    log("  4. 3 m 过了再发一次，本次走多远留空 = 全程")
    log("")
    log("  停车：卡片上的「停车」（会 pkill 所有 follower，CLI 起的也能停）")
    log("  实时：卡片 600 ms 刷新；地图 1 Hz 刷新绿线/车头/激光")


def run_all(car, cfg, vcruise, skip_3m):
    hr("快速试跑 · 直发循迹（不用 Nav2）")
    log("  路线：test_map_run_smooth.csv · 31.7 m · 巡航指令 %.2f" % vcruise)
    log("  定位：车上 src/racecar/scripts/map_localizer.py（不上传本地版本）")
    log("  预计：3 m 约 10 s；全程约 40 s")

    st = nav_state(car)
    if not st.get("ros"):
        die("车的 ROS 没起来（web 连不上 ROS）。先看车端 web.log / 重启控制台。")

    phase_clean(car)
    phase_prep(car, cfg)
    phase_map(car)
    phase_loc(car)
    phase_manual(car)

    hr("4/4 试跑")
    if skip_3m:
        log("  --skip-3m：不做 3 m，直接问全程（不推荐）")
    else:
        s3 = phase_run(car, vcruise, M3_TRAVEL, "3m", M3_TIMEOUT_S)
        if s3 is None:
            die("3 m 没过，停止。")

    if not ask("要继续跑全程 31.7 m 吗？（手放急停）", False):
        do_stop(car, "人工选择不跑全程")
        return

    sf = phase_run(car, vcruise, 0, "full", FULL_TIMEOUT_S)
    if sf is None:
        die("全程没跑完，看上面的判据。")

    hr("完成")
    log("  ✔ 全程跑完")
    print_summary(sf)
    log("")
    log("  取轨迹：python run_task1.py --pull")


def dry_run(car, cfg, vcruise, skip_3m):
    hr("--dry：只打印，不连车、不发指令")
    log("  1. GET  /api/ping、/api/nav/state、/api/presets")
    log("  2. POST /api/presets/apply?id=tuned")
    log("  3. POST /api/stop/loc、/api/stop/car、/api/stop/nav（按实际状态）")
    log("  4. POST /api/start/car；轮询 driver_ready + scan>0")
    log("  5. SSH  ros2 param get /racecar_driver navigation_steering_scale  （必须 280）")
    log("  6. POST /api/start/loc；轮询 score<=%.2f、good>=%.0f%%"
        % (LOC_SCORE_MAX, LOC_GOOD_MIN * 100))
    log("  7. 人工确认：激光压墙 / 1500 前轮正 / 前方清空")
    log("  8. run_task1.py --follow=\"--vcruise %.2f --max-travel %.1f\""
        % (vcruise, M3_TRAVEL))
    log("    判据：done、原因含「限距」、hz>=%.0f、IMU ready、jumps<=%d、off<=%.2f"
        % (FOLLOW_HZ_MIN, IMU_JUMPS_MAX, M3_OFF_MAX))
    if skip_3m:
        log("  9. （--skip-3m）直接全程")
    else:
        log("  9. 回车 → run_task1.py --follow=\"--vcruise %.2f\"" % vcruise)
    log("    判据：到终点、off<=%.2f，运行中 off>0.50 连续两次主动停"
        % FULL_OFF_MAX)
    log("  失败/Ctrl+C → run_task1.py --stop")
    log("")
    log("  另有：--install-follow 只同步循迹 4 文件到车端（不碰定位）")
    log("        --prep-only      准备到「地图页可发车」，不发速度")
    log("")
    log("  car.json host = %s" % ((cfg or {}).get("host") or "(未配置)"))
    log("  Web          = http://%s:%d"
        % ((cfg or {}).get("host") or "?", DEFAULT_WEB_PORT))


def selftest():
    hr("--selftest：判据离线自测")
    cases = []

    def add(name, cond):
        cases.append((name, bool(cond)))

    ok, bad = loc_ok({"waiting": False, "stale": False,
                      "score": 0.03, "good": 0.76})
    add("定位正常通过", ok and not bad)
    ok, bad = loc_ok({"waiting": False, "stale": False,
                      "score": 0.20, "good": 0.30, "all": 0.60})
    add("定位差被拦", (not ok) and len(bad) == 3)
    ok, bad = loc_ok({"waiting": True, "stale": False,
                      "score": 9.9, "good": 0.0})
    add("等位姿被拦", not ok)

    good3 = {"done": True, "state": "STOP", "reason": "到了限距 3.00 m",
             "hz": 20.4, "off_max": 0.08, "off": 0.08,
             "imu": {"ready": True, "jumps": 0}}
    ok, bad, _ = follow_ok(good3, "3m")
    add("3m 正常通过", ok)
    bad3 = dict(good3, reason="正前方 0.40 m 一直有东西")
    ok, bad, _ = follow_ok(bad3, "3m")
    add("3m 早停被拦", (not ok) and any("限距" in b for b in bad))
    fast = dict(good3, hz=6.0)
    ok, bad, _ = follow_ok(fast, "3m")
    add("3m 低频被拦", (not ok) and any("频率" in b for b in bad))
    far = dict(good3, off_max=0.22)
    ok, bad, _ = follow_ok(far, "3m")
    add("3m 偏差大被拦", (not ok) and any("横向偏差" in b for b in bad))

    goodf = {"done": True, "state": "DONE", "reason": "到终点（31.73/31.73 m）",
             "hz": 20.1, "off_max": 0.12, "imu": {"ready": True, "jumps": 1}}
    ok, bad, _ = follow_ok(goodf, "full")
    add("全程正常通过", ok)
    wrong = dict(goodf, reason="到了限距 3.00 m")
    ok, bad, _ = follow_ok(wrong, "full")
    add("全程没到终点被拦", (not ok) and any("终点" in b for b in bad))

    n = 0
    for name, cond in cases:
        log("  %s %s" % ("✔" if cond else "✘", name))
        if cond:
            n += 1
    log("")
    if n != len(cases):
        die("自测 %d/%d 通过" % (n, len(cases)))
    log("  自测 %d/%d 通过" % (n, len(cases)))


def main():
    global YES
    ap = argparse.ArgumentParser(
        description="车一上线就能跑的快速试跑（直发循迹；不碰定位）")
    ap.add_argument("--host", default="", help="车端 IP（默认读 car.json）")
    ap.add_argument("--web-port", type=int, default=DEFAULT_WEB_PORT)
    ap.add_argument("--vcruise", type=float, default=0.52,
                    help="巡航指令，默认 0.52（低于 0.45 车推不动）")
    ap.add_argument("--skip-3m", action="store_true",
                    help="跳过 3 m 直接全程（不推荐）")
    ap.add_argument("--status", action="store_true", help="只看状态，只读")
    ap.add_argument("--stop", action="store_true", help="急停")
    ap.add_argument("--dry", action="store_true", help="只打印，不连车")
    ap.add_argument("--selftest", action="store_true", help="离线测判据")
    ap.add_argument("--install-follow", action="store_true",
                    help="只把循迹 4 个文件同步到车端（不碰定位）")
    ap.add_argument("--prep-only", action="store_true",
                    help="准备到「地图页可以发车」为止，不发速度")
    ap.add_argument("--yes", action="store_true", help="跳过所有回车确认")
    a = ap.parse_args()

    YES = bool(a.yes)

    if a.selftest:
        selftest()
        return

    cfg = None
    try:
        import serve as S
    except Exception as exc:  # noqa: BLE001
        if a.dry:
            cfg = None
        else:
            die("导入 map_anno/serve.py 失败：%s" % exc)
    else:
        cfg = S.car_cfg()

    host = a.host or (cfg or {}).get("host")
    if not host:
        if a.dry:
            dry_run(None, None, a.vcruise, a.skip_3m)
            return
        die("没有车端地址：复制 map_anno/car.example.json 为 map_anno/car.json，"
            "或用 --host 指定。")

    car = Car(host, a.web_port)
    log("车端 Web：%s" % car.base)

    if a.dry:
        dry_run(car, cfg, a.vcruise, a.skip_3m)
        return

    if a.install_follow:
        install_follow(cfg)
        if not a.prep_only:
            return

    try:
        car.ping()
    except RuntimeError as exc:
        die("连不上车端 Web（%s）。\n"
            "  1) 车在不在线、8088 通不通\n"
            "  2) 车端 web 没起：cd ~/racecar && bash web_start.sh\n"
            "  原始错误：%s" % (car.base, exc))

    if a.stop:
        do_stop(car, "手动 --stop")
        return
    if a.status:
        hr("车端状态（只读）")
        show_status(car)
        return
    if a.prep_only:
        prep_only(car, cfg)
        return

    if a.vcruise < 0.45:
        die("--vcruise %.2f 低于 0.45，底盘起步不可靠（0.52 靠起步补偿）。"
            % a.vcruise)

    try:
        run_all(car, cfg, a.vcruise, a.skip_3m)
    except KeyboardInterrupt:
        do_stop(car, "Ctrl+C")
        log("已停。")
        sys.exit(130)
    except SystemExit:
        raise
    except Exception as exc:  # noqa: BLE001
        do_stop(car, "异常：%s" % exc)
        log("")
        log("✘ 出错：%s" % exc)
        sys.exit(1)


if __name__ == "__main__":
    main()
