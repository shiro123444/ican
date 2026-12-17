#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""转向中位补偿与双侧机械包络的端到端单元测试（纯标准库，不依赖 ROS / PyYAML）。"""
import importlib.util
import json
import math
import os
import shutil
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "car"))
sys.path.insert(0, os.path.join(ROOT, "map_anno"))

import ackermann as A        # noqa: E402
import blackboxd as BB       # noqa: E402
import motion_math as MM     # noqa: E402
import nav_steer_comp as NSC  # noqa: E402
import preset_apply as P     # noqa: E402
import racecar_web as W      # noqa: E402
import replayd as RD         # noqa: E402
import servo_center as SC    # noqa: E402

PASS = 0
FAIL = 0


def ok(cond, msg):
    global PASS, FAIL
    if cond:
        PASS += 1
    else:
        FAIL += 1
        print("  FAIL:", msg)


class FakeTwist:
    def __init__(self):
        self.linear = type("V", (), {"x": 0.0, "y": 0.0, "z": 0.0})()
        self.angular = type("V", (), {"x": 0.0, "y": 0.0, "z": 0.0})()


class FakePub:
    def __init__(self):
        self.msgs = []
        self._lock = threading.Lock()

    def publish(self, m):
        with self._lock:
            self.msgs.append((float(m.linear.x), float(m.angular.z)))


class Msg:
    def __init__(self, lin, ang):
        self.linear = type("V", (), {"x": float(lin)})()
        self.angular = type("V", (), {"z": float(ang)})()


def http_req(port, path, method="GET"):
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", method=method)
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", "replace")
        try:
            data = json.loads(body)
        except Exception:
            data = {"raw": body}
        return exc.code, data


# ---------------------------------------------------------------------------
# 1. motion_math 中位补偿与机械包络
# ---------------------------------------------------------------------------
def test_motion_math_steer_center():
    print("\n[1] motion_math 转换、校验与包络")
    rt_ok = True
    for off in range(-MM.TRIM_MAX_PWM, MM.TRIM_MAX_PWM + 1):
        u0 = MM.NEUTRAL_SERVO_PWM + off
        deg = MM.pwm_to_trim_deg(u0)
        u1 = MM.trim_deg_to_pwm(deg)
        if u1 != u0:
            rt_ok = False
            break
    ok(rt_ok, "全部 [-166, +166] µs 往返整数 PWM 无损")

    ok(MM.trim_tier(0) == "normal" and MM.trim_tier(-50) == "normal", "≤50µs 为 normal")
    ok(MM.trim_tier(51) == "warn" and MM.trim_tier(-111) == "warn", "51..111µs 为 warn")
    ok(MM.trim_tier(112) == "extended" and MM.trim_tier(-166) == "extended", "112..166µs 为 extended")

    bad_updates = [
        {"pwm": 1333},
        {"pwm": 1667},
        {"offset_pwm": 167},
        {"offset_pwm": -167},
        {"deg": 15.05},
        {"deg": -15.05},
        {"deg": float("nan")},
        {"deg": float("inf")},
        {"pwm": True},
        {"pwm": "1500.5"},
        {"pwm": "abc"},
        {"pwm": 1520, "deg": 0.0},
        {"pwm": 1520, "offset_pwm": -10},
        {},
    ]
    for kw in bad_updates:
        threw = False
        try:
            MM.parse_steer_center_update(**kw)
        except ValueError:
            threw = True
        ok(threw, f"非法更新必须抛 ValueError: {kw}")

    bad_norm = False
    try:
        MM.normalize_steer_center({"neutral_servo_pwm": 1550, "offset_pwm": 10})
    except ValueError:
        bad_norm = True
    ok(bad_norm, "文件里 neutral_servo_pwm 与 offset_pwm 冲突应拒绝")

    tmp = tempfile.mkdtemp(prefix="test_sc_mm_")
    try:
        p = os.path.join(tmp, "steer_trim.json")
        with open(p, "w", encoding="utf-8") as f:
            json.dump({"deg": -4.5}, f)
        cfg, err = MM.load_steer_center(p)
        ok(err is None, "旧版只有 deg=-4.5 可正常迁移")
        ok(cfg["neutral_servo_pwm"] == 1550 and cfg["offset_pwm"] == 50, "旧 deg=-4.5 -> PWM 1550")
        ok(cfg["tier"] == "normal" and cfg["neutral_servo_pwm_type"] == "unknown", "旧档 tier/type 默认正确")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    # 双重机械硬限网格测试
    grid_ok = True
    for t in (-14.94, -10.0, -4.5, 0.0, 4.5, 10.0, 14.94):
        for lim in (5.0, 26.0, 36.0, 45.0):
            lo, hi = MM.steering_bounds(t, lim, lim)
            if not (54.0 - 1e-9 <= lo <= hi <= 126.0 + 1e-9):
                grid_ok = False
    ok(grid_ok, "全网格 steering_bounds 绝不越出 [54, 126]")

    lo_sm, hi_sm = MM.steering_bounds(14.94, 5.0, 5.0)
    ok(abs(lo_sm - 99.94) < 1e-6 and abs(hi_sm - 109.94) < 1e-6
       and abs((lo_sm + hi_sm) / 2.0 - (90.0 + 14.94)) < 1e-6,
       "5° 限幅叠加 +14.94° 保持正前中位中心")
    lo_cap, hi_cap = MM.steering_bounds(0.0, 45.0, 45.0)
    ok(lo_cap == 54.0 and hi_cap == 126.0, "45° 超限必须封顶到 36° ([54,126])")

    ok(MM.servo_pwm_caps(1334) == (400.0, 234.0), "1334 µs 单边上限 (400, 234)")
    ok(MM.servo_pwm_caps(1500) == (400.0, 400.0), "1500 µs 单边上限 (400, 400)")
    ok(MM.servo_pwm_caps(1666) == (234.0, 400.0), "1666 µs 单边上限 (234, 400)")


# ---------------------------------------------------------------------------
# 2. racecar_web HTTP：_gate() 零副作用、/api/trim、/api/steer/preview、/api/nav/goal
# ---------------------------------------------------------------------------
class _DummyReplay:
    is_daemon = False

    def __init__(self):
        self._running = False
        self.start_calls = 0

    def running(self):
        return self._running

    def start(self, *a, **kw):
        self.start_calls += 1
        return {"ok": True}

    def status(self, light=False):
        return {"running": self._running, "state": "running" if self._running else "idle", "reason": ""}

    def abort(self, *a, **kw):
        pass

    def force_stop(self, *a, **kw):
        pass

    def refresh(self, *a, **kw):
        pass


class _DummyRec:
    def __init__(self):
        self.running = False

    def status(self):
        return {"running": self.running}


def test_web_http_security_preview_trim_nav():
    print("\n[2] racecar_web HTTP _gate / trim / preview / nav_goal")
    tmp = tempfile.mkdtemp(prefix="test_sc_web_")
    orig_cfg = dict(W.CONFIG)
    orig_replay = W.REPLAY
    orig_rec = W.REC
    orig_race = dict(W.RACE)
    orig_loc = W.read_loc_status
    orig_save = MM.save_steer_center
    orig_remote = W.remote_allowed()
    orig_limits = (W.STEER_LIMITS["left"], W.STEER_LIMITS["right"], W.STEER_LIMITS["saved"])

    launch_dir = os.path.join(tmp, "src", "racecar", "launch")
    cfg_dir = os.path.join(tmp, "src", "racecar", "config")
    os.makedirs(launch_dir, exist_ok=True)
    os.makedirs(cfg_dir, exist_ok=True)
    launch_p = os.path.join(launch_dir, "Run_car.launch.py")
    launch_orig_txt = (
        "import os\n"
        "from ament_index_python.packages import get_package_share_directory\n"
        "def generate_launch_description():\n"
        "    racecar_dir = get_package_share_directory('racecar')\n"
        "    driver = Node(package='racecar_driver', executable='racecar_driver_node',\n"
        "                  name='racecar_driver',\n"
        "                  parameters=[{'navigation_steering_scale': 1300.0}])\n"
        "    return LaunchDescription([driver])\n"
    )
    with open(launch_p, "w", encoding="utf-8") as f:
        f.write(launch_orig_txt)
    with open(os.path.join(cfg_dir, "tuning.json"), "w", encoding="utf-8") as f:
        json.dump({"navigation_steering_scale": 280.0, "preset": "tuned"}, f)

    srv = None
    try:
        W.CONFIG["workspace"] = tmp
        with W.STEER_LIMITS["lock"]:
            W.STEER_LIMITS["left"] = 26.0
            W.STEER_LIMITS["right"] = 26.0
            W.STEER_LIMITS["saved"] = False

        bridge = W.RosBridge("/teleop_cmd_vel")
        bridge.available = True
        bridge.topic = "/teleop_cmd_vel"
        bridge.pub = FakePub()
        bridge.Twist = FakeTwist
        bridge.guard = False
        bridge.safety = True
        bridge._latched = True
        bridge._lin = 1500.0
        bridge._last_motor_move = 0.0
        bridge._move_start = 0.0

        nav_goals = []
        bridge.nav_ready = lambda: True
        bridge.lookup_2d = lambda a, b: (0.0, 0.0, 0.0)
        bridge.map_free_at = lambda x, y, slack=1: True
        bridge.send_nav_goal = lambda x, y, yaw: (nav_goals.append((x, y, yaw)) or (True, "ok"))

        W.read_loc_status = lambda: {
            "running": True, "waiting": False, "stale": False,
            "score": 0.01, "good": 0.99, "all": 0.05,
        }
        dummy_replay = _DummyReplay()
        dummy_rec = _DummyRec()
        W.REPLAY = dummy_replay
        W.REC = dummy_rec
        W.RACE["mode"] = ""
        W.RACE["running"] = False

        srv = ThreadingHTTPServer(("127.0.0.1", 0), W.make_handler(None, bridge))
        port = srv.server_address[1]
        th = threading.Thread(target=srv.serve_forever, daemon=True)
        th.start()

        # --- (a) P0 _gate() 零副作用测试 ---
        W.set_remote(False)
        for p in (
            "/api/teleop?lin=1540&ang=90",
            "/api/steer/preview?pwm=1560",
            "/api/nav/goal?x=1&y=0&yaw=0&safe=1",
            "/api/replay/start?name=foo",
            "/api/presets/fix_launch",
        ):
            code, _d = http_req(port, p, "POST")
            ok(code == 403, f"未授权本机请求 {p} 必须返回 403 (got {code})")
        ok(len(bridge.pub.msgs) == 0, "403 拒绝后未发布任何控制消息")
        ok(bridge._preview_until == 0.0, "403 拒绝后未开启预览")
        ok(len(nav_goals) == 0, "403 拒绝后未发导航目标")
        ok(dummy_replay.start_calls == 0, "403 拒绝后未启动回放")
        with open(launch_p, "r", encoding="utf-8") as f:
            ok(f.read() == launch_orig_txt, "403 拒绝后 Run_car.launch.py 未被改动")

        # --- (b) /api/trim 校验、持久化与落盘失败回滚 ---
        W.set_remote(True)
        for bad_q in (
            "deg=15.05",
            "pwm=1667",
            "pwm=1500.5",
            "pwm=1550&deg=0",
            "pwm=true",
        ):
            code, _d = http_req(port, "/api/trim?" + bad_q, "POST")
            ok(code == 400, f"/api/trim?{bad_q} 必须返回 400 (got {code})")

        code, d = http_req(port, "/api/trim?offset_pwm=56", "POST")
        ok(code == 200 and d.get("ok"), "offset_pwm=56 保存成功")
        ok(abs(d.get("steer_trim", 0) - (-5.04)) < 1e-6, "steer_trim == -5.04°")
        sc = d.get("steer_center") or {}
        ok(sc.get("neutral_servo_pwm") == 1556 and sc.get("tier") == "warn", "steer_center 快照正确")

        code_s, st = http_req(port, "/api/status", "GET")
        ok(code_s == 200 and (st.get("steer_center") or {}).get("neutral_servo_pwm") == 1556,
           "/api/status 包含 steer_center")

        def boom(*_a, **_kw):
            raise OSError("disk full")

        MM.save_steer_center = boom
        try:
            code_f, _df = http_req(port, "/api/trim?offset_pwm=10", "POST")
        finally:
            MM.save_steer_center = orig_save
        ok(code_f == 500, "落盘异常返回 500")
        ok(abs(bridge.steer_trim - (-5.04)) < 1e-6
           and bridge._steer_center["neutral_servo_pwm"] == 1556,
           "落盘失败不能污染内存 steer_trim")

        # --- (c) /api/steer/preview 隔离与 409 冲突保护 ---
        code, d = http_req(port, "/api/trim?offset_pwm=100", "POST")
        ok(code == 200 and abs(bridge.steer_trim - (-9.0)) < 1e-6, "设定 trim=-9° (PWM 1600)")
        bridge.pub.msgs.clear()
        bridge._latched = True
        code_p, dp = http_req(port, "/api/steer/preview?pwm=1500&sec=0.8", "POST")
        ok(code_p == 200 and dp.get("pwm") == 1500 and abs(dp.get("ang", 0) - 90.0) < 1e-6,
           "preview pwm=1500 返回 90.0°")
        bridge._tick()
        ok(len(bridge.pub.msgs) >= 1 and bridge.pub.msgs[-1] == (1500.0, 90.0),
           f"preview 下发无 trim 叠加的 (1500, 90.0)，实际 {bridge.pub.msgs[-1] if bridge.pub.msgs else None}")
        ok(bridge._latched is True, "preview 不清 _latched 安全锁")
        with open(os.path.join(tmp, "steer_trim.json"), "r", encoding="utf-8") as f:
            ok(json.load(f).get("neutral_servo_pwm") == 1600, "preview 不修改 steer_trim.json")
        code_st, _ = http_req(port, "/api/steer/preview/stop", "POST")
        ok(code_st == 200 and abs(bridge.pub.msgs[-1][1] - 81.0) < 1e-6, "preview/stop 回到 trimmed 中位 81°")

        # 409 状态拦截
        dummy_replay._running = True
        c409_1, _ = http_req(port, "/api/steer/preview?pwm=1500", "POST")
        dummy_replay._running = False
        ok(c409_1 == 409, "REPLAY 运行中预览返回 409")

        dummy_rec.running = True
        c409_2, _ = http_req(port, "/api/steer/preview?pwm=1500", "POST")
        dummy_rec.running = False
        ok(c409_2 == 409, "REC 运行中预览返回 409")

        W.RACE["running"] = True
        c409_3, _ = http_req(port, "/api/steer/preview?pwm=1500", "POST")
        W.RACE["running"] = False
        ok(c409_3 == 409, "RACE 运行中预览返回 409")

        bridge._brake_until = time.monotonic() + 1.0
        c409_4, _ = http_req(port, "/api/steer/preview?pwm=1500", "POST")
        bridge._brake_until = 0.0
        ok(c409_4 == 409, "刹车期间预览返回 409")

        bridge._lin = 1550.0
        c409_5, _ = http_req(port, "/api/steer/preview?pwm=1500", "POST")
        bridge._lin = 1500.0
        bridge._last_motor_move = 0.0
        ok(c409_5 == 409, "电机非中位预览返回 409")

        bridge._last_motor_move = time.monotonic()
        c409_6, _ = http_req(port, "/api/steer/preview?pwm=1500", "POST")
        bridge._last_motor_move = 0.0
        ok(c409_6 == 409, "刚停稳 0.5s 内预览返回 409")

        # --- (d) /api/nav/goal 安全守卫 ---
        bridge._driver_probe = {"ok": True, "navigation_steering_scale": 1300.0}
        cg_mm, dg_mm = http_req(port, "/api/nav/goal?x=1&y=0&yaw=0&safe=1", "POST")
        ok(cg_mm == 409 and "不一致" in dg_mm.get("msg", ""), "实时 probe scale=1300 vs 280 被拦截 409")

        bridge._driver_probe = {"ok": True, "navigation_steering_scale": 280.0}
        http_req(port, "/api/trim?offset_pwm=120", "POST")
        cg_ext, dg_ext = http_req(port, "/api/nav/goal?x=1&y=0&yaw=0&safe=1", "POST")
        ok(cg_ext == 409 and dg_ext.get("extended_trim") is True, "超对称区 >111µs 未确认拦 409")
        cg_ok, dg_ok = http_req(port, "/api/nav/goal?x=1&y=0&yaw=0&safe=1&confirm_extended=1", "POST")
        ok(cg_ok == 200 and dg_ok.get("ok") is True and len(nav_goals) == 1,
           "带 confirm_extended=1 后放行")

        # --- (e) /api/nav_steer_comp 防双重补偿 ---
        http_req(port, "/api/trim?offset_pwm=56", "POST")
        cnc_bad, _ = http_req(
            port, "/api/nav_steer_comp?enabled=1&left=306&right=215&left_max=400&right_max=300&center=15", "POST")
        ok(cnc_bad == 400, "neutral_pwm!=1500 时禁止非零 center_offset_pwm (400)")
        cnc_ok, _ = http_req(
            port, "/api/nav_steer_comp?enabled=1&left=306&right=215&left_max=400&right_max=300&center=0", "POST")
        ok(cnc_ok == 200, "center=0 时 /api/nav_steer_comp 允许保存 (200)")
    finally:
        if srv is not None:
            srv.shutdown()
            srv.server_close()
        W.CONFIG.clear()
        W.CONFIG.update(orig_cfg)
        W.REPLAY = orig_replay
        W.REC = orig_rec
        W.RACE.clear()
        W.RACE.update(orig_race)
        W.read_loc_status = orig_loc
        MM.save_steer_center = orig_save
        W.set_remote(orig_remote)
        with W.STEER_LIMITS["lock"]:
            W.STEER_LIMITS["left"], W.STEER_LIMITS["right"], W.STEER_LIMITS["saved"] = orig_limits
        shutil.rmtree(tmp, ignore_errors=True)


# ---------------------------------------------------------------------------
# 3. replayd：启动装载、config-before-quiet 与中心化接管判定
# ---------------------------------------------------------------------------
def test_replayd_steer_center():
    print("\n[3] replayd steer_trim 启动装载与接管判据")
    tmp = tempfile.mkdtemp(prefix="test_sc_rd_")
    try:
        with open(os.path.join(tmp, "steer_trim.json"), "w", encoding="utf-8") as f:
            json.dump({"neutral_servo_pwm": 1600, "deg": -9.0, "neutral_servo_pwm_type": "integer"}, f)
        with open(os.path.join(tmp, "steer_limits.json"), "w", encoding="utf-8") as f:
            json.dump({"left": 20.0, "right": 20.0}, f)

        b = RD.ReplayBridge("/teleop_cmd_vel", workspace=tmp)
        b.available = True
        b._pub = FakePub()
        b.Twist = FakeTwist
        b.subscribers = lambda: 1
        b.guard = False
        ok(abs(b.steer_trim - (-9.0)) < 1e-6 and b.steer_left == 20.0, "replayd 启动加载 trim=-9° 与 limits=20°")

        rec_dir = os.path.join(tmp, "recs")
        os.makedirs(rec_dir, exist_ok=True)
        with open(os.path.join(rec_dir, "t.json"), "w", encoding="utf-8") as f:
            json.dump({
                "version": 1, "name": "t", "created_at": "test",
                "blocks": [{"speed": 60, "steer": 0, "dur": 2.0, "gap": 0}],
                "raw": [],
            }, f)

        svc = RD.ReplayService(b, rec_dir)
        # 启动时已从 steer_trim.json 读到 -9°，所以遥控停机帧 81° 不会被当成手动指令
        b._on_teleop(Msg(1500.0, 81.0))
        ok(b.foreign_cmd_age() > 10.0, "steer_trim=-9° 时 81° 停机帧不算 foreign_cmd")

        takeovers = []
        b.on_foreign_command = lambda r: takeovers.append(r)

        b._scan_time = time.time()
        st = svc.start({"name": "t", "manual_quiet_sec": 0.35, "skip_preflight": True,
                        "config": {"steer": {"trim": -9.0, "left_limit": 22.0}}})
        try:
            ok(svc.replay.running() is True and b.steer_left == 22.0, "start() 先 apply_config 再开跑成功")
            time.sleep(0.03)
            b._on_teleop(Msg(1500.0, 81.0))   # 已对齐中位 90 + (-9) = 81° -> 不算接管
            ok(len(takeovers) == 0, "回放中收到已补偿中位 ang=81 不误触发接管")
            b._on_teleop(Msg(1500.0, 90.0))   # 偏离 81° 达 9° -> 算别人抢舵
            ok(len(takeovers) >= 1, "回放中收到未补偿 ang=90 正确触发接管")
        finally:
            svc.stop("test done")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ---------------------------------------------------------------------------
# 4. blackboxd：RosSampler 中位识别（不改原始 tel_ang）
# ---------------------------------------------------------------------------
def test_blackboxd_steer_center():
    print("\n[4] blackboxd RosSampler 中位识别")
    tmp = tempfile.mkdtemp(prefix="test_sc_bb_")
    try:
        with open(os.path.join(tmp, "steer_trim.json"), "w", encoding="utf-8") as f:
            json.dump({"neutral_servo_pwm": 1600, "deg": -9.0}, f)
        s = BB.RosSampler(workspace=tmp)
        now = time.time()
        s._console_t = 0.0
        s._tel = (1500.0, 81.0, now)
        v1 = s.values()
        ok(v1.get("source") == "none" and abs(v1.get("tel_ang", 0) - 81.0) < 1e-6,
           f"磁盘 trim=-9° 下 ang=81 识别为 none 且保留原值 81 (got {v1})")

        s._tel = (1500.0, 90.0, time.time())
        v2 = s.values()
        ok(v2.get("source") == "teleop", f"磁盘 trim=-9° 下 ang=90 识别为 teleop (got {v2.get('source')})")

        s._console_t = time.time()
        s._console = {"steer_trim": 4.5}
        s._tel = (1500.0, 94.5, time.time())
        v3 = s.values()
        ok(v3.get("source") == "none" and abs(v3.get("tel_ang", 0) - 94.5) < 1e-6,
           f"console trim=+4.5° 下 ang=94.5 识别为 none (got {v3})")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ---------------------------------------------------------------------------
# 5. nav_steer_comp：关闭补偿时双硬限仍兜底 & center_offset_pwm 自动归零
# ---------------------------------------------------------------------------
def test_nav_steer_comp_caps():
    print("\n[5] nav_steer_comp 双硬限与双重补偿防护")
    cfg = dict(NSC.DEFAULTS, enabled=False, center_offset_pwm=25.0, left_max_pwm=400.0, right_max_pwm=300.0)
    for sc in (280.0, 1300.0):
        z_hi = NSC.apply(2.0, sc, cfg, neutral_pwm=1600.0)
        z_lo = NSC.apply(-2.0, sc, cfg, neutral_pwm=1600.0)
        pwm_hi = 1600.0 + z_hi * sc
        pwm_lo = 1600.0 + z_lo * sc
        ok(pwm_hi <= 1900.0 + 1e-6, f"enabled=False scale={sc} u0=1600 正向封顶 1900 (got {pwm_hi})")
        ok(pwm_lo >= 1200.0 - 1e-6 and pwm_lo >= 1100.0 - 1e-6,
           f"enabled=False scale={sc} u0=1600 负向满足相对 400 / 绝对 1100 (got {pwm_lo})")

    cfg_on = dict(cfg, enabled=True)
    ok(NSC.apply(0.0, 280.0, cfg_on, neutral_pwm=1600.0) == 0.0,
       "neutral_pwm != 1500 时 center_offset_pwm=25 自动归零")


# ---------------------------------------------------------------------------
# 6. preset_apply（纯标准库，无 PyYAML）：src 优先与 neutral_servo_pwm 注入/类型检查
# ---------------------------------------------------------------------------
def test_preset_apply_stdlib():
    print("\n[6] preset_apply.fix_launch（纯标准库）")
    tmp = tempfile.mkdtemp(prefix="test_sc_pa_")
    try:
        src_launch_dir = os.path.join(tmp, "src", "racecar", "launch")
        src_cfg_dir = os.path.join(tmp, "src", "racecar", "config")
        inst_launch_dir = os.path.join(tmp, "install", "racecar", "share", "racecar", "launch")
        inst_share = os.path.join(tmp, "install", "racecar", "share", "racecar")
        inst_cfg_dir = os.path.join(inst_share, "config")
        cpp_dir = os.path.join(tmp, "src", "racecar_driver", "src")
        for d in (src_launch_dir, src_cfg_dir, inst_launch_dir, inst_cfg_dir, cpp_dir):
            os.makedirs(d, exist_ok=True)

        launchp = os.path.join(src_launch_dir, "Run_car.launch.py")
        P.write_text_atomic(launchp, (
            "import os\n"
            "from ament_index_python.packages import get_package_share_directory\n"
            "def generate_launch_description():\n"
            "    racecar_dir = get_package_share_directory('racecar')\n"
            "    driver = Node(package='racecar_driver', executable='racecar_driver_node',\n"
            "                  name='racecar_driver',\n"
            "                  parameters=[{'navigation_steering_scale': 1300.0}])\n"
            "    return LaunchDescription([driver])\n"
        ))
        tun_src = os.path.join(src_cfg_dir, "tuning.json")
        tun_inst = os.path.join(inst_cfg_dir, "tuning.json")
        P.write_text_atomic(tun_src, '{"navigation_steering_scale": 280.0}\n')
        P.write_text_atomic(tun_inst, '{"navigation_steering_scale": 900.0}\n')

        f1 = P.fix_launch(tmp)
        f2 = P.fix_launch(tmp)
        src = P.read_text(launchp)
        compile(src, launchp, "exec")
        ok(f1["changed"] is True and f2["changed"] is False, "fix_launch 首次改动且第二次幂等")
        ok("parameters=[_driver_params]" in src, "注入 _driver_params")

        block = src[src.index("    # ==== presets:tuning start"):
                    src.index("    return LaunchDescription(")]

        for label, probe_dir in (("src_launch", src_launch_dir), ("install_launch", inst_launch_dir)):
            pp = os.path.join(probe_dir, "_probe_block.py")
            P.write_text_atomic(pp, "import json\nimport os\n\n\ndef probe(racecar_dir):\n"
                                + block + "    return _steering_scale, _tuning_path, _driver_params\n")
            spec = importlib.util.spec_from_file_location("_pb_" + label, pp)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)

            s0, u0p, dp0 = mod.probe(inst_share)
            ok(os.path.realpath(u0p) == os.path.realpath(tun_src) and abs(s0 - 280.0) < 1e-9,
               f"{label}: 优先读 src/tuning.json (got {u0p}, {s0})")
            ok("neutral_servo_pwm" not in dp0, f"{label}: 默认无 trim 不注入 neutral_servo_pwm")

            trimp = os.path.join(tmp, "steer_trim.json")
            P.write_text_atomic(trimp, '{"neutral_servo_pwm": 1580, "neutral_servo_pwm_type": "unknown"}\n')
            _s1, _u1, dp1 = mod.probe(inst_share)
            ok("neutral_servo_pwm" not in dp1, f"{label}: unknown 类型不注入 neutral_servo_pwm")

            P.write_text_atomic(trimp, '{"neutral_servo_pwm": 1580, "neutral_servo_pwm_type": "integer"}\n')
            _s2, _u2, dp2 = mod.probe(inst_share)
            ok(dp2.get("neutral_servo_pwm") == 1580 and type(dp2.get("neutral_servo_pwm")) is int,
               f"{label}: integer 注入 int 1580")

            P.write_text_atomic(trimp, '{"neutral_servo_pwm": 1580, "neutral_servo_pwm_type": "double"}\n')
            _s3, _u3, dp3 = mod.probe(inst_share)
            ok(dp3.get("neutral_servo_pwm") == 1580.0 and isinstance(dp3.get("neutral_servo_pwm"), float),
               f"{label}: double 注入 float 1580.0")

            # unknown + mock cpp 回退识别
            cpp_p = os.path.join(cpp_dir, "racecar_driver_node.cpp")
            P.write_text_atomic(trimp, '{"neutral_servo_pwm": 1580, "neutral_servo_pwm_type": "unknown"}\n')
            P.write_text_atomic(cpp_p, 'node->declare_parameter<int>("neutral_servo_pwm", 1500);\n')
            _s4, _u4, dp4 = mod.probe(inst_share)
            ok(dp4.get("neutral_servo_pwm") == 1580 and type(dp4.get("neutral_servo_pwm")) is int,
               f"{label}: C++ declare_parameter<int> 自动识别为 integer")

            P.write_text_atomic(cpp_p, 'node->declare_parameter("neutral_servo_pwm", 1500.0f);\n')
            _s5, _u5, dp5 = mod.probe(inst_share)
            ok(dp5.get("neutral_servo_pwm") == 1580.0 and isinstance(dp5.get("neutral_servo_pwm"), float),
               f"{label}: C++ declare_parameter(..., 1500.0f) 自动识别为 double")
            os.remove(cpp_p)
            os.remove(trimp)
            os.remove(pp)

        cpp_p = os.path.join(cpp_dir, "racecar_driver_node.cpp")
        P.write_text_atomic(cpp_p, 'declare_parameter<int>("neutral_servo_pwm", 1500);\n'
                                   'declare_parameter<double>("neutral_servo_pwm", 1500.0);\n')
        ok(P.detect_cpp_neutral_type(cpp_p) == "unknown", "同时出现 int 与 double 声明时判 unknown")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ---------------------------------------------------------------------------
# 7. ackermann：非对称极限与曲率公式一致性
# ---------------------------------------------------------------------------
def test_ackermann_asymmetric():
    print("\n[7] ackermann 非对称限幅与曲率一致性")
    pos1, neg1 = A.asymmetric_steer_limits(0.8, neutral_servo_pwm=1600.0, driver_scale=500.0, steer_sign=1)
    ok(abs(pos1 - 0.6) < 1e-9 and abs(neg1 - 0.8) < 1e-9, f"sign=+1 非对称限幅 (0.6, 0.8), got {(pos1, neg1)}")

    pos_n, neg_n = A.asymmetric_steer_limits(0.8, neutral_servo_pwm=1600.0, driver_scale=500.0, steer_sign=-1)
    ok(abs(pos_n - 0.8) < 1e-9 and abs(neg_n - 0.6) < 1e-9, f"sign=-1 镜像对称 (0.8, 0.6), got {(pos_n, neg_n)}")

    rt = A.Route([(0.0, 0.0), (0.8, 0.0), (1.3, 0.8), (1.3, 1.8)])
    params = dict(A.PARAM_DEFAULTS, goal_tol_m=0.15, curvature_per_cmd=1.2, steer_sign=1,
                  steer_cmd_max=0.8, steer_cmd_max_pos=pos1, steer_cmd_max_neg=neg1,
                  steer_rate_max=20.0, max_curvature=2.0)
    out = A.follow_step(rt, 0.2, 0.0, -0.35, params=params, dt=0.05, prev_steer=0.0, v_actual=0.5)
    st = out["steer"]
    K_eff = params["curvature_per_cmd"] * params["steer_sign"]
    ok(-neg1 - 1e-9 <= st <= pos1 + 1e-9 and st > 0.5,
       f"follow_step 左转限幅不超过 +{pos1} (got {st})")
    ok(abs(out["kappa"] - K_eff * st) < 1e-9, "kappa == K_eff * sign * steer")

    rt_r = A.Route([(0.0, 0.0), (0.8, 0.0), (1.3, -0.8), (1.3, -1.8)])
    params_n = dict(params, steer_sign=-1, steer_cmd_max_pos=pos_n, steer_cmd_max_neg=neg_n)
    out_r = A.follow_step(rt_r, 0.2, 0.0, 0.35, params=params_n, dt=0.05, prev_steer=0.0, v_actual=0.5)
    ok(-neg_n - 1e-9 <= out_r["steer"] <= pos_n + 1e-9 and out_r["steer"] > 0.5,
       f"sign=-1 follow_step 右转尊重 +pos_n={pos_n} (got {out_r['steer']})")
    out_l_neg = A.follow_step(rt, 0.2, 0.0, -0.35, params=params_n, dt=0.05, prev_steer=0.0, v_actual=0.5)
    ok(-neg_n - 1e-9 <= out_l_neg["steer"] <= -0.5,
       f"sign=-1 follow_step 左转封顶到 -neg_n=-{neg_n} (got {out_l_neg['steer']})")


# ---------------------------------------------------------------------------
# 8. servo_center：sweep 参数校验
# ---------------------------------------------------------------------------
def test_servo_center_cli_helpers():
    print("\n[8] servo_center sweep 校验")
    pwms = SC.parse_sweep_spec("1460:1500:20", is_pwm=True)
    ok(pwms == [1460, 1480, 1500], f"--pwm sweep 结果 {pwms}")
    pwms_deg = SC.parse_sweep_spec("-1.8:1.8:1.8", is_pwm=False)
    ok(pwms_deg == [1520, 1500, 1480], f"--range sweep 结果 {pwms_deg}")
    for bad in ("1460:1660:0", "1460:1660:-20", "-2:2:0", "bad"):
        threw = False
        try:
            SC.parse_sweep_spec(bad, is_pwm=(bad.startswith("14")))
        except ValueError:
            threw = True
        ok(threw, f"非法 sweep {bad} 必须抛 ValueError")


def main():
    test_motion_math_steer_center()
    test_web_http_security_preview_trim_nav()
    test_replayd_steer_center()
    test_blackboxd_steer_center()
    test_nav_steer_comp_caps()
    test_preset_apply_stdlib()
    test_ackermann_asymmetric()
    test_servo_center_cli_helpers()
    print(f"\n结果：{PASS} 通过，{FAIL} 失败")
    sys.exit(0 if FAIL == 0 else 1)


if __name__ == "__main__":
    main()
