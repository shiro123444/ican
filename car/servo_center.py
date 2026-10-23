#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""静态找舵机中位 —— 只动舵机，电机永远在中位，**车原地一步都不会动**。

为什么要有这个：2026-10-15 用「跑起来量偏航」的标定，车跑出去 1~4 米、撞墙两次。
改弯道前轮角不用让车跑 —— 让前轮摆到"正对车头"就行，那一步是纯静态的、零风险。

它做的事：把「直行微调」从 -A° 慢慢扫到 +A°，每个值停一会；你**站在车前看两个前轮**，
哪个值下两个前轮最"正"（跟车体平行、左右对称），记下那个值。
退出时自动把微调还原并停车。

用法：
  python3 servo_center.py                    # -4° → +4°，每 1° 停 1.4 秒
  python3 servo_center.py --range -2:2:0.5   # 细看 ±2°，步长 0.5°
  python3 servo_center.py --hold 2.0         # 每一步多看一会

看什么：车头朝你/背你都行，看**两个前轮的轮平面是不是跟车身平行**。
        别只看一个轮 —— 要看左右对称。
记下之后：
  · 遥控页滑条填那个值（或 curl -X POST '.../api/trim?deg=<值>'）
  · 比赛导航（Nav2/go.py）走的是驱动参数，我帮你把 neutral_servo_pwm 设成
    1500 - 11.111×微调，这样两边一致。
"""
import argparse
import atexit
import json
import signal
import sys
import time
import urllib.request

W = "http://127.0.0.1:8088"
STOP = {"stop": False}


def _on_term(signum, frame):  # noqa: ARG001
    STOP["stop"] = True


for _s in ("SIGTERM", "SIGINT", "SIGHUP"):
    try:
        signal.signal(getattr(signal, _s), _on_term)
    except Exception:  # noqa: BLE001
        pass


def api(path, method="GET", timeout=6):
    try:
        req = urllib.request.Request(W + path, method=method)
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())
    except Exception:  # noqa: BLE001
        return {}


def _restore():
    api("/api/teleop/stop", "POST")


atexit.register(_restore)


def pwm_of(trim_deg):
    """遥控页的 ang = 90 + 微调，驱动再换算成舵机 PWM：2500 - ang*2000/180。"""
    return 1500.0 - trim_deg * 2000.0 / 180.0


def hold_steer(trim_deg, sec):
    """只发舵机角度，电机固定 1500（中位）。绝不发非中位电机值。"""
    ang = 90.0 + trim_deg
    t0 = time.time()
    while time.time() - t0 < sec and not STOP["stop"]:
        api(f"/api/teleop?lin=1500&ang={ang:.2f}", "POST")
        time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--range", default="-4:4:1.0",
                    help="起:止:步长（度），默认 -4:4:1.0")
    ap.add_argument("--hold", type=float, default=1.2, help="每个角度停几秒（≤1.4）")
    ap.add_argument("--gap", type=float, default=0.35, help="两个角度之间回正几秒")
    ap.add_argument("--rounds", type=int, default=2, help="来回扫几轮（方便你确认）")
    a = ap.parse_args()
    try:
        lo, hi, step = (float(x) for x in a.range.split(":"))
    except ValueError:
        print("--range 格式应为 起:止:步长，例如 -2:2:0.5")
        return
    if a.hold > 1.4:
        print("--hold 必须 ≤1.4 秒（安全锁 1.5 秒上限，超了会锁存）")
        return

    st = api("/api/status")
    if not st.get("driver_ready"):
        print("底盘驱动没在跑（driver_ready=false），先启动 car.sh")
        return
    cur = st.get("steer_trim", 0.0)

    print("=" * 62)
    print("静态找舵机中位（只动舵机，电机锁死在中位 —— 车不会动）")
    print("=" * 62)
    print(f"当前直行微调 {cur}° → 现在前轮指向就是这个值对应的位置")
    print("扫完之后，告诉我哪个值下两个前轮最正（和车身平行）。")
    print("随时 Ctrl-C 停止。\n")

    vals = []
    v = lo
    while v <= hi + 1e-9:
        vals.append(round(v, 2))
        v += step
    if not vals:
        print("范围为空")
        return

    print(f"从 {lo:+.1f}° 扫到 {hi:+.1f}°，步长 {step}°，共 {len(vals)} 个，"
          f"扫 {a.rounds} 轮。")
    print("【怎么配合我】每一轮都从最左开始往右扫，编号从 1 开始；")
    print("  你数「这一轮第几个」的时候前轮最正（左右对称、跟车身平行），")
    print("  把那个数字告诉我（例如「第 6 个」）。说错也没事，我这边有记录。\n")

    for rnd in range(1, a.rounds + 1):
        print(f"===== 第 {rnd} 轮：从 {lo:+.1f}° 往 {hi:+.1f}° =====")
        for i, t in enumerate(vals, 1):
            if STOP["stop"]:
                break
            hold_steer(t, a.hold)
            api("/api/teleop?lin=1500&ang=90", "POST")   # 回正（同时清安全锁计数）
            print(f"  第 {i:>2} 个 → 微调 {t:+5.2f}°  (舵机 PWM {pwm_of(t):.0f})")
            t0 = time.time()
            while time.time() - t0 < a.gap and not STOP["stop"]:
                time.sleep(0.05)
        if STOP["stop"]:
            break
        print("  —— 回到最左 ——")
        time.sleep(0.8)

    _restore()
    print()
    print("=" * 62)
    print("对照表（每轮的「第几个」 → 微调值，每轮都一样）")
    print("=" * 62)
    print("  " + "  ".join(f"{i}:{t:+g}" for i, t in enumerate(vals, 1)))
    print()
    print("报给我「第几个」，我换算成微调值写进去。")
    print("比赛导航那边我会同步设 neutral_servo_pwm = 1500 - 11.111×微调。")


try:
    main()
except KeyboardInterrupt:
    _restore()
    print("\n已中断，已停车。")
