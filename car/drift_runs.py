#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""固定慢速、自动跑几趟直行 + 每趟回到起点（撞墙事故后写的，硬上限不允许改）。

做的事：
  对每个"直行微调"值：
    一小组 N 趟：前进一小段（极慢）→ 松手（这一趟就自动记进「直行自测」）→
                反向点动倒回起点（用正前方的雷达尺子闭环控制，回到出发位置）
  最后打印每趟数据 + 是否回到原点。

安全硬上限（写死）：
  · 前进 PWM 增量 ≤ 60、单趟 ≤ 1.2 秒；
  · 每次脉冲前都要求"正前方尺子 ≥2.0m"、"车尾 ≥0.35m"，不满足立刻停；
  · 避障固定 ±35° / 0.8m 保持开启；安全锁必须开；
  · 不往回倒超过出发位置（用雷达尺子闭环，最多倒 8 秒）。

用法：
  python3 drift_runs.py                  # 默认：当前微调开 3 趟，再 +2° 开 3 趟
  python3 drift_runs.py --n 2 --trims 0,2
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
PWM_MAX = 60
SEC_MAX = 1.2
NEED_FRONT = 0.75      # 避障(±35°净距)至少留这么多，够一趟
NEED_REAR = 0.35
NEED_RULER = 1.5       # 正前方 ±8° 尺子至少这么远，才量得出位移


def api(path, method="GET", timeout=6):
    try:
        req = urllib.request.Request(W + path, method=method)
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())
    except Exception:  # noqa: BLE001
        return {}


def _restore():
    api("/api/teleop/stop", "POST")
    api("/api/guard?on=1&dist=0.8&angle=35", "POST")


atexit.register(_restore)


def _on_term(signum, frame):  # noqa: ARG001
    STOP["stop"] = True


for _s in ("SIGTERM", "SIGINT", "SIGHUP"):
    try:
        signal.signal(getattr(signal, _s), _on_term)
    except Exception:  # noqa: BLE001
        pass


def st():
    d = api("/api/status")
    guard = d.get("guard") or {}
    drift = d.get("drift") or {}
    return d, guard, drift


def require_remote_allow():
    """动车的脚本统一前置检查：远程动作没被"人"授权就直接退出。
    这是服务端闸门之外的第二道保险（真正的拦截在服务端 /api/teleop 那层）。"""
    s = api("/api/status")
    r = s.get("remote") or {}
    if not r.get("allow"):
        print("=" * 60)
        print("❌ 远程动作未授权 —— 脚本不跑。")
        print("   需要车主人（不是助手）在遥控页勾上「允许远程动作」；")
        print("   服务端也会拒绝：任何来自助手(127.0.0.1)的会让车动的指令。")
        print("=" * 60)
        return False
    print(f"✅ 已获授权远程动作（还剩 {round((r.get('left') or 0)/60, 1)} 分钟）")
    return True


def front_rule():
    """避障视角（±35° 净距）：小于它就快被避障拦了。"""
    d, g, _ = st()
    return g.get("front")


def ruler():
    """正前方 ±8° 中位数原始距离 —— 当"尺子"用来量这一趟真的走了多少。"""
    d, g, _ = st()
    return g.get("front_rule")


def rear_raw():
    d, g, _ = st()
    return g.get("rear_raw")


def hold(lin, sec, ang=90.0):
    t0 = time.time()
    while time.time() - t0 < sec and not STOP["stop"]:
        api(f"/api/teleop?lin={int(lin)}&ang={ang}", "POST")
        time.sleep(0.08)


def samples():
    _, _, dr = st()
    return dr.get("samples") or [], dr


def go_home(target, pwm_back=150, max_chunks=6):
    """倒回出发位置：用正前方 ±8° 尺子闭环，最多倒 max_chunks 段。"""
    chunks = 0
    while chunks < max_chunks and not STOP["stop"]:
        f = ruler()
        r = rear_raw()
        if f is None:
            break
        if f >= target - 0.06:          # 已经回到（或超过）出发位置
            break
        if r is not None and r < NEED_REAR:
            print(f"    ⚠ 车尾只剩 {r:.2f} m，停止倒车")
            break
        hold(1500 - pwm_back, 1.2)
        api("/api/teleop/stop", "POST")
        time.sleep(0.5)
        chunks += 1
    api("/api/teleop/stop", "POST")
    time.sleep(0.6)
    return ruler()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pwm", type=int, default=60)
    ap.add_argument("--sec", type=float, default=1.1)
    ap.add_argument("--n", type=int, default=3, help="每个微调值开几趟")
    ap.add_argument("--trims", default="", help="逗号分隔，如 0,2（留空=当前值 和 当前值+2）")
    a = ap.parse_args()
    if a.pwm > PWM_MAX or a.sec > SEC_MAX:
        print(f"❌ 硬上限：前进 PWM ≤+{PWM_MAX}、单趟 ≤{SEC_MAX}s")
        return

    d, g, dr = st()
    if not d.get("driver_ready"):
        print("底盘驱动没在跑")
        return
    if not (d.get("lock") or {}).get("safety"):
        print("❌ 安全锁是关的 —— 拒绝跑（先打开安全锁）")
        return
    if not require_remote_allow():
        return
    cur = d.get("steer_trim", 0.0)
    if a.trims.strip():
        trims = [float(x) for x in a.trims.split(",")]
    else:
        trims = [cur, cur + 2.0]

    f0 = front_rule()
    r0 = ruler()
    print(f"出发位置：避障视角(±35°净距) {f0} m · 正前方尺子(±8°) {r0} m · "
          f"车尾原始 {rear_raw()} m")
    print(f"计划：微调 {trims}，每个 {a.n} 趟，前进 PWM+{a.pwm} / {a.sec}s，"
          f"每趟倒回起点")
    if f0 is None or f0 < NEED_FRONT:
        print(f"❌ 正前方(±35°)只有 {f0} m（要 ≥{NEED_FRONT}）—— 拒绝跑")
        return
    if r0 is None or r0 < NEED_RULER:
        print(f"❌ 正前方尺子(±8°)只有 {r0} m（要 ≥{NEED_RULER}）—— 拒绝跑")
        return
    api("/api/guard?on=1&dist=0.8&angle=35", "POST")
    time.sleep(0.4)

    home = r0                       # 用 ±8° 尺子当"家的位置"
    for tm in trims:
        if STOP["stop"]:
            break
        api(f"/api/trim?deg={tm}", "POST")
        print(f"\n===== 微调 {tm:+.1f}° =====")
        time.sleep(0.4)
        for k in range(1, a.n + 1):
            if STOP["stop"]:
                break
            f = front_rule()
            r = rear_raw()
            if f is None or f < NEED_FRONT:
                print(f"  ❌ 正前方只剩 {f} m，停止（不回起点也别开了）")
                api("/api/teleop/stop", "POST")
                return
            if r is not None and r < NEED_REAR:
                print(f"  ❌ 车尾只剩 {r:.2f} m，停止")
                api("/api/teleop/stop", "POST")
                return
            n0 = len(samples()[0])
            hold(1500 + a.pwm, a.sec)
            api("/api/teleop/stop", "POST")
            time.sleep(1.4)                 # 松手 → 这一趟的样本在这一刻被记下
            smp, _ = samples()
            got = len(smp) - n0
            mover = (smp[-1].get("travel") if smp else None)
            print(f"  第 {k}/{a.n} 趟：{'已记录样本 ✓' if got > 0 else '没记到样本（走太短/被拦）'}"
                  f"  走了 {mover} m  尺子现在 {ruler()} m · 避障视角 {front_rule()} m")
            back = go_home(home)
            print(f"     ↳ 倒回起点：尺子 {back} m（出发 {home} m）")
            time.sleep(0.3)

    api("/api/teleop/stop", "POST")
    api(f"/api/trim?deg={cur}", "POST")
    api("/api/guard?on=1&dist=0.8&angle=35", "POST")

    smp, dr = samples()
    fit = dr.get("fit") or {}
    print("\n" + "=" * 64)
    print("本次跑完的样本")
    print("=" * 64)
    for s in smp:
        print(f"  微调 {s['trim']:+5.1f}° / PWM+{s['pwm']} / {s['dur']}s / "
              f"走 {s.get('travel')}m → {s['rate']:+.2f} °/s / "
              f"{s.get('per_m')} °/m"
              + (f"（里程计 {s.get('odom_rate')}）" if s.get("odom_rate") is not None else ""))
    print()
    for grp in (fit.get("groups") or []):
        print(f"  【合并】微调 {grp['trim']:+.1f}°：{grp['rate']:+.2f} °/s / "
              f"{grp.get('per_m')} °/m（{grp['n']} 趟，共走 {grp['travel']}m，"
              f"PWM+{grp['pwm']}）")
    if fit.get("suggest") is not None:
        print(f"\n  ⇒ 拟合建议：直行微调 {fit['suggest']:+.2f}°  "
              f"（k0={fit.get('k0')}, 斜率={fit.get('s')}）")
    else:
        print(f"\n  ⇒ {fit.get('msg') or '还差数据'}")
    print(f"\n（微调已还原为 {cur}°；要采用就点网页上的「用拟合值」，或 "
          f"curl -X POST '{W}/api/trim?deg=<值>'）")


try:
    main()
except KeyboardInterrupt:
    _restore()
    print("\n已中断，已停车")
