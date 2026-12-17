#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""静态找舵机中位 —— 只动舵机，电机永远在中位，**车原地一步都不会动**。

相比旧版的关键修正：
  1. 改用专用预览接口 `POST /api/steer/preview?pwm=...`（不叠加旧 steer_trim，不修改持久化配置）；
  2. 直接以整数舵机 PWM（默认围绕 1500 µs）扫参，避开角度量化误差；
  3. 支持 `--hysteresis <pwm>` 从左右两侧分别逼近同一个候选中位，检测机械回差/卡滞；
  4. 严格校验 HTTP 失败与 `--range`/`--pwm` 步长（step <= 0 立即拒绝）；
  5. 退出时只清理自己发起的预览（`/api/steer/preview/stop`），不全局停车干扰其他控制。

用法：
  python3 servo_center.py --pwm 1460:1660:20       # 按 PWM 扫（推荐）
  python3 servo_center.py --range -6:6:1.0         # 按角度扫（折算成整数 PWM）
  python3 servo_center.py --hysteresis 1600        # 左右双向逼近 1600 µs，测机械回差
  python3 servo_center.py --apply 1600             # 直接写入权威中位 PWM=1600
"""
import argparse
import atexit
import json
import math
import signal
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

W = "http://127.0.0.1:8088"
STOP = {"stop": False}
STATE = {"previewed": False}


def _on_term(signum, frame):  # noqa: ARG001
    STOP["stop"] = True


for _s in ("SIGTERM", "SIGINT", "SIGHUP"):
    try:
        signal.signal(getattr(signal, _s), _on_term)
    except Exception:  # noqa: BLE001
        pass


def api(path, method="GET", timeout=6):
    req = urllib.request.Request(W + path, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            body = r.read().decode("utf-8", "replace")
            data = json.loads(body) if body else {}
            if isinstance(data, dict) and data.get("ok") is False:
                raise RuntimeError(data.get("msg") or ("请求失败：%s" % path))
            return data
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", "replace")
        try:
            err = json.loads(body)
            msg = err.get("msg") or str(exc)
        except Exception:  # noqa: BLE001
            msg = body or str(exc)
        raise RuntimeError("HTTP %d: %s" % (exc.code, msg)) from exc
    except urllib.error.URLError as exc:
        raise RuntimeError("连接 %s 失败：%s" % (W, exc.reason)) from exc


def _restore():
    if STATE["previewed"]:
        STATE["previewed"] = False
        try:
            api("/api/steer/preview/stop", "POST", timeout=3)
        except Exception:  # noqa: BLE001
            pass


atexit.register(_restore)


def deg_to_pwm(trim_deg):
    return int(round(1500.0 - float(trim_deg) * 2000.0 / 180.0))


def pwm_to_deg(pwm):
    return round((1500 - int(pwm)) * 0.09, 3)


def parse_sweep_spec(spec, is_pwm=False):
    """解析 '起:止:步长'，严格检查 step > 0，返回整数 PWM 列表（1100..1900）。"""
    parts = [x.strip() for x in str(spec).split(":")]
    if len(parts) != 3:
        raise ValueError("格式应为 起:止:步长，例如 %s" %
                         ("1460:1660:20" if is_pwm else "-6:6:1.0"))
    lo, hi, step = (float(x) for x in parts)
    if not (math.isfinite(lo) and math.isfinite(hi) and math.isfinite(step)):
        raise ValueError("范围和步长必须是有限数字")
    if step <= 0:
        raise ValueError("步长 step 必须 > 0（当前 %g）" % step)
    if lo > hi:
        raise ValueError("起始值 %g 不能大于结束值 %g" % (lo, hi))
    vals = []
    v = lo
    while v <= hi + 1e-9 and len(vals) < 200:
        pwm = int(round(v)) if is_pwm else deg_to_pwm(v)
        if not (1100 <= pwm <= 1900):
            raise ValueError("候选 PWM=%d 超出机械安全范围 1100..1900" % pwm)
        if not vals or vals[-1] != pwm:
            vals.append(pwm)
        v += step
    if not vals:
        raise ValueError("扫描范围为空")
    return vals


def preview_pwm(pwm, sec):
    """通过专用预览接口只打舵（电机恒 1500，不叠 trim）。"""
    pwm = int(pwm)
    if not (1100 <= pwm <= 1900):
        raise ValueError("候选 PWM=%d 超出 1100..1900" % pwm)
    STATE["previewed"] = True
    return api(f"/api/steer/preview?pwm={pwm}&sec={float(sec):.2f}", "POST")


def hold_pwm(pwm, sec):
    """保持候选中位 sec 秒（定期续期短预览，绝不发非中位油门）。"""
    t0 = time.time()
    step_sec = min(1.8, max(0.3, float(sec)))
    preview_pwm(pwm, min(2.0, step_sec + 0.15))
    while time.time() - t0 < sec and not STOP["stop"]:
        time.sleep(0.05)


def run_hysteresis(target_pwm, approach=180, hold_sec=1.5):
    """双向机械回差检查：先左打→目标，再右打→目标，中间不回 1500。"""
    u = int(target_pwm)
    if not (1334 <= u <= 1666):
        raise ValueError("目标中位 %d 超出 1334..1666" % u)
    app = max(40, min(350, int(approach)))
    u_left_pre = min(1880, u + app)
    u_right_pre = max(1120, u - app)

    print("=" * 64)
    print(f"双向迟滞/回差检查（目标 PWM = {u}，左右逼近偏移 ±{app} µs）")
    print("=" * 64)
    print(f"[1/2] 从左侧逼近：{u_left_pre} µs (0.9 s) → 直接停在 {u} µs ({hold_sec:.1f} s)")
    hold_pwm(u_left_pre, 0.9)
    if STOP["stop"]:
        return
    hold_pwm(u, hold_sec)
    print(f"      ↳ 请记下「左逼近」时前轮是否正（或偏左/偏右）。")
    time.sleep(0.5)
    if STOP["stop"]:
        return
    print(f"[2/2] 从右侧逼近：{u_right_pre} µs (0.9 s) → 直接停在 {u} µs ({hold_sec:.1f} s)")
    hold_pwm(u_right_pre, 0.9)
    if STOP["stop"]:
        return
    hold_pwm(u, hold_sec)
    print("      ↳ 请记下「右逼近」时前轮是否正。")
    _restore()
    print("\n判读方法：")
    print("  · 如果两次都正（差 <1°）→ 机械回差小，直接写入该 PWM 即可；")
    print("  · 如果左逼近最正点是 uL、右逼近最正点是 uR：")
    print("    中心 u0 = (uL + uR) / 2，单侧迟滞残差 h = |uL - uR| / 2；")
    print("    若 h > 15 µs（或一侧回来明显卡滞），说明存在机械虚位/舵机臂或拉杆干涉。")


def main():
    ap = argparse.ArgumentParser(description="静态找舵机中位（专用预览接口）")
    ap.add_argument("--pwm", default=None,
                    help="按整数 PWM 扫，格式 起:止:步长，例如 1460:1660:20")
    ap.add_argument("--range", default="-6:6:1.0",
                    help="按遥控微调角度扫，格式 起:止:步长（--pwm 优先）")
    ap.add_argument("--hold", type=float, default=1.2, help="每步保持秒数（0.3..1.8）")
    ap.add_argument("--gap", type=float, default=0.30, help="步间短停秒数")
    ap.add_argument("--rounds", type=int, default=2, help="来回扫几轮")
    ap.add_argument("--hysteresis", type=int, default=None,
                    help="双向逼近指定 PWM 测机械回差")
    ap.add_argument("--approach", type=int, default=180,
                    help="双向逼近的预打舵偏移（默认 ±180 µs）")
    ap.add_argument("--apply", type=int, default=None,
                    help="直接写入选定的整数 neutral_servo_pwm（1334..1666）")
    a = ap.parse_args()

    if not (0.3 <= a.hold <= 1.8):
        raise SystemExit("--hold 必须在 0.3..1.8 秒之间")

    if a.apply is not None:
        res = api(f"/api/trim?pwm={int(a.apply)}", "POST")
        sc = res.get("steer_center") or {}
        print(f"✔ 已保存权威中位：PWM {sc.get('neutral_servo_pwm')} "
              f"({sc.get('offset_pwm'):+d} µs / {sc.get('deg'):+.2f}°)")
        if sc.get("restart_needed"):
            print("⚠ 提示：请重启底盘/Nav2，让驱动读取新 neutral_servo_pwm。")
        return

    st = api("/api/status")
    if not st.get("driver_ready"):
        raise SystemExit("底盘驱动没在跑（driver_ready=false），先启动 car.sh")

    sc = st.get("steer_center") or {}
    cur_pwm = sc.get("neutral_servo_pwm", 1500)
    cur_deg = sc.get("deg", st.get("steer_trim", 0.0))

    if a.hysteresis is not None:
        run_hysteresis(a.hysteresis, approach=a.approach, hold_sec=a.hold)
        return

    vals = parse_sweep_spec(a.pwm if a.pwm is not None else a.range, is_pwm=(a.pwm is not None))

    print("=" * 64)
    print("静态找舵机中位（专用预览接口：不叠旧 trim、不改配置、电机锁 1500）")
    print("=" * 64)
    print(f"当前已保存中位：PWM {cur_pwm}（微调 {cur_deg:+.2f}°）")
    print(f"共 {len(vals)} 个候选 PWM：{vals[0]} .. {vals[-1]}，扫 {a.rounds} 轮。随时 Ctrl-C 停止。\n")

    for rnd in range(1, max(1, a.rounds) + 1):
        print(f"===== 第 {rnd} 轮 =====")
        for i, pwm in enumerate(vals, 1):
            if STOP["stop"]:
                break
            hold_pwm(pwm, a.hold)
            print(f"  第 {i:>2} 个 → PWM {pwm} ({pwm - 1500:+d} µs / 等价微调 {pwm_to_deg(pwm):+.2f}°)")
            t0 = time.time()
            while time.time() - t0 < max(0.0, a.gap) and not STOP["stop"]:
                time.sleep(0.05)
        if STOP["stop"]:
            break

    _restore()
    print("\n对照表：")
    print("  " + "  ".join(f"{i}:PWM{p}" for i, p in enumerate(vals, 1)))
    print("\n确认哪一个 PWM 最正后，可运行：")
    print("  python3 servo_center.py --hysteresis <PWM>   # 测左右回差")
    print("  python3 servo_center.py --apply <PWM>        # 写入权威中位")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        _restore()
        print("\n已中断。")
    except Exception as exc:  # noqa: BLE001
        _restore()
        print(f"✘ 错误：{exc}", file=sys.stderr)
        raise SystemExit(2)
