#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""直行标定 + 顺带测「电池电压能不能从软件读」。

做两件事（一次摆车、一趟跑完）：
  1) 直行标定：在 3 个"直行微调"值下各跑一小段，用 **IMU 和激光里程计两路**
     同时量航向变化，算出 deg/m，线性拟合出"deg/m = 0"的那个微调值。
  2) 电源探测：整趟都在后台采样 PMIC ADC 的 3 个通道；电机一转（大电流），
     如果哪个通道跟着掉、停了又回来，它就是"电池/供电轨"→ 就能做成电压显示。

安全（⚠ 2026-10-15 撞墙事故后重写）：
  · 这个脚本曾经用 --pwm 150 --sec 1.1 跑，车实际跑出 1~4 米、两次撞墙。
    原因：① 速度是照抄旧笔记估的，没实测；② 车没刹车会滑行，空地只留了 1.8m；
    ③ 把避障扇区从 ±35° 收窄到 ±12°，把最后一道保险关了。
  · 现在**写死**：单段 ≤0.5s、PWM 增量 ≤+80、避障固定 ±35°、安全锁必须开、
    车头 ±35° 要 ≥4m 空地。这几个数不许改。
  · 真正安全的做法是 servo_center.py：只动舵机、电机永远在中位，车原地不动。
  · 任何退出（含 Ctrl-C）都会自动停车并把微调还原。

用法：
  python3 straight_cal.py --check        # 只看环境（前方距离/IMU/里程计）
  python3 straight_cal.py                # 跑标定（默认 PWM+180、每段 1.4s、±1.5°）
  python3 straight_cal.py --pwm 150 --sec 1.4 --span 1.5
  python3 straight_cal.py --apply        # 跑完把建议值写进 /api/trim
"""
import argparse
import atexit
import glob
import json
import math
import os
import signal
import sys
import threading
import time
import urllib.request

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan

W = "http://127.0.0.1:8088"
IIO = "/sys/bus/iio/devices/iio:device0"


def api(path, method="GET", timeout=6):
    try:
        req = urllib.request.Request(W + path, method=method)
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())
    except Exception:  # noqa: BLE001
        return {}


def yaw_of(q):
    return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                   1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def wrap(deg):
    while deg > 180:
        deg -= 360
    while deg < -180:
        deg += 360
    return deg


# ---------------------------------------------------------------- 传感器
class Probe(Node):
    def __init__(self):
        super().__init__("straight_cal")
        self.lock = threading.Lock()
        self.odom = None
        self.imu = None
        self.n_odom = 0
        self.n_imu = 0
        # 注意：激光里程计的话题是 /odom_rf2o（不是 /odom！）
        self.create_subscription(Odometry, "/odom_rf2o", self.on_odom, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(Imu, "/imu_data", self.on_imu, 50)
        self.scan = None
        self.n_scan = 0
        self.create_subscription(LaserScan, "/scan", self.on_scan, 5)

    def on_scan(self, m):
        with self.lock:
            self.scan = m
            self.n_scan += 1

    def sector_min(self, half_deg):
        """车头 ±half_deg 内最近的原始回波距离（不看安装偏置，直接用雷达读数）。"""
        with self.lock:
            m = self.scan
        if m is None:
            return None
        best = None
        for i, r in enumerate(m.ranges):
            if not (m.range_min <= r <= m.range_max):
                continue
            a = math.degrees(m.angle_min + i * m.angle_increment)
            a = (a + 180.0) % 360.0 - 180.0
            if abs(a) <= half_deg and (best is None or r < best):
                best = r
        return best

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        with self.lock:
            self.odom = (p.x, p.y, yaw_of(q), time.time())
            self.n_odom += 1

    def on_imu(self, m):
        with self.lock:
            self.imu = (yaw_of(m.orientation), m.angular_velocity.z, time.time())
            self.n_imu += 1

    def snap(self):
        with self.lock:
            return self.odom, self.imu

    def spin_for(self, sec):
        t = time.time()
        while time.time() - t < sec:
            rclpy.spin_once(self, timeout_sec=0.05)


# ---------------------------------------------------------------- ADC 采样
class AdcSampler(threading.Thread):
    """整趟后台采 PMIC ADC（看电机一转哪个通道掉电压）。"""

    def __init__(self):
        super().__init__(daemon=True)
        self.stop_flag = threading.Event()
        self.samples = []          # (t, [ch0, ch1, ch2])
        self.avail = os.path.isdir(IIO)
        self.scale = 0.0
        if self.avail:
            try:
                self.scale = float(
                    open(os.path.join(IIO, "in_voltage0_scale")).read())
            except Exception:  # noqa: BLE001
                pass

    def run(self):
        if not self.avail:
            return
        while not self.stop_flag.is_set():
            try:
                vals = [int(open(os.path.join(IIO, f"in_voltage{i}_raw")).read())
                        for i in range(3)]
                self.samples.append((time.time(), vals))
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.05)

    def med(self, t_from, t_to, ch):
        v = [s[1][ch] for s in self.samples if t_from <= s[0] <= t_to]
        if not v:
            return None
        v.sort()
        return v[len(v) // 2]


# ---------------------------------------------------------------- 主流程
STOP = {"stop": False}
TRIM_STATE = {"orig_pwm": None, "changed": False, "applied": False, "restored": False}


def _restore():
    api("/api/teleop/stop", "POST")
    api("/api/guard?on=1&dist=0.8&angle=35", "POST")
    api("/api/safety?on=1", "POST")
    if (TRIM_STATE["changed"] and not TRIM_STATE["applied"]
            and not TRIM_STATE["restored"] and TRIM_STATE["orig_pwm"] is not None):
        TRIM_STATE["restored"] = True
        api(f"/api/trim?pwm={int(TRIM_STATE['orig_pwm'])}", "POST")


atexit.register(_restore)


def _on_term(signum, frame):  # noqa: ARG001
    STOP["stop"] = True


for _s in ("SIGTERM", "SIGINT", "SIGHUP"):
    try:
        signal.signal(getattr(signal, _s), _on_term)
    except Exception:  # noqa: BLE001
        pass


def run_segment(node, adc, trim, pwm, sec):
    """在一个微调值下跑一小段，返回 (位移m, 航向°(odom), 航向°(imu), 横向偏移m)。"""
    TRIM_STATE["changed"] = True
    api(f"/api/trim?deg={trim}", "POST")
    time.sleep(0.25)
    api("/api/teleop/stop", "POST")
    node.spin_for(0.8)
    a_odom, a_imu = node.snap()
    if not a_odom:
        return None

    t_move0 = time.time()
    t0 = time.time()
    while time.time() - t0 < sec and not STOP["stop"]:
        api(f"/api/teleop?lin={int(1500 + pwm)}&ang=90", "POST")
        time.sleep(0.08)
    api("/api/teleop/stop", "POST")
    t_move1 = time.time()
    node.spin_for(1.0)
    b_odom, b_imu = node.snap()

    dx = b_odom[0] - a_odom[0]
    dy = b_odom[1] - a_odom[1]
    d = math.hypot(dx, dy)
    dyaw_odom = wrap(b_odom[2] - a_odom[2])
    dyaw_imu = (wrap(b_imu[0] - a_imu[0])
                if (b_imu and a_imu) else None)
    # 初始航向坐标系里的"向左偏"（左正右负）
    lat = -dx * math.sin(math.radians(a_odom[2])) + \
        dy * math.cos(math.radians(a_odom[2]))
    return {"trim": trim, "d": d, "yaw_odom": dyaw_odom, "yaw_imu": dyaw_imu,
            "lat": lat, "t0": t_move0, "t1": t_move1}


def fit(rows, key):
    """最小二乘 k = k0 + s*trim，返回 (k0, s) 以及每个点的 k。"""
    pts = [(r["trim"], r[key] / r["d"]) for r in rows
           if r["d"] and r["d"] > 0.05 and r.get(key) is not None]
    if len(pts) < 2:
        return None
    n = len(pts)
    sx = sum(p[0] for p in pts)
    sy = sum(p[1] for p in pts)
    sxx = sum(p[0] ** 2 for p in pts)
    sxy = sum(p[0] * p[1] for p in pts)
    den = n * sxx - sx * sx
    if abs(den) < 1e-9:
        return None
    s = (n * sxy - sx * sy) / den
    k0 = (sy - s * sx) / n
    return {"k0": k0, "s": s, "pts": pts}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pwm", type=int, default=60, help="前进 PWM 增量（硬上限 80）")
    ap.add_argument("--sec", type=float, default=0.35, help="每段时长秒（硬上限 0.5）")
    ap.add_argument("--span", type=float, default=1.5, help="微调扫描 ±span°")
    ap.add_argument("--apply", action="store_true", help="把建议值写入 /api/trim")
    ap.add_argument("--check", action="store_true", help="只看环境，不跑")
    a = ap.parse_args()

    # ===== 2026-10-15 撞墙事故后的硬上限（写死，不许再调快）=====
    # 事故经过：用 --pwm 150 --sec 1.1 跑，车实际跑出 1~4 米、偏 10°，
    # 两次撞到墙；同时把避障扇区从 ±35° 收窄到 ±12°，等于把最后一道保险关了。
    # 教训：① 速度必须先用"一次极短脉冲"实测，不能照抄旧笔记；
    #       ② 车没有刹车，会滑行，空地要按"实际跑出去的距离 + 滑行"留；
    #       ③ 避障扇区永远不许收窄。
    if a.sec > 0.5 or a.pwm > 80:
        print(f"❌ 拒绝执行：单段时长必须 ≤0.5s、PWM 增量 ≤80"
              f"（你给的是 {a.sec}s / +{a.pwm}）。")
        print("   上一次 +150/1.1s 让车跑出去 1~4 米并撞墙两次，所以这里写死了。")
        return

    st = api("/api/status")
    g = st.get("guard") or {}
    front = g.get("front")
    cur_trim = st.get("steer_trim", 0.0)
    sc = st.get("steer_center") or {}
    TRIM_STATE["orig_pwm"] = sc.get(
        "neutral_servo_pwm",
        max(1334, min(1666, int(round(1500.0 - float(cur_trim) * 2000.0 / 180.0)))),
    )
    print(f"状态：前方最近 {front} m · 当前直行微调 {cur_trim}° · "
          f"驱动 {'就绪' if st.get('driver_ready') else '没就绪'} · "
          f"安全锁 {'开' if (st.get('lock') or {}).get('safety') else '关'}")

    if not st.get("driver_ready"):
        print("底盘驱动没在跑（driver_ready=false），先启动 car.sh")
        return

    rclpy.init()
    node = Probe()
    t0 = time.time()
    while time.time() - t0 < 12 and (node.n_odom < 20 or node.n_imu < 20
                                     or node.n_scan < 5):
        node.spin_for(0.3)
    print(f"传感器就绪：/odom {node.n_odom} 帧，/imu_data {node.n_imu} 帧，"
          f"/scan {node.n_scan} 帧")

    if a.check:
        for hd in (60, 35, 10):
            print(f"  车头 ±{hd}° 最近回波 {node.sector_min(hd)} m")
        print(f"ADC 采样可用={os.path.isdir(IIO)}")
        rclpy.shutdown()
        return
    if node.n_odom < 20:
        print("警告：/odom_rf2o 数据太少，激光里程计可能没在跑（只用 IMU 判读）")
    if node.n_imu < 20:
        print("警告：/imu_data 数据太少，IMU 可能没在跑（只用里程计判读）")

    # 空地判据：车没刹车、还会滑行，而且要留出"偏出去"的横向余量。
    # 上次只按 ±12° 的 1.8m 就开跑 → 撞墙。现在按 ±35° 要 ≥4m、±60° 要 ≥1.5m。
    need35, need60 = 4.0, 1.5
    clr35 = node.sector_min(35)
    clr60 = node.sector_min(60)
    print(f"车头 ±35° 最近 {clr35} m（要 ≥{need35}）、"
          f"±60° 最近 {clr60} m（要 ≥{need60}）")
    if (clr35 is None or clr60 is None
            or clr35 < need35 or clr60 < need60):
        print("❌ 正前方不够空 —— 拒绝跑。")
        print("   把车放到车头正前 ≥4 米、左右各 ≥1.5 米全空的直道上再来。")
        rclpy.shutdown()
        return
    if not (st.get("lock") or {}).get("safety"):
        print("❌ 安全锁是关的 —— 拒绝跑（标定必须在安全锁开启下进行）。")
        rclpy.shutdown()
        return

    adc = AdcSampler()
    adc.start()
    # 避障永远保持 ±35°（事故教训：收窄扇区 = 关掉最后一道保险）
    api("/api/guard?on=1&dist=0.8&angle=35", "POST")
    node.spin_for(0.5)

    trims = [round(cur_trim, 1),
             round(cur_trim + a.span, 1),
             round(cur_trim - a.span, 1)]
    rows = []
    print(f"\n开始扫描（PWM+{a.pwm}, 每段 {a.sec}s, 微调 {trims}）…")
    for t in trims:
        if STOP["stop"]:
            break
        c = node.sector_min(35)
        if c is not None and c < 1.0:
            print(f"  正前只剩 {c:.2f} m —— 停下，后面几段不跑了（安全）")
            break
        r = run_segment(node, adc, t, a.pwm, a.sec)
        if r is None:
            print("  没拿到里程计数据，中止")
            break
        rows.append(r)
        yi = f"{r['yaw_imu']:+6.1f}°" if r["yaw_imu"] is not None else "   n/a"
        print(f"  微调 {r['trim']:+5.1f}° → 走了 {r['d']:.3f} m，"
              f"航向变化 odom {r['yaw_odom']:+6.1f}° / imu {yi}，"
              f"横向偏移 {r['lat']*100:+6.1f} cm")
        time.sleep(0.5)

    adc.stop_flag.set()
    _restore()
    rclpy.shutdown()

    if len(rows) < 2:
        print("\n数据不够，没法定。可能是：位移太小 / 里程计没数据。")
        return

    print("\n" + "=" * 66)
    print("直行标定结果")
    print("=" * 66)
    for key, label in (("yaw_odom", "激光里程计"), ("yaw_imu", "IMU")):
        f = fit(rows, key)
        if not f:
            print(f"{label}: 点数不够")
            continue
        print(f"\n[{label}]  deg/m = {f['k0']:+.2f} + ({f['s']:+.2f})×微调")
        for t, k in f["pts"]:
            print(f"    微调 {t:+5.1f}°  →  {k:+7.2f} °/m")
        if abs(f["s"]) < 0.05:
            print("    斜率太小（微调几乎不起作用）→ 这不像舵机中位问题，"
                  "更像机械/左右轮不对称")
        else:
            sug = -f["k0"] / f["s"]
            print(f"    ⇒ 让 deg/m=0 的微调 ≈ {sug:+.2f}°")
            if a.apply and key == "yaw_imu" and math.isfinite(sug):
                sug_c = max(-14.94, min(14.94, sug))
                sug_pwm = max(1334, min(1666, int(round(1500.0 - sug_c * 2000.0 / 180.0))))
                res = api(f"/api/trim?pwm={sug_pwm}", "POST")
                if res.get("ok"):
                    TRIM_STATE["applied"] = True
                    print(f"    ✔ 已应用建议中位 PWM={sug_pwm}（{sug_c:+.2f}°）")

    print("\n参考：deg/m>0 表示往左偏（需要 +微调）；正负号以实车验证为准。")
    print(f"用法：curl -X POST '{W}/api/trim?pwm=<值>'  （或遥控页）")

    # ---------------- ADC 判读 ----------------
    print("\n" + "=" * 66)
    print("电源探测（PMIC ADC：电机转时有没有掉）")
    print("=" * 66)
    if not adc.avail or not adc.samples:
        print("  没采到 ADC")
    else:
        idle = [s[0] for s in adc.samples]
        for ch in range(3):
            iv = adc.med(0, idle[0] + 0.3, ch)
            mv = []
            for r in rows:
                m = adc.med(r["t0"] + 0.2, r["t1"], ch)
                if m is not None:
                    mv.append(m)
            if iv is None or not mv:
                continue
            mvm = sum(mv) / len(mv)
            drop = iv - mvm
            pct = 100.0 * drop / iv if iv else 0
            verdict = "★ 跟着电机掉 → 这就是供电/电池轨" if abs(pct) > 0.5 \
                else ("有点敏感" if abs(pct) > 0.15 else "基本不动 → 不是供电轨")
            print(f"  通道{ch}: 静止 {iv} ({iv*adc.scale:.0f} mV) → "
                  f"电机转 {mvm:.1f} ({mvm*adc.scale:.0f} mV)   "
                  f"掉 {drop:+.1f} ({pct:+.2f}%)  {verdict}")
        print("\n  说明：若三路都不动，说明这块板子的 ADC 没接电池（Pi 用的是稳压后的电），"
              "\n        软件就读不到电池电压，只能加 INA219/226 之类的取样芯片。")


main()
