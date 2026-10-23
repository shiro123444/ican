#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""量「刹车 vs 不刹」到底差多少停止距离 —— 用雷达盯着正前方的墙当尺子。

为什么：撞墙事故的根因是「停止距离 > 避障检测距离」。这车没刹车，回中位只是
断动力、靠滑行。所以要用**反向点动**把动量吃掉 —— 但"到底省多少"必须量出来，
不能拍脑袋。这个脚本就是量它的。

安全硬上限（写死，不许改）：
  · 单段前进 ≤0.5s、PWM 增量 ≤+80；
  · 正前方 ±35° 要有 ≥2.5m 的墙（当尺子），正后方 ≥0.4m（反向点动会往后蹭）；
  · 避障保持 ±35° 开启；安全锁必须开；
  · 全程总前进 < 1.5m。

用法：
  python3 brake_test.py              # 对照跑：不刹 2 次 + 刹车 2 次
  python3 brake_test.py --pwm 60 --sec 0.4
"""
import argparse
import atexit
import json
import math
import signal
import sys
import time
import urllib.request

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Imu

W = "http://127.0.0.1:8088"
STOP = {"stop": False}
PWM_MAX = 80
SEC_MAX = 0.5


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


class Probe(Node):
    def __init__(self):
        super().__init__("brake_test")
        self.log = []           # (t, front_raw, yaw)
        self.scan = None
        self.yaw = None
        self.n_scan = 0
        self.create_subscription(LaserScan, "/scan", self.on_scan, 5)
        self.create_subscription(Imu, "/imu_data", self.on_imu, 50)

    def on_imu(self, m):
        self.yaw = yaw_of(m.orientation)

    def on_scan(self, m):
        best = None
        for i, r in enumerate(m.ranges):
            if not (m.range_min <= r <= m.range_max):
                continue
            a = math.degrees(m.angle_min + i * m.angle_increment)
            a = (a + 180.0) % 360.0 - 180.0
            if abs(a) <= 8.0 and (best is None or r < best):
                best = r
        if best is not None:
            self.scan = best
            self.n_scan += 1
            self.log.append((time.time(), best, self.yaw))

    def spin_for(self, sec):
        t = time.time()
        while time.time() - t < sec:
            rclpy.spin_once(self, timeout_sec=0.03)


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


def rear_gap(node):
    """车尾到后面东西的**实际余量**（用雷达原始距离，不看安装偏置）。"""
    st = api("/api/status")
    g = st.get("guard") or {}
    return g.get("rear_raw") if g.get("rear_raw") is not None else g.get("rear")


def one_run(node, pwm, sec, use_brake, extra_brake_sec=0.30, extra_brake_pwm=150):
    """跑一次：前进一小段 → （可选）刹车 → 等停稳。返回这段的详细数据。"""
    api("/api/teleop/stop", "POST")
    node.spin_for(1.2)
    t_a = time.time()
    before = node.scan
    y0 = node.yaw

    # ---- 前进脉冲 ----
    t0 = time.time()
    while time.time() - t0 < sec and not STOP["stop"]:
        api(f"/api/teleop?lin={int(1500 + pwm)}&ang=90", "POST")
        time.sleep(0.06)
    t_stopcmd = time.time()
    api("/api/teleop/stop", "POST")

    # ---- 可选：反向点动刹车 ----
    if use_brake:
        r = api(f"/api/brake?sec={extra_brake_sec}&pwm={extra_brake_pwm}", "POST")

    # ---- 等停稳 ----
    node.spin_for(2.6)
    after = node.scan
    y1 = node.yaw

    seg = [(t, d, y) for (t, d, y) in node.log if t >= t_a]
    # 取"停止指令之后"的轨迹（这就是滑行距离）
    coast = [(t, d) for (t, d, y) in seg if t >= t_stopcmd]
    return {
        "before": before, "after": after,
        "during": (before - seg[-1][1]) if False else None,
        "travel": (before - after) if (before and after) else None,
        "coast": (None if len(coast) < 2
                  else round(coast[0][1] - coast[-1][1], 3)),
        "coast_pts": len(coast),
        "yaw": (None if (y0 is None or y1 is None) else round(y1 - y0, 2)),
        "pwm": pwm, "sec": sec, "brake": use_brake,
        "t_stopcmd": t_stopcmd,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pwm", type=int, default=60)
    ap.add_argument("--sec", type=float, default=0.4)
    ap.add_argument("--rounds", type=int, default=2)
    a = ap.parse_args()
    if a.pwm > PWM_MAX or a.sec > SEC_MAX:
        print(f"❌ 硬上限：PWM ≤+{PWM_MAX}、单段 ≤{SEC_MAX}s")
        return

    st = api("/api/status")
    if not st.get("driver_ready"):
        print("底盘驱动没在跑，先启动 car.sh")
        return
    if not require_remote_allow():
        return
    print(f"状态：前方净距 {((st.get('guard') or {}).get('front'))} m，"
          f"后方净距 {((st.get('guard') or {}).get('rear'))} m")

    rclpy.init()
    node = Probe()
    t0 = time.time()
    while time.time() - t0 < 10 and node.n_scan < 5:
        node.spin_for(0.3)
    if node.scan is None:
        print("❌ 雷达没数据")
        rclpy.shutdown()
        return

    f0 = node.scan
    back = rear_gap(node)
    print(f"车头正前（±8°）距墙 {f0} m（要 ≥2.5m）· 车尾原始余量 {back} m（要 ≥0.4m）")
    if f0 is None or f0 < 2.5:
        print("❌ 正前方不够远（需要 2.5m 以上的墙当尺子）—— 拒绝跑")
        rclpy.shutdown()
        return
    if back is not None and back < 0.4:
        print("❌ 车尾太近（反向点动会往后蹭 5~10cm）—— 拒绝跑，把车往前挪半米")
        rclpy.shutdown()
        return

    api("/api/guard?on=1&dist=0.8&angle=35", "POST")
    print(f"\n对照实验：PWM+{a.pwm} × {a.sec}s × {a.rounds} 轮，'刹车' 用反向点动\n")
    rows = []
    for rnd in range(a.rounds):
        for ub in (False, True):
            if STOP["stop"]:
                break
            r = one_run(node, a.pwm, a.sec, ub)
            rows.append(r)
            if r["travel"] is None:
                print("  （没拿到雷达数据）")
                continue
            print(f"  第{rnd+1}轮 {'刹车' if ub else '不刹'}: "
                  f"总前进 {r['travel']*100:6.1f} cm，"
                  f"其中'松手后滑行' {r['coast'] if r['coast'] is not None else '—'} m，"
                  f"偏航 {r['yaw']}°")
            time.sleep(0.4)

    _restore()
    rclpy.shutdown()

    ok = [r for r in rows if r.get("coast") is not None]
    if len(ok) < 2:
        print("\n数据不够（雷达没跟到）")
        return
    nob = [r["coast"] for r in ok if not r["brake"]]
    yb = [r["coast"] for r in ok if r["brake"]]
    print("\n" + "=" * 62)
    print("结论")
    print("=" * 62)
    if nob:
        print(f"  不刹：松手后平均滑行 {sum(nob)/len(nob):.3f} m（{len(nob)} 次）")
    if yb:
        print(f"  刹车：反向点动后平均滑行 {sum(yb)/len(yb):.3f} m（{len(yb)} 次）")
    if nob and yb:
        d = (sum(nob) / len(nob)) - (sum(yb) / len(yb))
        print(f"  ⇒ 刹车把滑行距离缩短了 {d:.3f} m"
              f"（{(d/(sum(nob)/len(nob))*100 if sum(nob) else 0):.0f}%）")
        print(f"  ⇒ 那么避障阈值至少要 ≥ 滑行距离 + 反应距离；"
              f"把这数填进「距离」，或把速度压到不刹也够。")
    print("\n注意：这是低速(PWM+%d)的结果；速度翻倍，停止距离约翻 4 倍。" % a.pwm)


try:
    main()
except KeyboardInterrupt:
    _restore()
    print("\n已中断")
