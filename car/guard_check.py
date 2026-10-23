#!/usr/bin/env python3
"""专门验证：是不是"前方避障"把前进指令吃掉了。

设计成三相对照（每一相都发同样的前进指令，看驱动日志里到底输出了什么）：
  A 避障关闭                 -> 期望日志出现 1638（指令透传）
  B 避障开 + 阈值 0.8m       -> 期望日志只有 1500（说明避障确实会拦，正面对照）
  C 避障开 + 阈值 0.3m       -> 看它到底拦不拦（正前 ~0.5m > 0.3m 就不该拦）
"""
import json
import time
import urllib.request

W = "http://127.0.0.1:8088"
VAL = 1560          # 小一点的前进指令（+60，刚过起步阈值），验证够了也不会冲太远
SECS = 1.2


def post(path):
    try:
        req = urllib.request.Request(W + path, method="POST")
        with urllib.request.urlopen(req, timeout=8) as r:
            return json.load(r)
    except Exception as exc:  # noqa: BLE001
        return {"err": str(exc)}


def status():
    with urllib.request.urlopen(W + "/api/status", timeout=8) as r:
        return json.load(r)


def log_pwms():
    try:
        with urllib.request.urlopen(W + "/api/logs?key=car", timeout=10) as r:
            lines = json.load(r).get("lines", [])
    except Exception:  # noqa: BLE001
        return [], 0
    vals = []
    for ln in lines:
        if "电机PWM=" in ln:
            vals.append(ln.split("电机PWM=")[1].split("，")[0].strip())
    return vals, len(lines)


def watch_blocked(secs):
    t0, hits = time.time(), []
    while time.time() - t0 < secs:
        try:
            g = status().get("guard") or {}
            if g.get("blocked"):
                hits.append(g["blocked"])
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.2)
    return hits


def phase(tag, guard_on, dist):
    if guard_on:
        post(f"/api/guard?on=1&dist={dist}&angle=35")
    else:
        post("/api/guard?on=0")
    time.sleep(0.5)
    g = status().get("guard") or {}
    before, _ = log_pwms()
    print(f"--- {tag}  (避障{'开' if guard_on else '关'} 阈值 {g.get('dist')}m 正前 {g.get('front')}m)")

    t0 = time.time()
    blocked = []
    while time.time() - t0 < SECS:
        post(f"/api/teleop?lin={VAL}&ang=90")
        try:
            gg = status().get("guard") or {}
            if gg.get("blocked"):
                blocked.append(gg["blocked"])
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.15)
    post("/api/teleop/stop")
    time.sleep(1.2)

    after, n = log_pwms()
    new = after[len(before):] if len(after) >= len(before) else after
    print(f"    驱动日志里新增的电机PWM取值: {sorted(set(new))}   (被避障标记次数 {len(blocked)})")
    return blocked


def main():
    s = status()
    print("起始状态: driver_ready =", s.get("driver_ready"),
          " sensors =", s.get("sensors"))
    print("（如果 driver 没在跑，日志会读不到，先看下面最后一行提示）")
    phase("A 避障关闭", False, 0.3)
    phase("B 避障开 阈值0.8（正面对照，应该被拦）", True, 0.8)
    phase("C 避障开 阈值0.3（正前~0.5m，不该被拦）", True, 0.3)
    post("/api/guard?on=1&dist=0.3&angle=35")
    print("\n结论怎么看：")
    print("  · A 和 C 的日志里出现 1638  -> 避障没有吃掉前进指令（问题不在这）")
    print("  · B 的日志只有 1500         -> 避障功能本身是好的（对照成立）")


main()
