#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""纯追踪的几何部分（不依赖 ROS，方便在 PC 上离线测）。"""
import csv
import math


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def load_route(path):
    pts = []
    with open(path, "r", encoding="utf-8") as fh:
        for row in csv.reader(fh):
            if len(row) >= 2:
                try:
                    pts.append((float(row[0]), float(row[1])))
                except ValueError:
                    continue
    return pts


def route_len(pts):
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
               for i in range(len(pts) - 1))


def project(pts, x, y, seg_from=0):
    """把点投到折线上，返回 (里程 s, 最近段索引, 横向偏差)。

    两个坑（2026-10-23 都踩到了）：
      1. s 必须是**从路线起点算起的绝对里程**。老版 acc 从 seg_from 开始累加，
         一换段 s 就掉回 0，前视点瞬间跳回起点 → 车掉头绕圈。
      2. 只在**当前段和下一段**里找。这条路线有一段「原路折返」（wp3→4 和
         wp20→21 相距 2 cm），全局搜索会把 5 m 处的投影一下跳到 27 m 处，
         控制器以为快跑完了 → 直接乱走。

    seg_from：上一帧的段号，只能往前走（路线首尾只差 0.7 m，不许回头找）。
    """
    n = len(pts)
    seg = max(0, min(int(seg_from), n - 2))
    prefix = [0.0] * n
    for i in range(n - 1):
        prefix[i + 1] = prefix[i] + math.hypot(pts[i + 1][0] - pts[i][0],
                                               pts[i + 1][1] - pts[i][1])
    best = None
    for i in range(seg, min(seg + 1, n - 2) + 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        L = math.sqrt(L2)
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
        d = math.hypot(x - (ax + t * dx), y - (ay + t * dy))
        if best is None:
            best = (d, i, prefix[i] + t * L, t)
            continue
        # 只有「已经进入下一段」或者「当前段投影已经到段尾」才切段
        if t > 1e-6 and (best[3] >= 0.999 or d < best[0]):
            best = (d, i, prefix[i] + t * L, t)
    return best[2], best[1], best[0]


def point_at(pts, s):
    """折线上里程 s 处的点。"""
    acc = 0.0
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        L = math.hypot(bx - ax, by - ay)
        if L < 1e-9:
            continue
        if acc + L >= s:
            t = (s - acc) / L
            return (ax + (bx - ax) * t, ay + (by - ay) * t)
        acc += L
    return pts[-1]


def command(alpha, Ld, vcruise, vmax):
    """老版（单轮模型）纯追踪：返回 (v, w)。仿真里已不用，留着给 test_lookahead.py。"""
    curv = 2.0 * math.sin(alpha) / max(Ld, 1e-6)
    v = max(0.06, min(vmax, vcruise / (1.0 + 2.2 * abs(curv))))
    if abs(alpha) > 1.9:            # 目标几乎在正后方：先原地转
        return 0.0, (0.8 if alpha > 0 else -0.8)
    return v, v * curv


def nearest(pts, x, y):
    """全局最近距离（不单调、不跳段限制）：给「车离线多远」这种显示用。

    返回 (距离, 最近段号, 该点里程 s)。
    """
    n = len(pts)
    prefix = [0.0] * n
    for i in range(n - 1):
        prefix[i + 1] = prefix[i] + math.hypot(pts[i + 1][0] - pts[i][0],
                                               pts[i + 1][1] - pts[i][1])
    best = (1e18, 0, 0.0)
    for i in range(n - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
        d = math.hypot(x - (ax + t * dx), y - (ay + t * dy))
        if d < best[0]:
            best = (d, i, prefix[i] + t * math.sqrt(L2))
    return best


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def follow_step(pts, total, x, y, yaw, seg_hint=0, look=0.50, vcruise=0.15,
                vmax=0.40, vmin=0.10, kappa_max=2.86, wmax=0.77, goal_tol=0.15):
    """一步纯追踪，返回 dict（节点和离线仿真共用同一份控制律）。

    为什么不是「逐点到达 + 原地对准」：这车是**阿克曼**（1 路电机 + 1 路舵机），
    舵机打满也只走圆弧，**不能原地转**。所以沿折线取前视点、把请求曲率夹到
    车能做到的范围（kappa_max），让它自己走圆弧切过去。夹曲率是关键：
    不夹的话直角处会一直要一个做不到的曲率，车就绕着目标转圈。

    kappa_max 默认 2.86 1/m ≈ 最小转弯半径 0.35 m（阿克曼小车的保守估计）。
    wmax 是 /car_cmd_vel 的 angular.z 满舵值（驱动 servo_pwm = 1500 + w*1300）。
    """
    s, seg, off = project(pts, x, y, max(0, int(seg_hint)))
    out = {"done": False, "s": s, "seg": seg, "off": off, "v": 0.0, "w": 0.0,
           "alpha": 0.0, "Ld": 0.0, "kappa": 0.0, "carrot": (x, y)}
    # 到终点：投影里程快到头，或者离最后一个点很近
    if total - s < goal_tol or math.hypot(x - pts[-1][0], y - pts[-1][1]) < goal_tol * 0.8:
        out["done"] = True
        return out
    cx, cy = point_at(pts, min(s + look, total))
    dx, dy = cx - x, cy - y
    Ld = math.hypot(dx, dy)
    out["carrot"] = (cx, cy)
    out["Ld"] = Ld
    if Ld < 1e-6:
        return out
    alpha = wrap(math.atan2(dy, dx) - yaw)
    kappa = 2.0 * math.sin(alpha) / max(Ld, 0.25)
    kappa = clamp(kappa, -kappa_max, kappa_max)
    # 航向差越大越慢；cos 保持平滑，低速下限保证车不会停在原地「干打舵」
    v = clamp(vcruise * math.cos(min(abs(alpha), 1.35)), vmin, vmax)
    w = clamp(kappa / kappa_max, -1.0, 1.0) * wmax
    out.update({"v": v, "w": w, "alpha": alpha, "kappa": kappa})
    return out
