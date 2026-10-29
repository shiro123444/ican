#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""扫描 vs 地图的匹配（纯标准库，不依赖 ROS，方便离线测）。

和 run_task1.py 里的打分同一套思路：
  - 只把「真障碍(0) 且旁边是自由格(254)」当墙的表面
  - 打分 = 每个扫描点到最近墙表面的距离，取最小的 70% 求均值（丢掉打在人/未建图物体上的点）
  - 先粗搜再细搜
"""
import math


def read_pgm(path):
    """读 P5 二进制 PGM，返回 (w, h, 像素 bytes)。"""
    with open(path, "rb") as fh:
        data = fh.read()
    i = 0
    fields = []
    while len(fields) < 4:
        while i < len(data) and data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while i < len(data) and data[i:i + 1] != b"\n":
                i += 1
            continue
        j = i
        while j < len(data) and not data[j:j + 1].isspace():
            j += 1
        fields.append(data[i:j])
        i = j
    i += 1
    w, h = int(fields[1]), int(fields[2])
    return w, h, data[i:i + w * h]


def read_map_yaml(path):
    """只取我们需要的几个字段（resolution / origin）。"""
    res, org = 0.05, (0.0, 0.0)
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        for line in fh:
            line = line.split("#", 1)[0].strip()
            if line.startswith("resolution:"):
                res = float(line.split(":", 1)[1])
            elif line.startswith("origin:"):
                vals = line.split(":", 1)[1].strip().strip("[]").split(",")
                org = (float(vals[0]), float(vals[1]))
    return res, org


def make_surface_dt(data, w, h):
    """到「墙表面」的距离（单位：格）。墙 = 0，且 4 邻里有自由格 254。"""
    surf = [0] * (w * h)
    for r in range(h):
        base = r * w
        for c in range(w):
            i = base + c
            if data[i] != 0:
                continue
            if (c > 0 and data[i - 1] == 254) or (c + 1 < w and data[i + 1] == 254) \
                    or (r > 0 and data[i - w] == 254) or (r + 1 < h and data[i + w] == 254):
                surf[i] = 1
    INF = 1e9
    d = [0.0 if surf[i] else INF for i in range(w * h)]
    A, B = 1.0, 1.41421356
    for y in range(h):
        base = y * w
        for x in range(w):
            i = base + x
            v = d[i]
            if v == 0.0:
                continue
            if x:
                v = min(v, d[i - 1] + A)
            if y:
                v = min(v, d[i - w] + A)
                if x:
                    v = min(v, d[i - w - 1] + B)
                if x + 1 < w:
                    v = min(v, d[i - w + 1] + B)
            d[i] = v
    for y in range(h - 1, -1, -1):
        base = y * w
        for x in range(w - 1, -1, -1):
            i = base + x
            v = d[i]
            if x + 1 < w:
                v = min(v, d[i + 1] + A)
            if y + 1 < h:
                v = min(v, d[i + w] + A)
                if x:
                    v = min(v, d[i + w - 1] + B)
                if x + 1 < w:
                    v = min(v, d[i + w + 1] + B)
            d[i] = v
    return d


def wrap(a):
    """角度归一化到 (-pi, pi]。"""
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class Matcher:
    def __init__(self, pgm_path, yaml_path):
        self.w, self.h, self.data = read_pgm(pgm_path)
        self.res, self.origin = read_map_yaml(yaml_path)
        self.dt = make_surface_dt(self.data, self.w, self.h)

    def score(self, pts, x, y, yaw, keep=0.7):
        """返回 (score, good_frac)。score 越小越贴合。"""
        res, w, h, ox, oy = self.res, self.w, self.h, self.origin[0], self.origin[1]
        dt = self.dt
        c, s = math.cos(yaw), math.sin(yaw)
        ds = []
        for px, py in pts:
            qx = x + c * px - s * py
            qy = y + s * px + c * py
            col = int((qx - ox) / res + 0.5)
            row = int(h - (qy - oy) / res + 0.5)
            if 0 <= col < w and 0 <= row < h:
                ds.append(dt[row * w + col] * res)
            else:
                ds.append(1.5)
        if not ds:
            return 9.9, 0.0
        ds.sort()
        n = len(ds)
        k = max(1, int(n * keep))
        good = sum(1 for d in ds if d < 0.15) / float(n)
        return sum(ds[:k]) / k, good

    def match(self, pts, prior, span_xy=0.10, span_yaw=0.06, step_xy=0.05, step_yaw=0.03):
        """在 prior 附近搜。返回 (x, y, yaw, score, good)。"""
        bx, by, byaw = prior
        best = (bx, by, byaw, 9.9, 0.0)
        nx = int(span_xy / step_xy)
        ny = int(span_yaw / step_yaw)
        for ix in range(-nx, nx + 1):
            for iy in range(-nx, nx + 1):
                for iw in range(-ny, ny + 1):
                    x = bx + ix * step_xy
                    y = by + iy * step_xy
                    yaw = byaw + iw * step_yaw
                    sc, gd = self.score(pts, x, y, yaw)
                    if sc < best[3] - 1e-9:
                        best = (x, y, yaw, sc, gd)
        # 细搜（一轮就够，省 CPU）
        for step in (0.015,):
            cx, cy, cw, csc, cgd = best
            for ix in range(-2, 3):
                for iy in range(-2, 3):
                    for iw in range(-1, 2):
                        x = cx + ix * step
                        y = cy + iy * step
                        yaw = cw + iw * step * 0.5
                        sc, gd = self.score(pts, x, y, yaw)
                        if sc < best[3] - 1e-9:
                            best = (x, y, yaw, sc, gd)
        return best

    # ------------------------------------------------------------ 全局重定位
    def free_cells(self, step_m=0.25, clearance=1):
        """地图里可用作候选位姿的自由格（按 step_m 抽稀）。

        clearance=1 要求 3x3 邻域都是自由格，避免候选点贴着墙/在膨胀区里。
        返回世界坐标 (x, y) 列表。
        """
        res, w, h = self.res, self.w, self.h
        ox, oy = self.origin[0], self.origin[1]
        data = self.data
        step = max(1, int(round(step_m / res)))
        c = max(0, int(clearance))
        out = []
        for row in range(c, h - c, step):
            base = row * w
            for col in range(c, w - c, step):
                if data[base + col] != 254:
                    continue
                ok = True
                for dr in range(-c, c + 1):
                    b2 = base + dr * w
                    for dc in range(-c, c + 1):
                        if data[b2 + col + dc] != 254:
                            ok = False
                            break
                    if not ok:
                        break
                if ok:
                    out.append((ox + col * res, oy + (h - row) * res))
        return out

    def global_match(self, pts, yaw_step=math.radians(15), step_m=0.20, top=6,
                     coarse_pts=24, refine_xy=0.22, refine_yaw=0.24, clearance=1):
        """全图重定位：所有自由格 × 全 360° 朝向粗搜，取前 top 个精修。

        返回 [(x, y, yaw, score, good), ...]，按 score 升序（第一个最好）。
        第二个通常是「次优解」，用来看这次重定位是不是有歧义
        （赛道对称/长走廊里可能出现两个几乎一样好的位置）。
        """
        sub = thin(pts, coarse_pts)
        n_yaw = max(4, int(round(2 * math.pi / yaw_step)))
        cands = []
        for (x, y) in self.free_cells(step_m, clearance):
            for k in range(n_yaw):
                yaw = -math.pi + k * (2 * math.pi / n_yaw)
                sc, gd = self.score(sub, x, y, yaw)
                cands.append((sc, gd, x, y, yaw))
        if not cands:
            return []
        cands.sort(key=lambda t: t[0])

        # 非极大抑制：位置 >0.6 m 或朝向差 >40° 才算另一个候选
        seeds = []
        for c in cands:
            if len(seeds) >= top:
                break
            if any(math.hypot(c[2] - s[2], c[3] - s[3]) < 0.6
                   and abs(wrap(c[4] - s[4])) < math.radians(40) for s in seeds):
                continue
            seeds.append(c)

        refined = []
        for _sc, _gd, x, y, yaw in seeds:
            r = self.match(pts, (x, y, yaw), span_xy=refine_xy,
                           span_yaw=refine_yaw, step_xy=0.05, step_yaw=0.04)
            refined.append(r)
        refined.sort(key=lambda t: t[3])
        # 最后再用正常的小窗口收一次，精度到 ~1.5 cm
        if refined:
            bx, by, bw, _bs, _bg = refined[0]
            refined[0] = self.match(pts, (bx, by, bw), span_xy=0.08,
                                    span_yaw=0.06, step_xy=0.02, step_yaw=0.02)
            refined.sort(key=lambda t: t[3])
        return refined


def thin(pts, n=110):
    """均匀抽 n 个点，降低匹配开销。"""
    if len(pts) <= n:
        return pts
    step = len(pts) / float(n)
    return [pts[int(i * step)] for i in range(n)]
