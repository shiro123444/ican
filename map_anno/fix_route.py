#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把标好的路线修一遍，另存成新图（原图一个字不动）。

修复内容：
  1) 逐段检查直线余量；某段 < 0.30 m 时，在该段两个端点之间重新找一条
     「全程余量 >= 0.31 m」的最短通路，把中间点插进去（端点不动）。
  2) 顺手能删掉明显的手滑回折点（由调用方给下标）。

用法:
    python fix_route.py            # 按下面的 PLAN 修
    python fix_route.py test_map   # 只修其中一张
"""
import heapq
import math
import os
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import serve as S  # noqa: E402

# 要修的图：源图 -> (新图名, 要删掉的路径点序号(1 起), 目标余量)
PLAN = {
    "test_map":       ("test_map_ok",       [23], 0.31),
    "test_map_fixed": ("test_map_fixed_ok", [],   0.31),
}


# ------------------------------------------------------------------ 栅格工具
def w2rc(ent, x, y):
    w, h, res, ox, oy = ent["w"], ent["h"], ent["res"], ent["origin"][0], ent["origin"][1]
    return int(round(h - (y - oy) / res)), int(round((x - ox) / res))


def rc2w(ent, r, c):
    res, ox, oy = ent["res"], ent["origin"][0], ent["origin"][1]
    h = ent["h"]
    return round(ox + c * res, 3), round(oy + (h - 1 - r) * res, 3)


def seg_min_clearance(ent, dt, a, b, step=0.02):
    """一条直线段上的最小余量（按栅格取整后的实际值）。返回 (最小值, 最窄处)"""
    res, w, h, ox, oy = ent["res"], ent["w"], ent["h"], ent["origin"][0], ent["origin"][1]
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(1, int(L / step))
    best, bp = 1e9, None
    for k in range(n + 1):
        t = k / n
        x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
        r, c = w2rc(ent, x, y)
        if not (0 <= r < h and 0 <= c < w):
            return -1.0, (x, y)
        cl = dt[r * w + c] * res
        if cl < best:
            best, bp = cl, (x, y)
    return best, bp


def plan_corridor(ent, dt, p0, p1, thr, turn_pen=0.55):
    """在「余量 >= thr」的格子上找一条最短（少拐弯）的路，返回中间的世界坐标点。"""
    res, w, h = ent["res"], ent["w"], ent["h"]
    thr_c = thr / res
    s0, g0 = w2rc(ent, *p0), w2rc(ent, *p1)
    if dt[s0[0] * w + s0[1]] < thr_c or dt[g0[0] * w + g0[1]] < thr_c:
        return None
    NB = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
          (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
    INF = 1e18
    best = {s0: 0.0}
    prev = {s0: None}
    pq = [(0.0, s0, None)]
    while pq:
        g, cur, pdir = heapq.heappop(pq)
        if g > best.get(cur, INF) + 1e-9:
            continue
        if cur == g0:
            break
        r, c = cur
        for dr, dc, step in NB:
            rr, cc = r + dr, c + dc
            if not (0 <= rr < h and 0 <= cc < w):
                continue
            i = rr * w + cc
            if dt[i] < thr_c:
                continue
            extra = 0.0
            if pdir is not None and (dr, dc) != pdir:
                extra = turn_pen                    # 拐弯罚一点，路线更顺
            ng = g + step + extra
            if ng < best.get((rr, cc), INF) - 1e-9:
                best[(rr, cc)] = ng
                prev[(rr, cc)] = (cur, (dr, dc))
                heapq.heappush(pq, (ng, (rr, cc), (dr, dc)))
    if g0 not in prev:
        return None
    cells = []
    cur = g0
    while cur is not None:
        cells.append(cur)
        nxt = prev[cur]
        cur = nxt[0] if nxt else None
    cells.reverse()

    # 拉直：能一眼看到的就直连（同时保证直线余量 >= thr）
    pts = [rc2w(ent, r, c) for r, c in cells]
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1:
            if seg_min_clearance(ent, dt, pts[i], pts[j])[0] >= thr:
                break
            j -= 1
        out.append(pts[j])
        i = j
    return out[1:-1]                              # 不含两端


def refine(ent, dt, wps, rounds=4, span=0.30, step=0.02, verbose=True):
    """窄处微调：在 ±span 内（步长 step）挪点，让相邻两段的最小余量尽量大。"""
    n0 = len(wps)
    for rnd in range(rounds):
        moved = 0
        for i in range(1, len(wps) - 1):
            A = (wps[i - 1]["x"], wps[i - 1]["y"])
            B = (wps[i + 1]["x"], wps[i + 1]["y"])
            cur = (wps[i]["x"], wps[i]["y"])
            base = min(seg_min_clearance(ent, dt, A, cur)[0],
                       seg_min_clearance(ent, dt, cur, B)[0])
            if base >= 0.40:                      # 已经很宽，不折腾
                continue
            cand = []
            k = int(span / step)
            for dx in range(-k, k + 1):
                for dy in range(-k, k + 1):
                    p = (round(cur[0] + dx * step, 3), round(cur[1] + dy * step, 3))
                    v = min(seg_min_clearance(ent, dt, A, p)[0],
                            seg_min_clearance(ent, dt, p, B)[0])
                    if v > base + 0.003:
                        cand.append((v, p))
            # 一样好就选离原来最近的那个（别为了 0.5cm 把点甩很远）
            if cand:
                bestv = max(v for v, _ in cand)
                bestp = min((p for v, p in cand if v >= bestv - 1e-9),
                            key=lambda p: (p[0] - cur[0]) ** 2 + (p[1] - cur[1]) ** 2)
                wps[i]["x"], wps[i]["y"] = bestp
                wps[i]["clearance"] = round(bestv, 2)
                moved += 1
        if verbose and moved:
            print("   微调：挪了 %d 个点" % moved)
        if not moved:
            break
    if verbose:
        print("   微调：点数 %d（不增点）" % n0)
    return wps


def worst_seg(ent, dt, wps):
    rows = []
    for i, (a, b) in enumerate(zip(wps, wps[1:])):
        cl, at = seg_min_clearance(ent, dt, (a["x"], a["y"]), (b["x"], b["y"]))
        rows.append((cl, i, at))
    rows.sort()
    return rows[0]


def try_split(ent, dt, wps, want=0.33, verbose=True):
    """最窄那段如果还不够宽，就在它中间插一个点再优化；只有真的变好才保留。"""
    cl, i, at = worst_seg(ent, dt, wps)
    if cl >= want:
        return wps
    A = (wps[i]["x"], wps[i]["y"])
    B = (wps[i + 1]["x"], wps[i + 1]["y"])
    mid = (round((A[0] + B[0]) / 2, 3), round((A[1] + B[1]) / 2, 3))
    trial = wps[:i + 1] + [{"x": mid[0], "y": mid[1], "clearance": round(cl, 2)}] + wps[i + 1:]
    trial = refine(ent, dt, trial, verbose=False)
    nw = worst_seg(ent, dt, trial)[0]
    if nw > cl + 0.005:
        if verbose:
            print("   最窄那段中间插一个点：%.2f → %.2f m" % (cl, nw))
        return trial
    return wps


def repair(src, dst, drops, thr, verbose=True):
    ent = S.load_map(src, fresh=True)
    ann = S.load_anno(src)
    dt = S.ensure_dt(ent)
    wps = [dict(p) for p in ann["waypoints"]]
    for k in sorted(drops, reverse=True):
        if 1 <= k <= len(wps):
            if verbose:
                print("   删掉手滑点 %d (%.2f, %.2f)" % (k, wps[k - 1]["x"], wps[k - 1]["y"]))
            wps.pop(k - 1)

    # 逐段体检 + 修
    fixed = [wps[0]]
    for a, b in zip(wps, wps[1:]):
        A = (a["x"], a["y"])
        B = (b["x"], b["y"])
        cl, wp = seg_min_clearance(ent, dt, A, B)
        if cl >= 0.30:
            fixed.append(b)
            continue
        if verbose:
            print("   第 (%s) 段太窄：直线最窄 %.2f m @ (%.2f, %.2f) → 重排"
                  % ("%.2f,%.2f" % A, cl, wp[0], wp[1]))
        interior = plan_corridor(ent, dt, A, B, thr)
        if interior is None:
            n = 0
            for t in (0.28, 0.25, 0.20, 0.15, 0.05):
                interior = plan_corridor(ent, dt, A, B, t)
                if interior is not None:
                    if verbose:
                        print("     !! 0.31 走不通，退到 %.2f m 才通（这条路要小心）" % t)
                    break
        if interior is None:
            if verbose:
                print("     !! 这一段完全走不通，只好保持原样")
            fixed.append(b)
            continue
        for p in interior:
            fixed.append({"x": p[0], "y": p[1],
                          "clearance": round(S.clearance_m(ent, p[0], p[1])["clearance"] or 0, 2)})
        fixed.append(b)
    ann["waypoints"] = try_split(ent, dt, refine(ent, dt, fixed, verbose=verbose), verbose=verbose)
    ann["note"] = (ann.get("note") or "") + " [路线已修：窄处重排]"

    # 落盘成新图（图 + yaml + 标注一起复制）
    for suffix, srcp in ((".pgm", S.map_pgm(src)), (".yaml", S.map_yaml(src))):
        d = os.path.join(S.MAPS_DIR, S.safe_name(dst) + suffix)
        if not os.path.isfile(d):
            shutil.copy2(srcp, d)
    S.save_anno(dst, ann)
    if verbose:
        print("   → 新图 %s：路径点 %d 个" % (dst, len(fixed)))
    return dst, fixed


def main():
    want = sys.argv[1:]
    for src, (dst, drops, thr) in PLAN.items():
        if want and src not in want:
            continue
        print("== %s → %s" % (src, dst))
        d, fixed = repair(src, dst, drops, thr)
        ent = S.load_map(d, fresh=True)
        dt = S.ensure_dt(ent)
        worst, bad = 1e9, 0
        for a, b in zip(fixed, fixed[1:]):
            cl, wp = seg_min_clearance(ent, dt, (a["x"], a["y"]), (b["x"], b["y"]))
            worst = min(worst, cl)
            if cl < 0.30:
                bad += 1
                print("     还有窄段 %.2f m @ (%.2f,%.2f)" % (cl, wp[0], wp[1]))
        total = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(fixed, fixed[1:]))
        print("   修完：%d 段，总长 %.2f m，全程最窄 %.2f m，<0.30 的段 %d 段\n"
              % (len(fixed) - 1, total, worst, bad))


if __name__ == "__main__":
    main()
