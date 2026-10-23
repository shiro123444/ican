#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 27 点折线在拐角处圆弧化，输出 raw / smooth 两版 CSV，并做余量体检。

用法:
    python route_smooth.py test_map_run
    python route_smooth.py test_map_run --delta-design 18 --min-clearance 0.30
    python route_smooth.py test_map_run --radius 0.80

输出:
    out/<name>_raw.csv
    out/<name>_smooth.csv
    out/<name>_smooth_report.json
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import ackermann as AK  # noqa: E402
import serve as S       # noqa: E402


def turn_of(a, b, c):
    """返回 (转角弧度, 方向 +1 左 / -1 右, L1, L2)。"""
    v1 = (b[0] - a[0], b[1] - a[1])
    v2 = (c[0] - b[0], c[1] - b[1])
    L1 = math.hypot(*v1)
    L2 = math.hypot(*v2)
    if L1 < 1e-6 or L2 < 1e-6:
        return 0.0, 0, L1, L2
    cross = v1[0] * v2[1] - v1[1] * v2[0]
    dot = v1[0] * v2[0] + v1[1] * v2[1]
    ang = math.atan2(cross, dot)       # (-pi, pi)，左转为正
    return abs(ang), (1 if ang > 0 else -1), L1, L2


def arc_geometry(a, b, c, R, delta, sign):
    """a-b-c 拐角，半径 R 的圆弧。返回 (p0, p1, arc_pts, T) 或 None。"""
    if R <= 0 or delta <= 1e-6:
        return None
    if delta >= math.radians(179.0):
        return None
    v1 = (b[0] - a[0], b[1] - a[1])
    v2 = (c[0] - b[0], c[1] - b[1])
    L1 = math.hypot(*v1)
    L2 = math.hypot(*v2)
    if L1 < 1e-6 or L2 < 1e-6:
        return None
    u1 = (v1[0] / L1, v1[1] / L1)
    u2 = (v2[0] / L2, v2[1] / L2)
    T = R * math.tan(delta / 2.0)
    if T > L1 * 0.98 or T > L2 * 0.98:
        return None
    p0 = (b[0] - u1[0] * T, b[1] - u1[1] * T)
    p1 = (b[0] + u2[0] * T, b[1] + u2[1] * T)

    # 左转圆心在行进方向左侧；右转在右侧
    if sign > 0:
        n = (-u1[1], u1[0])
    else:
        n = (u1[1], -u1[0])
    cx, cy = p0[0] + n[0] * R, p0[1] + n[1] * R
    a0 = math.atan2(p0[1] - cy, p0[0] - cx)
    a1 = math.atan2(p1[1] - cy, p1[0] - cx)
    da = AK.wrap(a1 - a0)
    # 圆弧方向必须和转向一致
    if sign > 0 and da < 0:
        da += 2.0 * math.pi
    elif sign < 0 and da > 0:
        da -= 2.0 * math.pi
    if abs(da) > math.pi + 1e-6:
        return None
    nstep = max(4, int(abs(da) * R / 0.02))
    arc = [(cx + R * math.cos(a0 + da * k / nstep),
            cy + R * math.sin(a0 + da * k / nstep))
           for k in range(nstep + 1)]
    return p0, p1, arc, T


def choose_radii(pts, radii, delta, min_turn_rad, rmin, max_iter=80):
    """按相邻段长度分配切线，返回 (T_list, bad_segments, too_small)。

    半径不能低于 Rmin；如果缩到 Rmin 还放不下，记到 bad_segments，
    由调用方判定这条 smooth 路线不可行。
    """
    n = len(pts)
    T = [0.0] * n
    for i in range(1, n - 1):
        if delta[i] >= min_turn_rad:
            T[i] = radii[i] * math.tan(delta[i] / 2.0)

    # 每段：T[i] + T[i+1] 不能超过段长；否则按比例缩小相邻半径
    for _ in range(max_iter):
        changed = False
        for i in range(n - 1):
            L = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            s = T[i] + T[i + 1]
            if s <= L * 0.95 or s < 1e-9:
                continue
            f = (L * 0.95) / s
            for j in (i, i + 1):
                if j <= 0 or j >= n - 1:
                    continue
                if delta[j] < min_turn_rad:
                    continue
                radii[j] = max(rmin, radii[j] * f)
                T[j] = radii[j] * math.tan(delta[j] / 2.0)
            changed = True
        if not changed:
            break

    too_small = []
    for i in range(1, n - 1):
        if delta[i] >= min_turn_rad and radii[i] < rmin - 1e-6:
            too_small.append(i)
            radii[i] = rmin
            T[i] = radii[i] * math.tan(delta[i] / 2.0)

    # 检查和是否还有段放不下
    bad = []
    for i in range(n - 1):
        L = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        if T[i] + T[i + 1] > L * 0.951 + 1e-9:
            bad.append(i)
    return T, bad, too_small


def build_smooth(pts, radii, delta, min_turn_rad):
    n = len(pts)
    out = [pts[0]]
    for i in range(1, n - 1):
        if delta[i] < min_turn_rad or radii[i] <= 1e-9:
            out.append(pts[i])
            continue
        g = arc_geometry(pts[i - 1], pts[i], pts[i + 1], radii[i],
                         delta[i], 1 if _sign(pts, i) > 0 else -1)
        if g is None:
            out.append(pts[i])
            continue
        p0, p1, arc, _ = g
        out.append(p0)
        for q in arc[1:]:
            out.append(q)
        out.append(p1)
    out.append(pts[-1])
    # 去掉连续重合点
    clean = []
    for q in out:
        if clean and math.hypot(q[0] - clean[-1][0], q[1] - clean[-1][1]) < 1e-6:
            continue
        clean.append((float(q[0]), float(q[1])))
    return clean


def _sign(pts, i):
    a, b, c = pts[i - 1], pts[i], pts[i + 1]
    v1 = (b[0] - a[0], b[1] - a[1])
    v2 = (c[0] - b[0], c[1] - b[1])
    return 1 if v1[0] * v2[1] - v1[1] * v2[0] > 0 else -1


def clearance_scan(ent, pts, step=0.03):
    """沿折线采样，返回 (min_clearance, at, bad_count, samples)。"""
    dt = S.ensure_dt(ent)
    res, w, h = ent["res"], ent["w"], ent["h"]
    ox, oy = ent["origin"]
    gmin, gat, bad, ns = None, None, 0, 0
    for a, b in zip(pts, pts[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(L / step))
        for k in range(n + 1):
            t = k / n
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            for xx, yy in ((x, y),):
                c = int(round((xx - ox) / res))
                r = int(round(h - (yy - oy) / res))
                if not (0 <= c < w and 0 <= r < h):
                    cl = -1.0
                else:
                    cl = dt[r * w + c] * res
                ns += 1
                if cl < 0.30:
                    bad += 1
                if gmin is None or cl < gmin:
                    gmin, gat = cl, (round(xx, 2), round(yy, 2))
    return gmin, gat, bad, ns


def analyze(name, delta_design_deg, min_clearance, radius_pref, min_turn_deg,
            out_dir):
    ent = S.load_map(name, fresh=True)
    if ent is None:
        raise SystemExit("没有地图 %s" % name)
    ann = S.load_anno(name)
    wps = ann.get("waypoints") or []
    if len(wps) < 2:
        raise SystemExit("%s 的路径点不足" % name)
    pts = [(float(p["x"]), float(p["y"])) for p in wps]
    n = len(pts)
    delta = [0.0] * n
    signs = [0] * n
    for i in range(1, n - 1):
        d, sgn, _, _ = turn_of(pts[i - 1], pts[i], pts[i + 1])
        delta[i] = d
        signs[i] = sgn

    rmin = AK.rmin_from_delta(AK.load_params()["wheelbase_m"], delta_design_deg)
    r0 = max(rmin, radius_pref) if radius_pref > 0 else rmin
    radii = [0.0] * n
    for i in range(1, n - 1):
        if delta[i] >= math.radians(min_turn_deg):
            radii[i] = r0
    T, bad_segments, too_small = choose_radii(
        pts, radii, delta, math.radians(min_turn_deg), rmin)
    smooth = build_smooth(pts, radii, delta, math.radians(min_turn_deg))

    raw_min, raw_at, raw_bad, raw_n = clearance_scan(ent, pts)
    sm_min, sm_at, sm_bad, sm_n = clearance_scan(ent, smooth)

    # 每个拐角的圆弧余量
    arcs = []
    for i in range(1, n - 1):
        if delta[i] < math.radians(min_turn_deg) or radii[i] <= 1e-9:
            continue
        g = arc_geometry(pts[i - 1], pts[i], pts[i + 1], radii[i],
                         delta[i], signs[i])
        if g is None:
            arcs.append({"i": i, "deg": math.degrees(delta[i]),
                         "R": round(radii[i], 3), "T": None,
                         "min_clearance": None, "ok": False,
                         "why": "arc_geometry_none"})
            continue
        _, _, arc, tang = g
        amin = None
        for x, y in arc:
            cl = S.clearance_m(ent, x, y).get("clearance")
            if cl is not None and (amin is None or cl < amin):
                amin = cl
        arcs.append({"i": i, "deg": round(math.degrees(delta[i]), 1),
                     "R": round(radii[i], 3), "T": round(tang, 3),
                     "min_clearance": round(amin, 2) if amin is not None else None,
                     "ok": amin is not None and amin >= min_clearance})

    feasible = (not bad_segments and not too_small and
                sm_min is not None and sm_min >= min_clearance and
                all(a.get("ok") for a in arcs))
    report = {
        "name": name,
        "n_raw": n,
        "len_raw": round(sum(math.hypot(pts[i + 1][0] - pts[i][0],
                                        pts[i + 1][1] - pts[i][1])
                             for i in range(n - 1)), 3),
        "n_smooth": len(smooth),
        "len_smooth": round(sum(math.hypot(smooth[i + 1][0] - smooth[i][0],
                                           smooth[i + 1][1] - smooth[i][1])
                                for i in range(len(smooth) - 1)), 3),
        "delta_design_deg": delta_design_deg,
        "rmin": round(rmin, 3),
        "min_clearance_req": min_clearance,
        "raw": {"min_clearance": round(raw_min, 2) if raw_min is not None else None,
                "at": raw_at, "bad_samples": raw_bad, "samples": raw_n},
        "smooth": {"min_clearance": round(sm_min, 2) if sm_min is not None else None,
                   "at": sm_at, "bad_samples": sm_bad, "samples": sm_n},
        "bad_segments": bad_segments,
        "too_small_radii": too_small,
        "arcs": arcs,
        "feasible": bool(feasible),
    }

    os.makedirs(out_dir, exist_ok=True)
    raw_csv = os.path.join(out_dir, "%s_raw.csv" % name)
    sm_csv = os.path.join(out_dir, "%s_smooth.csv" % name)
    rep_json = os.path.join(out_dir, "%s_smooth_report.json" % name)
    AK.save_route_csv(raw_csv, pts)
    AK.save_route_csv(sm_csv, smooth)
    with open(rep_json, "w", encoding="utf-8") as fh:
        json.dump(report, fh, ensure_ascii=False, indent=1)
    return report, raw_csv, sm_csv, rep_json


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name", nargs="?", default="test_map_run")
    ap.add_argument("--delta-design", type=float, default=18.0,
                    help="设计用最大前轮角（度），默认 18° 保守")
    ap.add_argument("--min-clearance", type=float, default=0.30)
    ap.add_argument("--radius", type=float, default=0.0,
                    help="圆弧半径；0=用 Rmin，给更大的值会尝试更大半径")
    ap.add_argument("--min-turn-deg", type=float, default=5.0)
    ap.add_argument("--out-dir", default=os.path.join(HERE, "out"))
    a = ap.parse_args()

    rep, raw_csv, sm_csv, rep_json = analyze(
        a.name, a.delta_design, a.min_clearance, a.radius,
        a.min_turn_deg, a.out_dir)

    print("路线 %s：raw %d 点 %.2f m → smooth %d 点 %.2f m"
          % (a.name, rep["n_raw"], rep["len_raw"],
             rep["n_smooth"], rep["len_smooth"]))
    print("设计 δmax=%.1f° → Rmin=%.3f m；余量阈值 %.2f m"
          % (rep["delta_design_deg"], rep["rmin"], rep["min_clearance_req"]))
    print("raw    最窄 %.2f m @ %s（<阈值 %d 个采样）"
          % (rep["raw"]["min_clearance"], rep["raw"]["at"],
             rep["raw"]["bad_samples"]))
    print("smooth 最窄 %.2f m @ %s（<阈值 %d 个采样）"
          % (rep["smooth"]["min_clearance"], rep["smooth"]["at"],
             rep["smooth"]["bad_samples"]))
    print("\n拐角圆弧：")
    print(" 点  转角     R      T      弧上余量  OK")
    for x in rep["arcs"]:
        print(" %2d  %5.1f°  %5.3f  %5.3f  %s  %s"
              % (x["i"], x["deg"], x["R"],
                 x["T"] if x["T"] is not None else -1,
                 ("%.2f" % x["min_clearance"]) if x["min_clearance"] is not None else "??",
                 "✔" if x["ok"] else "✘"))
    print("\n可行: %s%s%s" % (
        "是" if rep["feasible"] else "否",
        "" if not rep["bad_segments"] else
        "（切线放不下的段: %s）" % rep["bad_segments"],
        "" if not rep.get("too_small_radii") else
        "（半径被压到 Rmin 以下: %s）" % rep["too_small_radii"]))
    print("写出:\n  %s\n  %s\n  %s" % (raw_csv, sm_csv, rep_json))
    return 0 if rep["feasible"] else 2


if __name__ == "__main__":
    sys.exit(main())
