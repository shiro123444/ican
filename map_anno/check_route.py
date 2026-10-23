#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""路线体检：把标注出来的路线对着底图核一遍，并画一张预览图。

用法:
    python check_route.py                # 体检所有有标注的图
    python check_route.py test_map       # 只看某几张

输出:
    终端报告
    out/路线_<图名>.png   （底图上画出路线走向、起终点、各类型标注）

复用 serve.py 的 PGM/距离变换/渲染，不额外依赖。
"""
import json
import math
import os
import struct
import sys
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import serve as S  # noqa: E402

OUT_DIR = os.path.join(S.APP_DIR, "out")

BLUE = (57, 100, 254)
GREEN = (22, 163, 74)
RED = (220, 38, 38)
ORANGE = (249, 115, 22)
DARKRED = (153, 27, 27)
AMBER = (217, 119, 6)
INK = (15, 17, 21)

DIG = {
    "0": ["111", "101", "101", "101", "111"],
    "1": [" 1 ", "11 ", " 1 ", " 1 ", "111"],
    "2": ["111", "  1", "111", "1  ", "111"],
    "3": ["111", "  1", "111", "  1", "111"],
    "4": ["101", "101", "111", "  1", "  1"],
    "5": ["111", "1  ", "111", "  1", "111"],
    "6": ["111", "1  ", "111", "101", "111"],
    "7": ["111", "  1", "  1", "  1", "  1"],
    "8": ["111", "101", "111", "101", "111"],
    "9": ["111", "101", "111", "  1", "111"],
}


# ---------------------------------------------------------------- 基础换算
def w2rc(ent, x, y):
    """世界坐标 -> (行, 列)，与 serve.clearance_m 一致。"""
    w, h, res, ox, oy = ent["w"], ent["h"], ent["res"], ent["origin"][0], ent["origin"][1]
    r = int(round(h - (y - oy) / res))
    c = int(round((x - ox) / res))
    return r, c


def cell(ent, x, y):
    w, h = ent["w"], ent["h"]
    r, c = w2rc(ent, x, y)
    if not (0 <= r < h and 0 <= c < w):
        return None, None
    return r * w + c, ent["data"][r * w + c]


def clr_at(ent, dt, x, y):
    i, v = cell(ent, x, y)
    if i is None:
        return None, None
    return dt[i] * ent["res"], v


def dist_pt_seg(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    L2 = dx * dx + dy * dy
    if L2 <= 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / L2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def seg_cross(a, b, c, d):
    def o(p, q, r):
        v = (q[1] - p[1]) * (r[0] - q[0]) - (q[0] - p[0]) * (r[1] - q[1])
        return 0 if abs(v) < 1e-12 else (1 if v > 0 else 2)

    def on(p, q, r):
        return (min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9 and
                min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9)

    o1, o2, o3, o4 = o(a, b, c), o(a, b, d), o(c, d, a), o(c, d, b)
    if o1 != o2 and o3 != o4:
        return True
    return ((o1 == 0 and on(a, c, b)) or (o2 == 0 and on(a, d, b)) or
            (o3 == 0 and on(c, a, d)) or (o4 == 0 and on(c, b, d)))


# ---------------------------------------------------------------- PNG 读写
def decode_png(png):
    assert png[:8] == b"\x89PNG\r\n\x1a\n"
    i, w, h, idat = 8, 0, 0, b""
    while i < len(png):
        ln = struct.unpack(">I", png[i:i + 4])[0]
        tag = png[i + 4:i + 8]
        body = png[i + 8:i + 8 + ln]
        i += 12 + ln
        if tag == b"IHDR":
            w, h = struct.unpack(">II", body[:8])
        elif tag == b"IDAT":
            idat += body
    raw = zlib.decompress(idat)
    stride = w * 3
    rgb = bytearray(w * h * 3)
    for y in range(h):
        o = y * (stride + 1)
        rgb[y * stride:(y + 1) * stride] = raw[o + 1:o + 1 + stride]
    return w, h, rgb


def put(rgb, W, H, x, y, col, rad=1):
    if rad <= 0:
        if 0 <= x < W and 0 <= y < H:
            o = (y * W + x) * 3
            rgb[o:o + 3] = bytes(col)
        return
    r2 = rad * rad + 0.5
    for dy in range(-rad, rad + 1):
        for dx in range(-rad, rad + 1):
            if dx * dx + dy * dy > r2:
                continue
            xx, yy = x + dx, y + dy
            if 0 <= xx < W and 0 <= yy < H:
                o = (yy * W + xx) * 3
                rgb[o:o + 3] = bytes(col)


def draw_line(rgb, W, H, p0, p1, col, rad=1):
    n = int(max(abs(p1[0] - p0[0]), abs(p1[1] - p0[1]))) + 1
    for k in range(n + 1):
        t = k / n
        put(rgb, W, H, int(round(p0[0] + (p1[0] - p0[0]) * t)),
            int(round(p0[1] + (p1[1] - p0[1]) * t)), col, rad)


def draw_num(rgb, W, H, x, y, n, col):
    s = str(n)
    for k, ch in enumerate(s):
        f = DIG.get(ch)
        if not f:
            continue
        for ry in range(5):
            for rx in range(3):
                if f[ry][rx] != " ":
                    put(rgb, W, H, x + (k * 4 + rx), y + ry, col, 0)


# ---------------------------------------------------------------- 体检
def analyze(name, verbose=True):
    ent = S.load_map(name, fresh=True)
    ann = S.load_anno(name)
    if ent is None:
        return {"name": name, "err": "没有这张图"}
    dt = S.ensure_dt(ent)
    res = ent["res"]
    wps = ann.get("waypoints") or []
    road = ann.get("roadblocks") or []
    baf = ann.get("baffles") or []
    tls = ann.get("traffic_lights") or []
    cw = ann.get("crosswalks") or []

    rep = {"name": name, "n": len(wps), "len": 0.0, "worst": [], "flags": []}
    if len(wps) < 2:
        if verbose:
            print("%-16s 路径点 %d 个，太少，没法体检" % (name, len(wps)))
        return rep

    # 逐段采样
    step = 0.03
    samples = []
    for a, b in zip(wps, wps[1:]):
        dx, dy = b["x"] - a["x"], b["y"] - a["y"]
        L = math.hypot(dx, dy)
        rep["len"] += L
        n = max(1, int(L / step))
        for k in range(n + 1):
            t = k / n
            x, y = a["x"] + dx * t, a["y"] + dy * t
            cl, v = clr_at(ent, dt, x, y)
            samples.append({"x": x, "y": y, "cl": cl, "cell": v, "seg": (a, b)})

    bad30 = [s for s in samples if s["cl"] is not None and s["cl"] < 0.30]
    bad18 = [s for s in samples if s["cl"] is not None and s["cl"] < 0.18]
    obs = [s for s in samples if s["cell"] == 0]
    unk = [s for s in samples if s["cell"] == 205]
    out = [s for s in samples if s["cell"] is None]
    rep["min"] = min((s["cl"] for s in samples if s["cl"] is not None), default=None)
    rep["bad30"] = len(bad30)
    rep["bad18"] = len(bad18)
    rep["obs"] = len(obs)
    rep["unk"] = len(unk)
    rep["out"] = len(out)

    # 最窄的几处（去重：同一个小区域只报一次）
    worst = sorted([s for s in samples if s["cl"] is not None], key=lambda s: s["cl"])
    picked = []
    for s in worst:
        if all(math.hypot(s["x"] - p["x"], s["y"] - p["y"]) > 0.35 for p in picked):
            picked.append(s)
        if len(picked) >= 5:
            break
    rep["worst"] = picked

    # 转弯
    turns = []
    for i in range(1, len(wps) - 1):
        a, b, c = wps[i - 1], wps[i], wps[i + 1]
        v1 = (b["x"] - a["x"], b["y"] - a["y"])
        v2 = (c["x"] - b["x"], c["y"] - b["y"])
        L1 = math.hypot(*v1)
        L2 = math.hypot(*v2)
        if L1 < 1e-6 or L2 < 1e-6:
            continue
        cosv = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (L1 * L2)))
        turns.append({"i": i, "deg": math.degrees(math.acos(cosv)), "pt": b,
                      "L1": L1, "L2": L2})
    rep["turns"] = turns

    # 闭合
    a, b = wps[-1], wps[0]
    rep["gap"] = math.hypot(b["x"] - a["x"], b["y"] - a["y"])

    # 与各标注的最小距离 + 挡板是否被压
    def min_to(pts_label, gx, gy):
        best, bp = 1e18, None
        for s in samples:
            d = math.hypot(s["x"] - gx, s["y"] - gy)
            if d < best:
                best, bp = d, s
        return best, bp

    rep["d_road"] = []
    for o in road:
        d, s = min_to("road", o["x"], o["y"])
        rep["d_road"].append((d, o, s))
    rep["d_tls"] = []
    for o in tls:
        d, s = min_to("tls", o["x"], o["y"])
        rep["d_tls"].append((d, o, s))
    rep["d_cw"] = []
    for o in cw:
        best, bp = 1e18, None
        for s in samples:
            d = dist_pt_seg(s["x"], s["y"], o["x1"], o["y1"], o["x2"], o["y2"])
            if d < best:
                best, bp = d, s
        rep["d_cw"].append((best, o))
    rep["d_baf"] = []
    rep["cross_baf"] = []
    for o in baf:
        best, bp = 1e18, None
        for s in samples:
            d = dist_pt_seg(s["x"], s["y"], o["x1"], o["y1"], o["x2"], o["y2"])
            if d < best:
                best, bp = d, s
        rep["d_baf"].append((best, o))
        hit = False
        for a2, b2 in zip(wps, wps[1:]):
            if seg_cross((a2["x"], a2["y"]), (b2["x"], b2["y"]), (o["x1"], o["y1"]), (o["x2"], o["y2"])):
                hit = True
        rep["cross_baf"].append(hit)

    # ------------------------------------------------------------ 画预览
    try:
        scale = 3
        bg = S.render_png(ent, scale=scale, tint=True, grid=True)
        W, H, rgb = decode_png(bg)

        def P(x, y):
            r, c = w2rc(ent, x, y)
            return c * scale + scale // 2, r * scale + scale // 2

        for o, hit in zip(baf, rep["cross_baf"]):
            draw_line(rgb, W, H, P(o["x1"], o["y1"]), P(o["x2"], o["y2"]),
                      DARKRED if hit else RED, 4)
        for o in cw:
            draw_line(rgb, W, H, P(o["x1"], o["y1"]), P(o["x2"], o["y2"]), AMBER, 3)
        for o in road:
            px, py = P(o["x"], o["y"])
            put(rgb, W, H, px, py, ORANGE, 5)
            put(rgb, W, H, px, py, INK, 2)
        for o in tls:
            px, py = P(o["x"], o["y"])
            put(rgb, W, H, px, py, RED, 5)
            put(rgb, W, H, px, py, (255, 255, 255), 2)

        for a, b in zip(wps, wps[1:]):
            draw_line(rgb, W, H, P(a["x"], a["y"]), P(b["x"], b["y"]), BLUE, 2)

        # 方向箭头（每 3 段一个）
        for k in range(0, len(wps) - 1, 3):
            a, b = wps[k], wps[k + 1]
            x0, y0 = P(a["x"], a["y"])
            x1, y1 = P(b["x"], b["y"])
            ang = math.atan2(y1 - y0, x1 - x0)
            mid = ((x0 + x1) / 2, (y0 + y1) / 2)
            for off in (2.55, -2.55):
                put(rgb, W, H, int(mid[0] + 9 * math.cos(ang + off)),
                    int(mid[1] + 9 * math.sin(ang + off)), BLUE, 2)

        for i, o in enumerate(wps):
            px, py = P(o["x"], o["y"])
            col = GREEN if i == 0 else (RED if i == len(wps) - 1 else BLUE)
            put(rgb, W, H, px, py, (255, 255, 255), 4)
            put(rgb, W, H, px, py, col, 3)
            draw_num(rgb, W, H, px + 6, py - 8, i + 1, INK)

        os.makedirs(OUT_DIR, exist_ok=True)
        path = os.path.join(OUT_DIR, "路线_%s.png" % name)
        with open(path, "wb") as fh:
            fh.write(S.png_bytes(W, H, bytes(rgb)))
        rep["preview"] = path
    except Exception as e:  # 画图失败不影响报告
        rep["preview"] = None
        rep["preview_err"] = str(e)

    if verbose:
        print("=" * 74)
        print("%s   路径点 %d · 挡板 %d · 路障 %d · 红绿灯 %d · 斑马线 %d"
              % (name, len(wps), len(baf), len(road), len(tls), len(cw)))
        print("  路线总长      %.2f m（%d 段）" % (rep["len"], len(wps) - 1))
        print("  首尾距离      %.2f m%s" % (rep["gap"], "  → 基本闭环" if rep["gap"] <= 0.9 else ""))
        print("  全路线最窄    %.2f m" % (rep["min"] if rep["min"] is not None else -1))
        print("  余量<0.30 的采样点 %d 个 / 共 %d（%.1f%%）"
              % (len(bad30), len(samples), 100.0 * len(bad30) / len(samples)))
        print("  余量<0.18 的采样点 %d 个（车过不去的）" % len(bad18))
        print("  压在障碍格上 %d 个 · 压在未知格上 %d 个 · 出界 %d 个"
              % (len(obs), len(unk), len(out)))
        if picked:
            print("  最窄的几处:")
            for s in picked:
                print("     (%.2f, %.2f)  余量 %.2f m   %s"
                      % (s["x"], s["y"], s["cl"],
                         "在障碍里" if s["cell"] == 0 else ("未知格" if s["cell"] == 205 else "")))
        sharp = [t for t in turns if t["deg"] > 45]
        if sharp:
            print("  拐得太急的点（>45°）:")
            for t in sharp:
                print("     第 %d 个 (%.2f, %.2f)  转角 %.0f°   两边段长 %.2f / %.2f"
                      % (t["i"] + 1, t["pt"]["x"], t["pt"]["y"], t["deg"], t["L1"], t["L2"]))
        else:
            print("  转角     全部 ≤45°（最陡 %.0f°）"
                  % (max((t["deg"] for t in turns), default=0)))
        for d, o, s in rep["d_road"]:
            print("  离路障 (%.2f, %.2f) 最近 %.2f m  在该点 (%.2f, %.2f)"
                  % (o["x"], o["y"], d, s["x"], s["y"]))
        for d, o, s in rep["d_tls"]:
            print("  离红绿灯 (%.2f, %.2f) 最近 %.2f m" % (o["x"], o["y"], d))
        for d, o in rep["d_cw"]:
            print("  离斑马线 [(%.2f,%.2f)-(%.2f,%.2f)] 最近 %.2f m"
                  % (o["x1"], o["y1"], o["x2"], o["y2"], d))
        for (d, o), hit in zip(rep["d_baf"], rep["cross_baf"]):
            print("  离挡板 [(%.2f,%.2f)-(%.2f,%.2f)] 最近 %.2f m%s"
                  % (o["x1"], o["y1"], o["x2"], o["y2"], d,
                     "   ** 路线穿过这条挡板！**" if hit else ""))
        if rep.get("preview"):
            print("  预览图        %s" % rep["preview"])
        elif rep.get("preview_err"):
            print("  预览图        失败: %s" % rep["preview_err"])
    return rep


def main():
    names = sys.argv[1:]
    if not names:
        names = [m["name"] for m in S.list_maps() if m.get("anno")]
    if not names:
        print("没有带标注的图")
        return
    reps = [analyze(n) for n in names]
    ok = [r for r in reps if r.get("n", 0) >= 2]
    if len(ok) > 1:
        print("=" * 74)
        print("对比")
        for r in ok:
            print("  %-16s 点 %2d · 长 %.2f m · 最窄 %.2f m · <0.30 的 %d 个"
                  % (r["name"], r["n"], r["len"], r["min"] if r["min"] is not None else -1, r["bad30"]))
        a, b = ok[0], ok[1]
        print("  两张图的挡板是否一致: %s" % ("是" if len(a.get("d_baf", [])) == len(b.get("d_baf", [])) else "否"))
        print("  路障数量: %s=%d, %s=%d" % (a["name"], len(a.get("d_road", [])), b["name"], len(b.get("d_road", []))))


if __name__ == "__main__":
    main()
