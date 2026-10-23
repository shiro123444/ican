# -*- coding: utf-8 -*-
"""赛道余量体检：沿 27 点折线看 DT 余量，并算每个拐角用不同半径圆滑后还剩多少余量。

用法: python route_profile.py [test_map_run]
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import serve as S


def clr(ent, dt, x, y):
    w, h, res = ent["w"], ent["h"], ent["res"]
    ox, oy = ent["origin"]
    c = int(round((x - ox) / res))
    r = int(round(h - (y - oy) / res))
    if not (0 <= c < w and 0 <= r < h):
        return None, None
    return dt[r * w + c] * res, ent["data"][r * w + c]


def arc_points(a, b, c, R, step=0.02):
    """a-b-c 拐角，用半径 R 的圆滑（切两段），返回弧上的点。半径不够就返回 None。"""
    v1 = (b[0] - a[0], b[1] - a[1])
    v2 = (c[0] - b[0], c[1] - b[1])
    L1 = math.hypot(*v1)
    L2 = math.hypot(*v2)
    if L1 < 1e-6 or L2 < 1e-6:
        return None
    u1 = (v1[0] / L1, v1[1] / L1)
    u2 = (v2[0] / L2, v2[1] / L2)
    cosv = max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1]))
    ang = math.acos(cosv)          # 偏转角
    if ang < 1e-3:
        return None
    T = R * math.tan(ang / 2.0)    # 切线长
    if T > L1 * 0.98 or T > L2 * 0.98:
        return None
    p0 = (b[0] - u1[0] * T, b[1] - u1[1] * T)
    p1 = (b[0] + u2[0] * T, b[1] + u2[1] * T)
    # 圆心在角平分线上
    cross = u1[0] * u2[1] - u1[1] * u2[0]
    sgn = 1.0 if cross > 0 else -1.0      # 左转为 +1
    # 法向（从 p0 指向圆心）
    n0 = (-u1[1] * sgn, u1[0] * sgn)
    cx, cy = p0[0] + n0[0] * R, p0[1] + n0[1] * R
    a0 = math.atan2(p0[1] - cy, p0[0] - cx)
    a1 = math.atan2(p1[1] - cy, p1[0] - cx)
    # 沿较短方向扫
    da = (a1 - a0)
    while da > math.pi:
        da -= 2 * math.pi
    while da < -math.pi:
        da += 2 * math.pi
    n = max(4, int(abs(da) * R / step))
    return [(cx + R * math.cos(a0 + da * k / n), cy + R * math.sin(a0 + da * k / n))
            for k in range(n + 1)]


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "test_map_run"
    ent = S.load_map(name, fresh=True)
    dt = S.ensure_dt(ent)
    wps = S.load_anno(name)["waypoints"]
    pts = [(p["x"], p["y"]) for p in wps]
    print("路线 %s：%d 点" % (name, len(pts)))

    # 1) 沿折线采样
    samples = []
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(L / 0.03))
        for k in range(n + 1):
            t = k / n
            x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
            c, cell = clr(ent, dt, x, y)
            samples.append((c, x, y, i, cell))

    ok = [s for s in samples if s[0] is not None]
    print("最窄 5 处：")
    picked = []
    for c, x, y, seg, cell in sorted(ok):
        if any(math.hypot(x - p[0], y - p[1]) < 0.30 for p in picked):
            continue
        picked.append((x, y))
        # 最近的航点与转角
        best = min(range(len(pts)), key=lambda j: math.hypot(pts[j][0] - x, pts[j][1] - y))
        if 0 < best < len(pts) - 1:
            u1 = (pts[best][0] - pts[best - 1][0], pts[best][1] - pts[best - 1][1])
            u2 = (pts[best + 1][0] - pts[best][0], pts[best + 1][1] - pts[best][1])
            ang = math.degrees(math.acos(max(-1, min(1, (u1[0] * u2[0] + u1[1] * u2[1]) /
                                                  (math.hypot(*u1) * math.hypot(*u2))))))
        else:
            ang = float("nan")
        print("  余量 %.2f m @ (%+.2f,%+.2f) 段%d 最近航点%d 转角%.0f° cell=%s"
              % (c, x, y, seg, best, ang, cell))
        if len(picked) >= 5:
            break

    # 2) 每个拐角用不同半径圆滑后的余量
    print("\n拐角圆滑余量（原始折线 → 半径 R 的弧）：")
    print(" 拐点  转角   原余量    R=0.25  R=0.30  R=0.35  R=0.45  R=0.60")
    for i in range(1, len(pts) - 1):
        a, b, c = pts[i - 1], pts[i], pts[i + 1]
        u1 = (b[0] - a[0], b[1] - a[1])
        u2 = (c[0] - b[0], c[1] - b[1])
        L1 = math.hypot(*u1)
        L2 = math.hypot(*u2)
        ang = math.degrees(math.acos(max(-1, min(1, (u1[0] * u2[0] + u1[1] * u2[1]) / (L1 * L2)))))
        if ang < 10:
            continue
        base, _ = clr(ent, dt, *b)
        row = []
        for R in (0.25, 0.30, 0.35, 0.45, 0.60):
            arc = arc_points(a, b, c, R)
            if arc is None:
                row.append("   --  ")
                continue
            vals = [clr(ent, dt, x, y)[0] for x, y in arc]
            vals = [v for v in vals if v is not None]
            row.append(("%5.2f" % min(vals)) if vals else "  --  ")
        print("  %2d  %5.1f°  %5.2f   %s" % (i, ang, base if base is not None else -1, "  ".join(row)))


if __name__ == "__main__":
    main()
