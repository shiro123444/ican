#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""`ackermann.py` / `route_smooth.py` 的纯 PC 回归测试（不依赖 ROS）。"""
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import ackermann as AK          # noqa: E402
import route_smooth as RS       # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("  ✔ " if cond else "  ✘ ") + name + (("  " + detail) if detail else ""))
    if not cond:
        FAILS.append(name)


def main():
    p = AK.load_params(os.path.join(HERE, "car_params.json"))
    check("参数能读", abs(p["wheelbase_m"] - 0.26) < 1e-9)
    check("18° Rmin≈0.800", abs(AK.rmin_from_delta(0.26, 18.0) - 0.8002) < 1e-3)
    check("22° Rmin≈0.644", abs(AK.rmin_from_delta(0.26, 22.0) - 0.6435) < 1e-3)
    K18 = AK.k_from_delta(0.26, 18.0, 0.77)
    check("K18≈1.623", abs(K18 - 1.6230) < 1e-3, "%.4f" % K18)
    check("K·steer_max = κmax", abs(K18 * 0.77 - 1.2497) < 1e-3)

    # 直线局部投影：s 是绝对里程
    rt = AK.Route([(0, 0), (1, 0), (1, 1), (0, 1)])
    s, seg, off = rt.project(1.0, 0.5, seg_hint=0, s_hint=0.0, window=4)
    check("project 绝对里程", abs(s - 1.5) < 1e-6, "s=%.3f seg=%d" % (s, seg))
    check("project 横向误差", abs(off) < 1e-6, "off=%.4f" % off)
    check("Route.total", abs(rt.total - 3.0) < 1e-9, "%.3f" % rt.total)
    check("point_at 转角", max(abs(a - b) for a, b in zip(
        rt.point_at(1.5), (1.0, 0.5))) < 1e-9)

    # 控制符号：车在路线左边 → 往右打（负）
    line = AK.Route([(0.0, 0.0), (10.0, 0.0)])
    # 左偏时物理上要右转（κ<0）；舵量符号取决于 steer_sign
    sign = 1.0 if float(p.get("steer_sign", 1)) >= 0 else -1.0
    # 这一组只测「几何/符号」，把防摆死区关掉（死区行为在下面单独测）
    p_geo = dict(p)
    p_geo["alpha_deadband_deg"] = 0.0
    r_left = AK.follow_step(line, 0.0, 0.10, 0.0, s_hint=0.0, seg_hint=0,
                            params=p_geo, look=0.50, v_actual=0.15)
    check("左偏 → 负曲率", r_left["kappa"] < -1e-4,
          "κ=%+.3f" % r_left["kappa"])
    check("左偏 → 舵量方向对", sign * r_left["steer"] < -1e-4,
          "steer=%+.3f sign=%+.0f" % (r_left["steer"], sign))
    r_right = AK.follow_step(line, 0.0, -0.10, 0.0, s_hint=0.0, seg_hint=0,
                             params=p_geo, look=0.50, v_actual=0.15)
    check("右偏 → 正曲率", r_right["kappa"] > 1e-4,
          "κ=%+.3f" % r_right["kappa"])
    check("右偏 → 舵量方向对", sign * r_right["steer"] > 1e-4,
          "steer=%+.3f" % r_right["steer"])

    # 防摆死区：小横向偏差 + 小航向差 → 不打舵；偏差大 → 仍然要修
    # 死区按当前参数算：off 取 alpha≈半个死区 的位置，避免把 12°/6° 写死
    dead_deg = abs(float(p.get("alpha_deadband_deg", 0.0)))
    dead_off = math.tan(math.radians(max(dead_deg * 0.5, 0.5))) * 0.50
    r_dead = AK.follow_step(line, 0.0, dead_off, 0.0, s_hint=0.0, seg_hint=0,
                            params=p, look=0.50, v_actual=0.15)
    check("死区内不打舵", abs(r_dead["steer"]) < 1e-9,
          "steer=%+.3f off=%.3f dead=%.0f°" % (r_dead["steer"], dead_off, dead_deg))
    r_big = AK.follow_step(line, 0.0, 0.30, 0.0, s_hint=0.0, seg_hint=0,
                           params=p, look=0.50, v_actual=0.15)
    check("偏差大仍要修", abs(r_big["steer"]) > 1e-4, "steer=%+.3f" % r_big["steer"])

    # 把 steer_sign 翻过来：舵量取反，但请求曲率不变
    p_flip = dict(p_geo)
    p_flip["steer_sign"] = -sign
    r_flip = AK.follow_step(line, 0.0, 0.10, 0.0, s_hint=0.0, seg_hint=0,
                            params=p_flip, look=0.50, v_actual=0.15)
    check("steer_sign 翻转 → 舵量取反",
          r_flip["steer"] * r_left["steer"] < 0,
          "steer=%+.3f" % r_flip["steer"])
    check("steer_sign 翻转 → 曲率不变",
          abs(r_flip["kappa"] - r_left["kappa"]) < 1e-9,
          "κ=%+.3f" % r_flip["kappa"])

    # 正后方：不许原地转
    r = AK.follow_step(line, 0.1, 0.0, math.pi, s_hint=0.0, seg_hint=0,
                       params=p, look=0.50, v_actual=0.15)
    check("目标在后 → v=0", r["v"] == 0.0)
    check("目标在后 → steer=0", r["steer"] == 0.0)
    check("目标在后 → 有原因", r["reason"] == "carrot_behind")

    # 曲率/舵量限幅
    r = AK.follow_step(line, 0.0, 0.0, math.radians(75.0), s_hint=0.0,
                       seg_hint=0, params=p, look=0.50, v_actual=0.15)
    check("曲率不超上限", abs(r["kappa"]) <= p["max_curvature"] + 1e-9,
          "κ=%+.3f" % r["kappa"])
    check("舵量不超上限", abs(r["steer"]) <= p["steer_cmd_max"] + 1e-9,
          "steer=%+.3f" % r["steer"])

    # 转向速率限幅：第一拍不能从 0 直接到满舵
    r = AK.follow_step(line, 0.0, 0.0, math.radians(75.0), s_hint=0.0,
                       seg_hint=0, params=p, look=0.50, v_actual=0.15,
                       prev_steer=0.0, dt=0.05)
    check("首拍舵量受速率限制", abs(r["steer"]) <= 2.5 * 0.05 + 1e-9,
          "steer=%+.3f" % r["steer"])

    # CSV 往返
    tmp = os.path.join(tempfile.gettempdir(), "racecar_route_test.csv")
    pts = [(-1.0, 2.0), (0.0, 2.0), (0.5, 2.5)]
    AK.save_route_csv(tmp, pts)
    back = AK.load_route_csv(tmp)
    check("CSV 往返", len(back) == 3 and max(
        math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(pts, back)) < 1e-4)

    # 圆弧几何：90° 左转，弧上的点到圆心距离=R，起终点与两段相切
    a, b, c = (0.0, 0.0), (1.0, 0.0), (1.0, 1.0)
    delta, sign, _, _ = RS.turn_of(a, b, c)
    check("90° 左转", abs(math.degrees(delta) - 90.0) < 1e-6 and sign > 0)
    g = RS.arc_geometry(a, b, c, 0.8, delta, sign)
    check("圆弧能生成", g is not None)
    if g:
        p0, p1, arc, T = g
        check("切线长 T=0.8", abs(T - 0.8) < 1e-9, "T=%.3f" % T)
        check("p0 在入段上", abs(p0[0] - 0.2) < 1e-9 and abs(p0[1]) < 1e-9)
        check("p1 在出段上", abs(p1[0] - 1.0) < 1e-9 and abs(p1[1] - 0.8) < 1e-9)
        cx, cy = p0[0], p0[1] + 0.8
        worst = max(abs(math.hypot(x - cx, y - cy) - 0.8) for x, y in arc)
        check("弧上点到圆心=R", worst < 1e-9, "err=%.2e" % worst)

    print("")
    if FAILS:
        print("✘ 失败 %d 项：%s" % (len(FAILS), "，".join(FAILS)))
        return 1
    print("✔ 全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
