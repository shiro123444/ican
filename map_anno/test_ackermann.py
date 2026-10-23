#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线对比 raw / smooth 路线：阿克曼模型 + 舵机/速度滞后 + 定位延迟 + 地图余量。

用法:
    python test_ackermann.py                      # raw vs smooth，18° 保守
    python test_ackermann.py --delta 22           # 按 22° 复算
    python test_ackermann.py --sweep               # 参数扫描
    python test_ackermann.py --bias                # 定位系统偏差
    python test_ackermann.py --boost               # 带起步 1555 补偿

判定（先严后宽）：
  OK      : 跑完、终点差 ≤0.15、最大横向 ≤0.15、中心余量 ≥0.30、车体余量 ≥0.05
  WARN    : 跑完但横向 0.15~0.25，或余量略低
  FAIL    : 没跑完 / 撞 / 横向 >0.25 / carrot 跑到车后
"""
import argparse
import json
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import ackermann as AK  # noqa: E402
import serve as S       # noqa: E402


class Map(object):
    def __init__(self, name):
        self.ent = S.load_map(name, fresh=True)
        if self.ent is None:
            raise SystemExit("没有地图 %s" % name)
        self.dt = S.ensure_dt(self.ent)
        self.w = self.ent["w"]
        self.h = self.ent["h"]
        self.res = self.ent["res"]
        self.ox, self.oy = self.ent["origin"]

    def clearance(self, x, y):
        c = int(round((x - self.ox) / self.res))
        r = int(round(self.h - (y - self.oy) / self.res))
        if not (0 <= c < self.w and 0 <= r < self.h):
            return 0.0
        return self.dt[r * self.w + c] * self.res


class Body(object):
    """车体外廓采样（保守尺寸），用来判断“车身有没有蹭到”。"""

    def __init__(self, params, step=0.05):
        front = float(params["body_front_m"])
        rear = float(params["body_rear_m"])
        left = float(params["body_left_m"])
        right = float(params["body_right_m"])
        xs = []
        x = -rear
        while x < front - 1e-9:
            xs.append(x)
            x += step
        xs.append(front)
        ys = []
        y = -left
        while y < right - 1e-9:
            ys.append(y)
            y += step
        ys.append(right)
        off = []
        for x in xs:
            off.append((x, -left))
            off.append((x, right))
        for y in ys:
            off.append((-rear, y))
            off.append((front, y))
        off.append((0.0, 0.0))
        # 去重
        seen = set()
        self.off = []
        for x, y in off:
            k = (round(x, 4), round(y, 4))
            if k not in seen:
                seen.add(k)
                self.off.append((x, y))

    def clearance(self, mp, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        best = None
        for ox, oy in self.off:
            wx = x + c * ox - s * oy
            wy = y + s * ox + c * oy
            cl = mp.clearance(wx, wy)
            if best is None or cl < best:
                best = cl
        return 0.0 if best is None else best


def make_params(delta_deg, base=None):
    p = dict(base or AK.load_params())
    K = AK.k_from_delta(p["wheelbase_m"], delta_deg, p["steer_cmd_max"])
    p["curvature_per_cmd"] = K
    p["max_curvature"] = K * p["steer_cmd_max"]
    p["min_radius_m"] = 1.0 / p["max_curvature"]
    p["steer_angle_design_deg"] = delta_deg
    return p


def sim(route, mp, body, params, v_cruise=0.15, v_max=0.20, v_min=0.12,
        look=None, seed=1, start_dx=0.05, start_dy=0.0, start_dyaw_deg=5.0,
        pose_bias=(0.0, 0.0, 0.0), cmd_delay=0.10, use_boost=False,
        max_t=500.0, dt=0.02, ctrl_dt=0.05, plant_K=None,
        pose_noise=(0.01, 0.5)):
    """跑一次。plant_K 可以故意和控制器 K 不一致，用来测标定误差。"""
    rnd = random.Random(seed)
    K_ctrl = float(params["curvature_per_cmd"])
    K_plant = float(plant_K if plant_K is not None else K_ctrl)
    steer_max = float(params["steer_cmd_max"])
    kappa_max = float(params["max_curvature"])

    x0, y0 = route.pts[0]
    yaw0 = route.heading_at(0.0)
    ca, sa = math.cos(yaw0), math.sin(yaw0)
    x = x0 + ca * start_dx - sa * start_dy
    y = y0 + sa * start_dx + ca * start_dy
    yaw = AK.wrap(yaw0 + math.radians(start_dyaw_deg))

    v_act = 0.0
    steer_act = 0.0
    prev_steer = 0.0
    s_hint = 0.0
    seg_hint = 0
    hist = []
    cmd_q = []
    last_cmd = (0.0, 0.0)
    nxt_ctrl = 0.0
    t = 0.0
    travelled = 0.0
    max_xte = 0.0
    max_xte_at = None
    min_center = 9.9
    min_center_at = None
    min_body = 9.9
    min_body_at = None
    max_kappa = 0.0
    max_steer = 0.0
    sat_steps = 0
    behind_since = None
    done = False
    stop_reason = ""
    last_s = 0.0
    last_alpha = 0.0
    boost_until = -1.0
    prev_cmd_v = 0.0
    still_since = 0.0

    while t < max_t:
        # ---- 20 Hz 控制器（用 0.10 s 前的位姿 + 噪声） ----
        if t + 1e-9 >= nxt_ctrl:
            nxt_ctrl += ctrl_dt
            hist.append((t, x, y, yaw))
            while hist and hist[0][0] < t - 0.45:
                hist.pop(0)
            t_want = t - 0.10
            pose = hist[0]
            for h in hist:
                if h[0] <= t_want + 1e-9:
                    pose = h
                else:
                    break
            _, px, py, pyaw = pose
            px += pose_bias[0] + rnd.gauss(0.0, pose_noise[0])
            py += pose_bias[1] + rnd.gauss(0.0, pose_noise[0])
            pyaw += math.radians(pose_bias[2]) + math.radians(rnd.gauss(0.0, pose_noise[1]))

            r = AK.follow_step(
                route, px, py, pyaw, s_hint=s_hint, seg_hint=seg_hint,
                params=params, v_cruise=v_cruise, v_max=v_max, v_min=v_min,
                look=look, prev_steer=prev_steer, v_actual=v_act, dt=ctrl_dt)
            s_hint = r["s"]
            seg_hint = r["seg"]
            prev_steer = r["steer"]
            last_s = r["s"]
            last_alpha = r["alpha"]
            if r["done"]:
                done = True
                stop_reason = "goal"
                break
            if r["reason"] == "carrot_behind":
                if behind_since is None:
                    behind_since = t
                elif t - behind_since > 0.5:
                    stop_reason = "carrot_behind"
                    break
            else:
                behind_since = None
            cmd_q.append((t, r["v"], r["steer"]))
            last_cmd = (r["v"], r["steer"])

        # ---- 执行器延迟：只执行 0.10 s 前的指令 ----
        while len(cmd_q) > 1 and cmd_q[1][0] <= t - cmd_delay + 1e-9:
            cmd_q.pop(0)
        if cmd_q and cmd_q[0][0] <= t - cmd_delay + 1e-9:
            v_cmd, s_cmd = cmd_q[0][1], cmd_q[0][2]
        else:
            v_cmd, s_cmd = 0.0, 0.0

        # 起步补偿：从 0 起步、目标 PWM ≤1546 时，前 0.25 s 给 1555
        if use_boost and v_cmd > 1e-6 and prev_cmd_v <= 1e-6:
            pwm = 1500.0 + 100.0 * v_cmd
            if pwm <= 1546.0 + 1e-9:
                boost_until = t + float(params["startup_boost"]["duration_s"])
        prev_cmd_v = v_cmd
        v_eff_cmd = v_cmd
        if use_boost and t < boost_until:
            v_eff_cmd = max(v_cmd, float(params["startup_boost"]["equiv_speed_mps"]))

        v_act += (v_eff_cmd - v_act) * min(1.0, dt / max(
            float(params["speed_latency_s"]), 1e-3))
        steer_act += (s_cmd - steer_act) * min(1.0, dt / max(
            float(params["steer_latency_s"]), 1e-3))
        steer_act = AK.clamp(steer_act, -steer_max, steer_max)
        kappa = AK.clamp(K_plant * (1.0 if float(params.get("steer_sign", 1)) >= 0 else -1.0) * steer_act,
                         -kappa_max, kappa_max)

        x += v_act * math.cos(yaw) * dt
        y += v_act * math.sin(yaw) * dt
        yaw = AK.wrap(yaw + v_act * kappa * dt)
        travelled += abs(v_act) * dt
        t += dt

        xte = route.xte(x, y)
        if xte > max_xte:
            max_xte, max_xte_at = xte, (round(x, 2), round(y, 2), round(t, 1))
        cl = mp.clearance(x, y)
        if cl < min_center:
            min_center, min_center_at = cl, (round(x, 2), round(y, 2), round(t, 1))
        bc = body.clearance(mp, x, y, yaw)
        if bc < min_body:
            min_body, min_body_at = bc, (round(x, 2), round(y, 2), round(t, 1))
        if abs(kappa) > max_kappa:
            max_kappa = abs(kappa)
        if abs(steer_act) > max_steer:
            max_steer = abs(steer_act)
        if abs(last_cmd[1]) >= 0.98 * steer_max:
            sat_steps += 1
        if abs(v_act) < 0.02:
            if still_since == 0.0:
                still_since = t
            elif t - still_since > 3.0 and t > 1.0:
                stop_reason = "stuck"
                break
        else:
            still_since = 0.0

    end_err = math.hypot(x - route.pts[-1][0], y - route.pts[-1][1])
    res = {
        "done": bool(done), "reason": stop_reason or ("done" if done else "timeout"),
        "t": round(t, 1), "travelled_m": round(travelled, 2),
        "end_err_m": round(end_err, 3),
        "max_xte_m": round(max_xte, 3), "max_xte_at": max_xte_at,
        "min_center_clearance_m": round(min_center, 2),
        "min_center_at": min_center_at,
        "min_body_clearance_m": round(min_body, 2),
        "min_body_at": min_body_at,
        "max_kappa": round(max_kappa, 3),
        "max_steer": round(max_steer, 3),
        "sat_steps": sat_steps,
        "last_s": round(last_s, 2),
        "last_alpha_deg": round(math.degrees(last_alpha), 1),
    }
    res["verdict"] = judge(res, params)
    return res


def judge(r, params):
    if not r["done"]:
        return "FAIL(%s)" % r["reason"]
    if r["min_center_clearance_m"] < 0.30:
        return "FAIL(贴墙)"
    if r["min_body_clearance_m"] < 0.05:
        return "FAIL(车身蹭)"
    if r["max_xte_m"] > 0.25:
        return "FAIL(偏太多)"
    if r["max_xte_m"] > 0.15 or r["end_err_m"] > 0.20:
        return "WARN"
    return "OK"


def load_route(name, kind, out_dir):
    path = os.path.join(out_dir, "%s_%s.csv" % (name, kind))
    if not os.path.isfile(path):
        raise SystemExit("缺 %s；先跑 python route_smooth.py %s" % (path, name))
    return AK.Route(AK.load_route_csv(path))


def print_row(label, r):
    print("%-8s %-10s %5.1fs  横%5.2f  终%5.2f  中心%5.2f  车身%5.2f  κ%5.2f  舵%4.2f  饱和%4d"
          % (label, r["verdict"], r["t"], r["max_xte_m"], r["end_err_m"],
             r["min_center_clearance_m"], r["min_body_clearance_m"],
             r["max_kappa"], r["max_steer"], r["sat_steps"]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="test_map_run")
    ap.add_argument("--route", choices=("both", "raw", "smooth"), default="both")
    ap.add_argument("--delta", type=float, default=18.0)
    ap.add_argument("--speed", type=float, default=0.15)
    ap.add_argument("--look", type=float, default=None)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--runs", type=int, default=1,
                    help="每个路线跑几次，起点随机 ±2 cm / ±2°")
    ap.add_argument("--bias", action="store_true")
    ap.add_argument("--boost", action="store_true")
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--out-dir", default=os.path.join(HERE, "out"))
    ap.add_argument("--json", default="")
    a = ap.parse_args()

    base = AK.load_params()
    mp = Map(a.name)
    body = Body(base)
    kinds = ("raw", "smooth") if a.route == "both" else (a.route,)
    routes = {k: load_route(a.name, k, a.out_dir) for k in kinds}
    for k, rt in routes.items():
        print("%-6s %3d 点 %6.2f m" % (k, rt.n, rt.total))
    print("")

    if a.sweep:
        rows = []
        for delta in (18.0, 20.0, 22.0, 25.0, 30.0):
            params = make_params(delta, base)
            for speed in (0.12, 0.15, 0.20):
                for look in (0.35, 0.45, 0.55):
                    for k in kinds:
                        r = sim(routes[k], mp, body, params, v_cruise=speed,
                                v_max=min(0.20, speed), v_min=0.12,
                                look=look, seed=a.seed, use_boost=a.boost)
                        rows.append({"delta": delta, "speed": speed,
                                     "look": look, "route": k, **r})
                        print("δ%4.1f v%.2f L%.2f %-6s %-10s 横%.2f 终%.2f 中%.2f 车%.2f"
                              % (delta, speed, look, k, r["verdict"],
                                 r["max_xte_m"], r["end_err_m"],
                                 r["min_center_clearance_m"],
                                 r["min_body_clearance_m"]))
        if a.json:
            with open(a.json, "w", encoding="utf-8") as fh:
                json.dump(rows, fh, ensure_ascii=False, indent=1)
            print("\n写到 %s" % a.json)
        return 0

    if a.bias:
        biases = [(0.0, 0.0, 0.0), (0.05, 0.0, 0.0), (-0.05, 0.0, 0.0),
                  (0.10, 0.0, 0.0), (-0.10, 0.0, 0.0), (0.0, 0.10, 0.0),
                  (0.0, 0.0, 3.0), (0.0, 0.0, 6.0), (0.12, 0.05, 3.0)]
        for delta in (18.0, 22.0):
            params = make_params(delta, base)
            print("δmax %.0f°" % delta)
            for b in biases:
                line = []
                for k in kinds:
                    r = sim(routes[k], mp, body, params, v_cruise=a.speed,
                            v_max=0.20, look=a.look, seed=a.seed,
                            pose_bias=b, use_boost=a.boost)
                    line.append("%s:%s 横%.2f 余%.2f 车%.2f"
                                % (k, r["verdict"], r["max_xte_m"],
                                   r["min_center_clearance_m"],
                                   r["min_body_clearance_m"]))
                print("  偏差(%+.2f,%+.2f,%+.0f°)  %s"
                      % (b[0], b[1], b[2], " | ".join(line)))
        return 0

    params = make_params(a.delta, base)
    print("δmax=%.1f°  K=%.4f  κmax=%.3f  Rmin=%.3f  v=%.2f  look=%s"
          % (a.delta, params["curvature_per_cmd"], params["max_curvature"],
             params["min_radius_m"], a.speed,
             ("%.2f" % a.look) if a.look else "auto"))
    print("路线     结果       用时   最大横向 终点差 中心余量 车身余量 最大κ  舵  饱和")
    allrows = []
    for k in kinds:
        for run in range(a.runs):
            if a.runs == 1:
                sd, sy, syaw = 0.05, 0.0, 5.0
            else:
                rnd = random.Random(a.seed * 1000 + run)
                sd = rnd.uniform(-0.02, 0.08)
                sy = rnd.uniform(-0.02, 0.02)
                syaw = rnd.uniform(-2.0, 2.0)
            r = sim(routes[k], mp, body, params, v_cruise=a.speed,
                    v_max=0.20, look=a.look, seed=a.seed + run,
                    start_dx=sd, start_dy=sy, start_dyaw_deg=syaw,
                    use_boost=a.boost)
            print_row("%s#%d" % (k, run + 1), r)
            allrows.append({"route": k, "run": run + 1, **r})
    if a.json:
        with open(a.json, "w", encoding="utf-8") as fh:
            json.dump(allrows, fh, ensure_ascii=False, indent=1)
        print("写到 %s" % a.json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
