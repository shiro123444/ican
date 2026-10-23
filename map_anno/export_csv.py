#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""导出 go.py 用的航点 CSV（x,y,qz,qw），并顺手做一遍落点体检。

用法:
    python export_csv.py test_map_run
    python export_csv.py test_map_run --out out/out_test.csv
    python export_csv.py test_map_run --stdout        # 只打印，不落盘
    python export_csv.py test_map_run --strict        # 最窄 <0.30 m 就退出码 2

规则（和网页上「路径点 → go.py 用的 CSV」完全一致）:
    yaw(i) = 指向下一个点的方向；最后一个点 = 上一个点指向它。
    x,y 保留 4 位；qz,qw 保留 6 位。
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import serve as S  # noqa: E402

THR = 0.30


def rows_of(wps):
    """和 index.html 的 waypointRows() 同一套算法。"""
    out = []
    for i, a in enumerate(wps):
        if len(wps) == 1:
            yaw = 0.0
        elif i == len(wps) - 1:
            p = wps[i - 1]
            yaw = math.atan2(float(a["y"]) - float(p["y"]), float(a["x"]) - float(p["x"]))
        else:
            n = wps[i + 1]
            yaw = math.atan2(float(n["y"]) - float(a["y"]), float(n["x"]) - float(a["x"]))
        out.append((float(a["x"]), float(a["y"]), math.sin(yaw / 2), math.cos(yaw / 2)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("--out", default="")
    ap.add_argument("--stdout", action="store_true")
    ap.add_argument("--strict", action="store_true")
    a = ap.parse_args()

    ent = S.load_map(a.map, fresh=True)
    if ent is None:
        print("没有这张图: %s" % a.map)
        return 2
    anno = S.load_anno(a.map)
    wps = anno.get("waypoints") or []
    if len(wps) < 2:
        print("%s 只有 %d 个路径点，导不出航点" % (a.map, len(wps)))
        return 2

    rep = S.route_report(ent, wps, THR)
    rows = rows_of(wps)

    print("%s：%d 点 · 总长 %.2f m · 最窄 %.2f m · <%.2f m 的段 %d 个"
          % (a.map, len(wps), rep["len"], rep["min_clearance"], THR, rep["bad_count"]))
    print("  点   x        y       yaw(°)  余量(m)")
    for i, ((x, y, qz, qw), wp) in enumerate(zip(rows, wps)):
        yaw = math.degrees(2 * math.atan2(qz, qw))
        cl = S.clearance_m(ent, x, y).get("clearance")
        flag = ""
        if cl is not None and cl < THR:
            flag = "  <<< 余量不够"
        if i == 0 or i == len(rows) - 1:
            flag += "  (起点)" if i == 0 else "  (终点)"
        print("  %2d %7.3f  %7.3f  %7.1f   %s%s"
              % (i + 1, x, y, yaw, ("%.2f" % cl) if cl is not None else "??", flag))
    if rep["bad_count"]:
        for s in rep["segments"]:
            if s["bad"]:
                print("  !! 第 %d→%d 段最窄 %.2f m，在 %s" % (s["i"] + 1, s["i"] + 2,
                                                          s["min_clearance"], s["at"]))

    txt = "\n".join("%.4f,%.4f,%.6f,%.6f" % r for r in rows) + "\n"
    print("\nCSV 前 2 行:\n" + "\n".join(txt.splitlines()[:2]))
    if a.stdout:
        print("\n----- 全部 -----\n" + txt, end="")
    else:
        out = a.out or os.path.join(S.APP_DIR, "out", a.map + "_waypoints.csv")
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        with open(out, "w", encoding="utf-8", newline="") as fh:
            fh.write(txt)
        print("\n写到 %s" % out)
    print("车上放到 go.py 的工作目录（默认 ~/racecar/out_test.csv），文件名必须叫 out_test.csv。")

    if a.strict and rep["bad_count"]:
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
