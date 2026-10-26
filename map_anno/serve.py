#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
serve.py —— 赛道地图标注 / 地图管理（本地跑，只绑 127.0.0.1）

    python serve.py                 # http://127.0.0.1:8099
    python serve.py --port 8100
    python serve.py --host 0.0.0.0  # 想让同网段其它设备也能开（默认不开）

只依赖 Python 标准库。地图文件放在 ./maps/*.pgm(+.yaml)，标注存 ./maps/<名>.anno.json。

接口（前端只用这些）：
  GET  /                         页面
  GET  /api/version              版本戳
  GET  /api/maps                 本地地图列表
  GET  /api/meta?map=            宽高/分辨率/原点/统计
  GET  /api/png?map=&scale=&tint=&grid=&diff=     渲染底图
  GET  /api/clear?map=&x=&y=     某点离最近障碍/未知的余量
  GET  /api/snap?map=&x=&y=&want= 吸附到最近安全格
  GET  /api/anno?map=            读标注
  POST /api/anno?map=            写标注
  GET  /download?map=&file=pgm|yaml|anno
  POST /api/map/action           saveas|backup|delete|rename
  POST /api/map/edit             fill|erase|clean   （按标注补墙/擦墙/清孤立未知点，生成新图）
  POST /api/map/upload?name=&ext= 上传 pgm/yaml
  GET  /api/car/status           车在不在线
  GET  /api/car/list             车端地图列表
  POST /api/car/pull             从车拉图
  POST /api/car/push             当前底图推到车（覆盖 nav 用的那张，先自动备份）
"""

import argparse
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import threading
import time
import zlib
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

APP_DIR = os.path.dirname(os.path.abspath(__file__))
MAPS_DIR = os.path.join(APP_DIR, "maps")
OUT_DIR = os.path.join(APP_DIR, "out")
CAR_JSON = os.path.join(APP_DIR, "car.json")
INDEX = os.path.join(APP_DIR, "index.html")
VERSION = "local-1"
LOCK = threading.Lock()
CACHE = {}          # 地图名 -> entry
NAME_RE = re.compile(r"^[A-Za-z0-9_\-\u4e00-\u9fff]{1,48}$")


# ============================================================ PGM / PNG
def read_pgm(path):
    with open(path, "rb") as fh:
        data = fh.read()
    fields, idx = [], 0
    while len(fields) < 4:
        while idx < len(data) and data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b"#":
            while idx < len(data) and data[idx:idx + 1] != b"\n":
                idx += 1
            continue
        s = idx
        while idx < len(data) and not data[idx:idx + 1].isspace():
            idx += 1
        fields.append(data[s:idx])
    idx += 1
    magic, w, h, maxv = fields[0], int(fields[1]), int(fields[2]), int(fields[3])
    if magic != b"P5":
        raise ValueError("只支持 P5 的 PGM: %s" % path)
    n = w * h
    if maxv < 256:
        return w, h, bytearray(data[idx:idx + n])
    body = bytearray(n)
    for i in range(n):
        body[i] = data[idx + 2 * i]
    return w, h, body


def write_pgm(path, w, h, data):
    with open(path, "wb") as fh:
        fh.write(b"P5\n%d %d\n255\n" % (w, h))
        fh.write(bytes(data))


def read_yaml(path):
    out = {}
    try:
        with open(path, "r", encoding="utf-8", errors="ignore") as fh:
            for line in fh:
                if ":" in line and not line.strip().startswith("#"):
                    k, v = line.split(":", 1)
                    out[k.strip()] = v.split("#")[0].strip()
    except OSError:
        pass
    return out


def png_bytes(w, h, rgb):
    raw = bytearray()
    stride = w * 3
    for y in range(h):
        raw.append(0)
        raw += rgb[y * stride:(y + 1) * stride]

    def chunk(tag, payload):
        return (struct.pack(">I", len(payload)) + tag + payload
                + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF))
    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(bytes(raw), 6))
            + chunk(b"IEND", b""))


def chamfer_dt(blocked, w, h):
    INF = 1e9
    d = [0.0 if blocked[i] else INF for i in range(w * h)]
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


# ============================================================ 地图仓库
def safe_name(name):
    name = (name or "").strip()
    if not NAME_RE.match(name):
        raise ValueError("名字不合法（只允许中英文数字和 _ - ，1~48 个字）: %r" % name)
    return name


def map_pgm(name):
    return os.path.join(MAPS_DIR, safe_name(name) + ".pgm")


def map_yaml(name):
    return os.path.join(MAPS_DIR, safe_name(name) + ".yaml")


def anno_file(name):
    return os.path.join(MAPS_DIR, safe_name(name) + ".anno.json")


def list_maps():
    out = []
    if not os.path.isdir(MAPS_DIR):
        return out
    for fn in sorted(os.listdir(MAPS_DIR)):
        if not fn.lower().endswith(".pgm"):
            continue
        name = fn[:-4]
        pgm = os.path.join(MAPS_DIR, fn)
        yml = os.path.join(MAPS_DIR, name + ".yaml")
        ann = os.path.join(MAPS_DIR, name + ".anno.json")
        st = os.stat(pgm)
        cnt = 0
        if os.path.isfile(ann):
            try:
                with open(ann, "r", encoding="utf-8") as fh:
                    obj = json.load(fh)
                cnt = sum(len(v) for v in obj.values() if isinstance(v, list))
            except (OSError, ValueError):
                cnt = -1
        tf = time.strftime("%m-%d %H:%M", time.localtime(st.st_mtime))
        out.append({"name": name, "size": st.st_size, "mtime": tf, "mtime_raw": st.st_mtime,
                    "has_yaml": os.path.isfile(yml), "anno": cnt})
    return out


def load_map(name, fresh=False):
    name = safe_name(name)
    path = map_pgm(name)
    if not os.path.isfile(path):
        return None
    mt = os.path.getmtime(path)
    with LOCK:
        ent = CACHE.get(name)
        if ent and ent["file_mtime"] == mt and not fresh:
            return ent
    w, h, data = read_pgm(path)
    y = read_yaml(map_yaml(name)) if os.path.isfile(map_yaml(name)) else {}
    try:
        res = float(y.get("resolution", 0.05))
    except ValueError:
        res = 0.05
    org = [-9.03, -7.22]
    if y.get("origin"):
        try:
            vals = [float(v) for v in y["origin"].strip("[]").split(",")[:2]]
            if len(vals) == 2:
                org = vals
        except ValueError:
            pass
    ent = {"name": name, "w": w, "h": h, "data": data, "res": res, "origin": org,
           "file_mtime": mt, "dt": None, "pngs": {}, "diff": None}
    with LOCK:
        CACHE[name] = ent
    return ent


def ensure_dt(ent):
    with LOCK:
        if ent["dt"] is not None:
            return ent["dt"]
    w, h, data = ent["w"], ent["h"], ent["data"]
    blocked = [1 if (v == 0 or v == 205) else 0 for v in data]
    dt = chamfer_dt(blocked, w, h)
    with LOCK:
        ent["dt"] = dt
    return dt


def clearance_m(ent, x, y):
    if ent is None:
        return {"ok": True, "clearance": None, "cell": None, "inside": False}
    w, h, res, ox, oy = ent["w"], ent["h"], ent["res"], ent["origin"][0], ent["origin"][1]
    c = int(round((x - ox) / res))
    r = int(round(h - (y - oy) / res))
    if not (0 <= c < w and 0 <= r < h):
        return {"ok": True, "clearance": None, "cell": None, "inside": False}
    dt = ensure_dt(ent)
    return {"ok": True, "clearance": round(dt[r * w + c] * res, 2),
            "cell": ent["data"][r * w + c], "inside": True}


def _nearest_cell(ent, x, y, want, radius=60):
    w, h, res, ox, oy = ent["w"], ent["h"], ent["res"], ent["origin"][0], ent["origin"][1]
    c0 = int(round((x - ox) / res))
    r0 = int(round(h - (y - oy) / res))
    dt = ensure_dt(ent)
    best, bs = None, 1e18
    for dr in range(-radius, radius + 1):
        rr = r0 + dr
        if not (0 <= rr < h):
            continue
        for dc in range(-radius, radius + 1):
            cc = c0 + dc
            if not (0 <= cc < w):
                continue
            i = rr * w + cc
            if ent["data"][i] != 254:
                continue
            clr = dt[i] * res
            if clr < want:
                continue
            score = dr * dr + dc * dc + 6.0 * max(0.0, 0.45 - clr) ** 2
            if score < bs:
                bs, best = score, (i, clr)
    return best


def nearest_safe(ent, x, y, want=0.30, radius=60):
    """吸附到最近的安全格。注意：坐标取整后会落到相邻格，所以要用取整后的坐标复核余量，
    不够就抬高要求再找，避免出现「吸附完余量反而 0.28」这种事。"""
    w, h, res, ox, oy = ent["w"], ent["h"], ent["res"], ent["origin"][0], ent["origin"][1]
    dt = ensure_dt(ent)
    out = None
    for extra in (0.0, 0.03, 0.07, 0.12, 0.18):
        got = _nearest_cell(ent, x, y, want + extra, radius)
        if not got:
            continue
        i, _clr = got
        r, c = divmod(i, w)
        rx = round(ox + c * res, 3)
        ry = round(oy + (h - 1 - r) * res, 3)
        cc = int(round((rx - ox) / res))
        rr = int(round(h - (ry - oy) / res))
        clr2 = (dt[rr * w + cc] * res) if (0 <= rr < h and 0 <= cc < w) else 0.0
        out = {"x": rx, "y": ry, "clearance": round(clr2, 2)}
        if clr2 >= want:
            return out
    return out


def render_png(ent, scale=3, tint=True, grid=True, diff=False):
    key = (scale, tint, grid, diff)
    with LOCK:
        if key in ent["pngs"]:
            return ent["pngs"][key]
    w, h, data, res, ox, oy = (ent["w"], ent["h"], ent["data"], ent["res"],
                               ent["origin"][0], ent["origin"][1])
    dt = ensure_dt(ent) if (tint or diff) else None
    diffs = (ent.get("diff") or set()) if diff else None
    W, H = w * scale, h * scale
    rgb = bytearray(W * H * 3)
    for r in range(h):
        base_r = r * scale
        for c in range(w):
            i = r * w + c
            v = data[i]
            if diffs is not None and i in diffs:
                col = (57, 100, 254)                     # 改动的格子：business 蓝
            elif v == 0:
                col = (15, 17, 21)                       # 障碍：--ink
            elif v == 205:
                col = (223, 226, 231)                    # 未知：跟控制台图例一致
            elif tint and dt[i] * res < 0.30:
                col = (253, 232, 232)                    # 余量不足（红）
            else:
                col = (255, 255, 255)
            o = base_r * W * 3 + c * scale * 3
            for k in range(scale):
                oo = o + k * W * 3
                for _ in range(scale):
                    rgb[oo] = col[0]
                    rgb[oo + 1] = col[1]
                    rgb[oo + 2] = col[2]
                    oo += 3
    if grid:
        def hline(y, col):
            o = y * W * 3
            for x in range(W):
                rgb[o] = col[0]
                rgb[o + 1] = col[1]
                rgb[o + 2] = col[2]
                o += 3

        def vline(x, col):
            o = x * 3
            for _ in range(H):
                rgb[o] = col[0]
                rgb[o + 1] = col[1]
                rgb[o + 2] = col[2]
                o += W * 3
        gc = (185, 202, 226)
        xmin, xmax = ox, ox + w * res
        ymin, ymax = oy, oy + h * res
        g = int(xmin) - 1
        while g <= xmax:
            X = int((g - ox) / res) * scale
            if 0 <= X < W:
                vline(X, gc)
            g += 1
        g = int(ymin) - 1
        while g <= ymax:
            Y = int(round(h - (g - oy) / res)) * scale
            if 0 <= Y < H:
                hline(Y, gc)
            g += 1
    png = png_bytes(W, H, bytes(rgb))
    with LOCK:
        ent["pngs"][key] = png
    return png


def load_anno(name):
    p = anno_file(name)
    empty = {"waypoints": [], "roadblocks": [], "baffles": [],
             "traffic_lights": [], "crosswalks": [], "free_paint": [], "note": ""}
    if os.path.isfile(p):
        try:
            with open(p, "r", encoding="utf-8") as fh:
                obj = json.load(fh)
            for k, v in empty.items():
                obj.setdefault(k, v if isinstance(v, list) else "")
            return obj
        except (OSError, ValueError):
            pass
    return empty


def route_report(ent, wps, thr=0.30, step=0.03):
    """按顺序把路径点连成线路，报总长、每段最窄余量、最窄处。
    直线段只是「落点连线」，真正开的时候导航会自己绕；窄的地方这里会标出来。"""
    if ent is None:
        return {"ok": False, "err": "地图不存在"}
    dt = ensure_dt(ent)
    res, w, h, ox, oy = ent["res"], ent["w"], ent["h"], ent["origin"][0], ent["origin"][1]
    segs, total = [], 0.0
    gmin, gat = None, None
    for i, (a, b) in enumerate(zip(wps, wps[1:])):
        try:
            a = {"x": float(a["x"]), "y": float(a["y"])}
            b = {"x": float(b["x"]), "y": float(b["y"])}
        except (TypeError, ValueError, KeyError):
            continue
        L = ((b["x"] - a["x"]) ** 2 + (b["y"] - a["y"]) ** 2) ** 0.5
        n = max(1, int(L / step))
        mn, at = None, None
        for k in range(n + 1):
            t = k / n
            x, y = a["x"] + (b["x"] - a["x"]) * t, a["y"] + (b["y"] - a["y"]) * t
            c = int(round((x - ox) / res))
            r = int(round(h - (y - oy) / res))
            if not (0 <= c < w and 0 <= r < h):
                cl = -1.0
            else:
                cl = round(dt[r * w + c] * res, 2)
            if mn is None or cl < mn:
                mn, at = cl, [round(x, 2), round(y, 2)]
        total += L
        segs.append({"i": i, "len": round(L, 2), "min_clearance": mn, "at": at,
                     "bad": (mn is not None and mn < thr)})
        if mn is not None and (gmin is None or mn < gmin):
            gmin, gat = mn, at
    return {"ok": True, "len": round(total, 2), "min_clearance": gmin, "at": gat,
            "segments": segs, "bad_count": sum(1 for s in segs if s["bad"]),
            "thr": thr, "count": len(wps)}


def save_anno(name, obj):
    p = anno_file(name)
    # 每次保存先留一份上一版，手滑/被覆盖都能救回来
    if os.path.isfile(p):
        try:
            shutil.copy2(p, p + ".bak")
        except OSError:
            pass
    tmp = p + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(obj, fh, ensure_ascii=False, indent=1)
    os.replace(tmp, p)
    return p


# ============================================================ 地图编辑（补墙/擦墙/清未知）
def _stamp(r, c, cells, ent, diff, value):
    w = ent["w"]
    if 0 <= r < ent["h"] and 0 <= c < w:
        i = r * w + c
        if ent["data"][i] != value:
            ent["data"][i] = value
            diff.add(i)


def edit_lines(ent, segs, thickness=0.10, value=0, radius_m=None):
    """沿线段把沿途格子设成 value（0=障碍，254=可通行）"""
    res = ent["res"]
    half = (radius_m if radius_m is not None else max(res, thickness / 2.0))
    rad_cells = max(0, int(round(half / res)) - 0)
    diff = set()
    data = ent["data"]
    w, h, ox, oy = ent["w"], ent["h"], ent["origin"][0], ent["origin"][1]
    for s in segs:
        x1, y1, x2, y2 = float(s["x1"]), float(s["y1"]), float(s["x2"]), float(s["y2"])
        c1 = (x1 - ox) / res
        r1 = h - (y1 - oy) / res
        c2 = (x2 - ox) / res
        r2 = h - (y2 - oy) / res
        n = max(2, int(max(abs(c2 - c1), abs(r2 - r1))) * 2 + 2)
        for k in range(n + 1):
            t = k / n
            cc = c1 + (c2 - c1) * t
            rr = r1 + (r2 - r1) * t
            for dr in range(-rad_cells, rad_cells + 1):
                for dc in range(-rad_cells, rad_cells + 1):
                    if dr * dr + dc * dc > rad_cells * rad_cells + 0.1:
                        continue
                    R = int(round(rr)) + dr
                    C = int(round(cc)) + dc
                    if 0 <= R < h and 0 <= C < w:
                        i = R * w + C
                        if data[i] != value:
                            data[i] = value
                            diff.add(i)
    return diff


def paint_free(ent, strokes, width_m=0.35, clear_occ=False):
    """把「涂抹轨迹」经过的地方标成可通行(254)。
    默认只改未知格(205)——也就是扫描时没看到、被记成灰色的地方；
    clear_occ=True 时连障碍格(0)一起擦。
    strokes: [[[x,y],[x,y],...], ...]"""
    res = ent["res"]
    w, h, ox, oy = ent["w"], ent["h"], ent["origin"][0], ent["origin"][1]
    rad = max(0, int(round(max(res, float(width_m) / 2.0) / res)))
    data = ent["data"]
    diff = set()
    for pts in strokes or []:
        if not isinstance(pts, list):
            continue
        for a, b in zip(pts, pts[1:]):
            try:
                x1, y1 = float(a[0]), float(a[1])
                x2, y2 = float(b[0]), float(b[1])
            except (TypeError, ValueError, IndexError, KeyError):
                continue
            c1, r1 = (x1 - ox) / res, h - (y1 - oy) / res
            c2, r2 = (x2 - ox) / res, h - (y2 - oy) / res
            n = max(2, int(max(abs(c2 - c1), abs(r2 - r1))) * 2 + 2)
            for k in range(n + 1):
                t = k / n
                cc = c1 + (c2 - c1) * t
                rr = r1 + (r2 - r1) * t
                for dr in range(-rad, rad + 1):
                    for dc in range(-rad, rad + 1):
                        if dr * dr + dc * dc > rad * rad + 0.1:
                            continue
                        R = int(round(rr)) + dr
                        C = int(round(cc)) + dc
                        if not (0 <= R < h and 0 <= C < w):
                            continue
                        i = R * w + C
                        v = data[i]
                        if v == 254:
                            continue
                        if v == 0 and not clear_occ:
                            continue
                        data[i] = 254
                        diff.add(i)
    return diff


def clean_unknown(ent, max_size=8):
    """把孤立的未知小团（<=max_size 格）改成可通行，消掉空地板上的幽灵障碍"""
    w, h, data = ent["w"], ent["h"], ent["data"]
    diff = set()
    seen = bytearray(w * h)
    for start in range(w * h):
        if data[start] != 205 or seen[start]:
            continue
        comp = [start]
        seen[start] = 1
        qi = 0
        big = False
        while qi < len(comp):
            i = comp[qi]
            qi += 1
            if len(comp) > max_size:
                big = True
            r, c = divmod(i, w)
            for nr, nc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
                if 0 <= nr < h and 0 <= nc < w:
                    j = nr * w + nc
                    if not seen[j] and data[j] == 205:
                        seen[j] = 1
                        comp.append(j)
        if not big and len(comp) <= max_size:
            for i in comp:
                data[i] = 254
                diff.add(i)
    return diff


# ============================================================ 车端（plink/pscp）
CAR_ERR = ""          # car_cfg() 失败原因，供 car_hint() 用


def car_hint():
    """车端配置不可用时，给出能照着做的三步（网页和命令行共用）。"""
    return ("车端未配置：%s\n"
            "  1) copy car.example.json car.json\n"
            "  2) 改 plink / pscp 两行（Windows 默认 C:\\Program Files\\PuTTY\\）\n"
            "  3) python car_doctor.py 自检（双击 car_doctor.cmd 也行）"
            % (CAR_ERR or "car.json 不可用"))


def car_cfg():
    global CAR_ERR
    CAR_ERR = ""
    if not os.path.isfile(CAR_JSON):
        CAR_ERR = "map_anno/car.json 不存在"
        return None
    try:
        with open(CAR_JSON, "r", encoding="utf-8") as fh:
            cfg = json.load(fh)
    except (OSError, ValueError) as exc:
        CAR_ERR = "car.json 解析失败：%s" % exc
        return None
    if not cfg.get("host"):
        CAR_ERR = "car.json 里 host 为空"
        return None
    if not cfg.get("user"):
        CAR_ERR = "car.json 里 user 为空"
        return None
    return cfg


def _run(cmd, timeout=40):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout,
                           encoding="utf-8", errors="replace")
        return p.returncode, (p.stdout or "") + (p.stderr or "")
    except subprocess.TimeoutExpired:
        return -1, "超时（%ss）" % timeout
    except OSError as exc:
        return -2, "启动失败: %s（检查 car.json 里的 plink / pscp 路径）" % exc


def car_port(cfg):
    """SSH 端口：car.json 的 port，默认 22（有的网络映射到 2224 之类）。"""
    try:
        port = int(cfg.get("port") or 22)
    except (TypeError, ValueError):
        port = 22
    return port if 1 <= port <= 65535 else 22


def car_plink(cfg, remote_cmd, timeout=40):
    key = cfg.get("hostkey", "")
    target = "%s@%s" % (cfg["user"], cfg["host"])
    cmd = [cfg.get("plink", "plink"), "-ssh", "-batch", "-P", str(car_port(cfg)),
           "-pw", cfg.get("password", "")]
    if key:
        cmd += ["-hostkey", key]
    cmd += [target, remote_cmd]
    return _run(cmd, timeout)


def car_pscp(cfg, local, remote, timeout=120):
    key = cfg.get("hostkey", "")
    target = "%s@%s:%s" % (cfg["user"], cfg["host"], remote)
    cmd = [cfg.get("pscp", "pscp"), "-batch", "-P", str(car_port(cfg)),
           "-pw", cfg.get("password", "")]
    if key:
        cmd += ["-hostkey", key]
    cmd += [local, target]
    return _run(cmd, timeout)


def car_pscp_down(cfg, remote, local, timeout=120):
    key = cfg.get("hostkey", "")
    src = "%s@%s:%s" % (cfg["user"], cfg["host"], remote)
    cmd = [cfg.get("pscp", "pscp"), "-batch", "-P", str(car_port(cfg)),
           "-pw", cfg.get("password", "")]
    if key:
        cmd += ["-hostkey", key]
    cmd += [src, local]
    return _run(cmd, timeout)


# ============================================================ HTTP
class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "map-anno/" + VERSION

    def log_message(self, fmt, *a):
        sys.stderr.write("[anno] " + (fmt % a) + "\n")

    def _send(self, code, body, ctype="application/json; charset=utf-8", extra=None):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionAbortedError):
            pass

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj, ensure_ascii=False))

    def _err(self, msg, code=400):
        self._json({"ok": False, "err": str(msg)}, code)

    def _body(self):
        try:
            ln = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            ln = 0
        return self.rfile.read(ln) if ln else b""

    # ---------------- GET
    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        p = u.path
        try:
            if p in ("/", "/index.html"):
                with open(INDEX, "rb") as fh:
                    return self._send(200, fh.read(), "text/html; charset=utf-8")
            if p == "/favicon.ico":
                return self._send(204, b"", "image/x-icon")
            if p == "/api/version":
                return self._json({"ok": True, "version": VERSION, "app_dir": APP_DIR,
                                   "maps_dir": MAPS_DIR})
            if p == "/api/maps":
                cfg = car_cfg()
                return self._json({"ok": True, "maps": list_maps(),
                                   "car_configured": bool(cfg),
                                   "car": ({"host": cfg["host"]} if cfg else None)})
            if p == "/api/meta":
                name = (q.get("map") or [""])[0]
                ent = load_map(name)
                if not ent:
                    return self._err("地图不存在: %s" % name, 404)
                data = ent["data"]
                occ = sum(1 for v in data if v == 0)
                unk = sum(1 for v in data if v == 205)
                free = len(data) - occ - unk
                return self._json({"ok": True, "name": name, "w": ent["w"], "h": ent["h"],
                                   "res": ent["res"], "origin": ent["origin"],
                                   "size_m": [round(ent["w"] * ent["res"], 2),
                                              round(ent["h"] * ent["res"], 2)],
                                   "free": free, "occupied": occ, "unknown": unk,
                                   "has_diff": bool(ent.get("diff"))})
            if p == "/api/png":
                name = (q.get("map") or [""])[0]
                ent = load_map(name)
                if not ent:
                    return self._send(404, "no map", "text/plain")
                sc = max(1, min(6, int((q.get("scale") or ["3"])[0])))
                tint = (q.get("tint") or ["1"])[0] not in ("0", "false")
                grid = (q.get("grid") or ["1"])[0] not in ("0", "false")
                diff = (q.get("diff") or ["0"])[0] not in ("0", "false")
                return self._send(200, render_png(ent, sc, tint, grid, diff), "image/png")
            if p == "/api/clear":
                ent = load_map((q.get("map") or [""])[0])
                x = float(q["x"][0]); y = float(q["y"][0])
                return self._json(clearance_m(ent, x, y))
            if p == "/api/snap":
                ent = load_map((q.get("map") or [""])[0])
                x = float(q["x"][0]); y = float(q["y"][0])
                want = float((q.get("want") or ["0.30"])[0])
                s = nearest_safe(ent, x, y, want)
                return self._json({"ok": bool(s), "pt": s,
                                   "err": None if s else "附近找不到余量≥%.2fm 的位置" % want})
            if p == "/api/anno":
                name = (q.get("map") or [""])[0]
                return self._json({"ok": True, "anno": load_anno(name)})
            if p == "/download":
                name = (q.get("map") or [""])[0]
                which = (q.get("file") or ["pgm"])[0]
                fp = {"pgm": map_pgm(name), "yaml": map_yaml(name),
                      "anno": anno_file(name)}.get(which)
                if not fp or not os.path.isfile(fp):
                    return self._send(404, "no file", "text/plain")
                with open(fp, "rb") as fh:
                    return self._send(200, fh.read(), "application/octet-stream",
                                      {"Content-Disposition":
                                       'attachment; filename="%s"' % os.path.basename(fp)})
            if p == "/api/car/status":
                cfg = car_cfg()
                if not cfg:
                    return self._json({"ok": True, "configured": False, "online": False})
                rc, out = car_plink(cfg, "echo ANNO_OK; hostname", timeout=15)
                return self._json({"ok": True, "configured": True, "host": cfg["host"],
                                   "online": (rc == 0 and "ANNO_OK" in out),
                                   "detail": out.strip()[-200:]})
            if p == "/api/car/list":
                cfg = car_cfg()
                if not cfg:
                    return self._err(car_hint())
                ws = cfg.get("remote_ws", "/home/bianbu/racecar")
                rc, out = car_plink(cfg, "cd %s && ls -l --time-style=long-iso "
                                         "src/racecar/map/*.pgm src/racecar/maps/*.pgm 2>/dev/null"
                                    % ws, timeout=25)
                if rc != 0 and not out.strip():
                    return self._err("连不上车: %s" % out.strip()[-200:])
                items = []
                for line in out.splitlines():
                    parts = line.split()
                    if len(parts) >= 8 and parts[-1].endswith(".pgm"):
                        items.append({"remote": parts[-1],
                                      "name": os.path.basename(parts[-1])[:-4],
                                      "size": int(parts[4]) if parts[4].isdigit() else 0,
                                      "mtime": parts[5] + " " + parts[6]})
                return self._json({"ok": True, "items": items, "ws": ws})
        except ValueError as exc:
            return self._err(exc)
        except OSError as exc:
            return self._err("本机文件错误: %s" % exc, 500)
        return self._send(404, "not found", "text/plain")

    # ---------------- POST
    def do_POST(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        body = self._body()
        try:
            if u.path == "/api/route":
                name = (q.get("map") or [""])[0]
                req = json.loads(body.decode("utf-8") or "{}")
                ent = load_map(name)
                if not ent:
                    return self._err("地图不存在: %s" % name, 404)
                return self._json(route_report(ent, req.get("waypoints") or []))
            if u.path == "/api/anno":
                name = (q.get("map") or [""])[0]
                obj = json.loads(body.decode("utf-8"))
                for k in ("waypoints", "roadblocks", "baffles", "traffic_lights",
                          "crosswalks", "free_paint"):
                    if not isinstance(obj.get(k), list):
                        obj[k] = []
                obj["note"] = str(obj.get("note", ""))
                path = save_anno(name, obj)
                return self._json({"ok": True, "file": path,
                                   "count": sum(len(obj[k]) for k in
                                                ("waypoints", "roadblocks", "baffles",
                                                 "traffic_lights", "crosswalks", "free_paint"))})
            if u.path == "/api/map/action":
                req = json.loads(body.decode("utf-8"))
                act = req.get("action")
                name = req.get("map") or ""
                src = map_pgm(name)
                if not os.path.isfile(src) and act != "import":
                    return self._err("地图不存在: %s" % name, 404)
                if act == "saveas":
                    new = safe_name(req.get("new") or "")
                    if os.path.isfile(map_pgm(new)):
                        return self._err("已经有一张叫 %s 的图了" % new)
                    shutil.copy2(src, map_pgm(new))
                    if os.path.isfile(map_yaml(name)):
                        with open(map_yaml(name), "r", encoding="utf-8") as fh:
                            txt = fh.read()
                        txt = re.sub(r"(?m)^image:.*$", "image: %s.pgm" % new, txt) \
                              or ("image: %s.pgm\n" % new)
                        with open(map_yaml(new), "w", encoding="utf-8") as fh:
                            fh.write(txt)
                    else:
                        with open(map_yaml(new), "w", encoding="utf-8") as fh:
                            fh.write("image: %s.pgm\nresolution: 0.05\norigin: [-9.03, -7.22, 0]\n"
                                     "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n" % new)
                    if os.path.isfile(anno_file(name)):
                        shutil.copy2(anno_file(name), anno_file(new))
                    return self._json({"ok": True, "msg": "已另存为 %s" % new, "name": new})
                if act == "backup":
                    stamp = time.strftime("%Y%m%d_%H%M%S")
                    shutil.copy2(src, os.path.join(MAPS_DIR, name + ".bak_%s.pgm" % stamp))
                    return self._json({"ok": True, "msg": "%s.bak_%s.pgm 备份好了" % (name, stamp)})
                if act == "rename":
                    new = safe_name(req.get("new") or "")
                    if os.path.isfile(map_pgm(new)):
                        return self._err("已经有一张叫 %s 的图了" % new)
                    os.rename(src, map_pgm(new))
                    for a, b in ((map_yaml(name), map_yaml(new)), (anno_file(name), anno_file(new))):
                        if os.path.isfile(a):
                            os.rename(a, b)
                    if os.path.isfile(map_yaml(new)):
                        with open(map_yaml(new), "r", encoding="utf-8") as fh:
                            txt = fh.read()
                        txt = re.sub(r"(?m)^image:.*$", "image: %s.pgm" % new, txt)
                        with open(map_yaml(new), "w", encoding="utf-8") as fh:
                            fh.write(txt)
                    with LOCK:
                        CACHE.pop(name, None)
                    return self._json({"ok": True, "msg": "重命名成 %s" % new, "name": new})
                if act == "delete":
                    stamp = time.strftime("%Y%m%d_%H%M%S")
                    trash = os.path.join(APP_DIR, "trash")
                    os.makedirs(trash, exist_ok=True)
                    moved = []
                    extra = [anno_file(name) + ".bak", anno_file(name) + ".tmp"]
                    for fp in [src, map_yaml(name), anno_file(name)] + extra:
                        if os.path.isfile(fp):
                            dst = os.path.join(trash, os.path.basename(fp) + "." + stamp)
                            shutil.move(fp, dst)
                            moved.append(os.path.basename(dst))
                    with LOCK:
                        CACHE.pop(name, None)
                    return self._json({"ok": True, "msg": "已删除 %s（挪到 trash/，可反悔）" % name,
                                       "moved": moved})
                return self._err("未知动作: %s" % act)
            if u.path == "/api/map/edit":
                req = json.loads(body.decode("utf-8"))
                name = req.get("map") or ""
                ent = load_map(name)
                if not ent:
                    return self._err("地图不存在: %s" % name, 404)
                kind = req.get("kind")
                new = safe_name(req.get("new") or "")
                if os.path.isfile(map_pgm(new)):
                    return self._err("已经有一张叫 %s 的图了，换个名字" % new)
                # 在副本上操作
                work = {"name": new, "w": ent["w"], "h": ent["h"], "data": bytearray(ent["data"]),
                        "res": ent["res"], "origin": list(ent["origin"]), "dt": None,
                        "pngs": {}, "diff": None, "file_mtime": 0}
                if kind == "fill":
                    diff = edit_lines(work, req.get("segs") or [],
                                      thickness=float(req.get("thickness") or 0.12), value=0)
                    what = "按标注补墙"
                elif kind == "erase":
                    diff = edit_lines(work, req.get("segs") or [],
                                      thickness=float(req.get("thickness") or 0.12), value=254)
                    what = "擦掉地图上的障碍"
                elif kind == "free":
                    diff = paint_free(work, req.get("strokes") or [],
                                      width_m=float(req.get("width") or 0.35),
                                      clear_occ=bool(req.get("clear_occ")))
                    what = "把涂抹的地方标成可通行"
                elif kind == "clean":
                    diff = clean_unknown(work, int(req.get("max_size") or 8))
                    what = "清掉孤立的未知小点"
                else:
                    return self._err("未知的编辑方式: %s" % kind)
                if not diff:
                    return self._json({"ok": True, "changed": 0,
                                       "msg": "%s：没有需要改的格子" % what})
                write_pgm(map_pgm(new), work["w"], work["h"], work["data"])
                src_yaml = map_yaml(name)
                if os.path.isfile(src_yaml):
                    with open(src_yaml, "r", encoding="utf-8") as fh:
                        txt = fh.read()
                    txt = re.sub(r"(?m)^image:.*$", "image: %s.pgm" % new, txt) \
                          or ("image: %s.pgm\n" % new)
                else:
                    txt = "image: %s.pgm\nresolution: %s\norigin: [%s, %s, 0]\n" % (
                        new, ent["res"], ent["origin"][0], ent["origin"][1])
                with open(map_yaml(new), "w", encoding="utf-8") as fh:
                    fh.write(txt)
                # 标注跟着新图走，换图后继续用同一套点位
                anno_copied = False
                if os.path.isfile(anno_file(name)):
                    shutil.copy2(anno_file(name), anno_file(new))
                    anno_copied = True
                fresh = load_map(new, fresh=True)
                fresh["diff"] = diff
                # 面积换算：格数 * 分辨率^2
                sq = round(len(diff) * ent["res"] * ent["res"], 3)
                return self._json({"ok": True, "changed": len(diff), "name": new, "area": sq,
                                   "anno_copied": anno_copied,
                                   "msg": "%s：改了 %d 格（约 %.2f m²）→ 新图 %s%s" %
                                          (what, len(diff), sq, new,
                                           "（标注也带过去了）" if anno_copied else "")})
            if u.path == "/api/save":
                req = json.loads(body.decode("utf-8"))
                name = safe_name(req.get("name") or "out")
                ext = re.sub(r"[^a-z0-9]", "", (req.get("ext") or "txt").lower())[:6] or "txt"
                text = str(req.get("text") or "")
                os.makedirs(OUT_DIR, exist_ok=True)
                dst = os.path.join(OUT_DIR, "%s.%s" % (name, ext))
                with open(dst, "w", encoding="utf-8", newline="") as fh:
                    fh.write(text)
                return self._json({"ok": True, "file": dst, "bytes": len(text.encode("utf-8"))})
            if u.path == "/api/map/upload":
                name = safe_name((q.get("name") or [""])[0])
                ext = (q.get("ext") or [""])[0].lower()
                if ext not in ("pgm", "yaml"):
                    return self._err("只收 .pgm / .yaml")
                if ext == "pgm":
                    w, h, _ = read_pgm_bytes(body)
                    dst = map_pgm(name)
                else:
                    dst = map_yaml(name)
                with open(dst, "wb") as fh:
                    fh.write(body)
                if ext == "pgm":
                    with LOCK:
                        CACHE.pop(name, None)
                return self._json({"ok": True, "msg": "上传成功: %s" % os.path.basename(dst),
                                   "name": name, "size": len(body)})
            if u.path == "/api/car/pull":
                cfg = car_cfg()
                if not cfg:
                    return self._err(car_hint())
                req = json.loads(body.decode("utf-8"))
                remote = req.get("remote")
                if not remote or ".." in remote:
                    return self._err("远端路径不合法")
                name = safe_name(req.get("name") or os.path.basename(remote)[:-4])
                os.makedirs(MAPS_DIR, exist_ok=True)
                rc, out = car_pscp_down(cfg, remote, map_pgm(name))
                if rc != 0:
                    return self._err("拉取失败: %s" % out.strip()[-200:])
                rc2, out2 = car_pscp_down(cfg, remote[:-4] + ".yaml", map_yaml(name))
                with LOCK:
                    CACHE.pop(name, None)
                return self._json({"ok": True, "name": name,
                                   "msg": "从车拉取成功: %s%s" % (name,
                                                                 "" if rc2 == 0 else "（没有 yaml，用默认参数）")})
            if u.path == "/api/car/push":
                cfg = car_cfg()
                if not cfg:
                    return self._err(car_hint())
                req = json.loads(body.decode("utf-8"))
                name = req.get("map") or ""
                folder = req.get("folder") or "src/racecar/map"
                target = safe_name(req.get("target") or "test_map")
                ws = cfg.get("remote_ws", "/home/bianbu/racecar")
                src = map_pgm(name)
                if not os.path.isfile(src):
                    return self._err("本地没有这张图: %s" % name)
                stamp = time.strftime("%Y%m%d_%H%M%S")
                remote_dir = ws.rstrip("/") + "/" + folder.strip("/")
                rc, out = car_plink(cfg, "cd %s && cp -f %s.pgm %s.pgm.bak_%s 2>/dev/null; "
                                         "cp -f %s.yaml %s.yaml.bak_%s 2>/dev/null; echo PUSH_READY"
                                    % (remote_dir, target, target, stamp,
                                       target, target, stamp), timeout=30)
                if rc != 0 or "PUSH_READY" not in out:
                    return self._err("车上备份失败（车在线吗？）: %s" % out.strip()[-200:])
                rc, out = car_pscp(cfg, src, "%s/%s.pgm" % (remote_dir, target))
                if rc != 0:
                    return self._err("传 pgm 失败: %s" % out.strip()[-200:])
                msg = "已推送 → 车上 %s/%s.pgm（车上旧图备份 .bak_%s）" % (folder, target, stamp)
                yml = map_yaml(name)
                if os.path.isfile(yml):
                    os.makedirs(OUT_DIR, exist_ok=True)
                    tmp = os.path.join(OUT_DIR, target + ".yaml")
                    with open(yml, "r", encoding="utf-8") as fh:
                        txt = fh.read()
                    txt = re.sub(r"(?m)^image:.*$", "image: %s.pgm" % target, txt) \
                          or ("image: %s.pgm\n" % target)
                    with open(tmp, "w", encoding="utf-8") as fh:
                        fh.write(txt)
                    rc, out = car_pscp(cfg, tmp, "%s/%s.yaml" % (remote_dir, target))
                    msg += "；yaml %s" % ("已同步" if rc == 0 else "同步失败")
                return self._json({"ok": True, "msg": msg, "stamp": stamp})
        except ValueError as exc:
            return self._err(exc)
        except json.JSONDecodeError as exc:
            return self._err("JSON 解析失败: %s" % exc)
        except OSError as exc:
            return self._err("本机文件错误: %s" % exc, 500)
        return self._send(404, "not found", "text/plain")


def read_pgm_bytes(body):
    """校验上传的 pgm 头部，返回 (w,h,data)"""
    fields, idx = [], 0
    while len(fields) < 4:
        while idx < len(body) and body[idx:idx + 1].isspace():
            idx += 1
        if body[idx:idx + 1] == b"#":
            while idx < len(body) and body[idx:idx + 1] != b"\n":
                idx += 1
            continue
        s = idx
        while idx < len(body) and not body[idx:idx + 1].isspace():
            idx += 1
        fields.append(body[s:idx])
    if fields[0] != b"P5":
        raise ValueError("不是 P5 的 PGM（本工具只支持 P5）")
    w, h = int(fields[1]), int(fields[2])
    if w * h > 40_000_000:
        raise ValueError("图太大了")
    return w, h, body


def main():
    class Server(ThreadingHTTPServer):
        daemon_threads = True

        def handle_error(self, request, client_address):
            exc = sys.exc_info()[1]
            if isinstance(exc, (ConnectionResetError, ConnectionAbortedError, BrokenPipeError)):
                return          # 浏览器关页面时的正常噪声，不刷屏
            ThreadingHTTPServer.handle_error(self, request, client_address)

    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8099)
    ap.add_argument("--host", default="127.0.0.1")
    args = ap.parse_args()
    os.makedirs(MAPS_DIR, exist_ok=True)
    os.makedirs(OUT_DIR, exist_ok=True)
    srv = Server((args.host, args.port), Handler)
    print("=" * 56, flush=True)
    print("  地图标注 / 地图管理   http://%s:%d" % (args.host, args.port), flush=True)
    print("  地图目录 %s" % MAPS_DIR, flush=True)
    print("  车端配置 %s" % ("已读 car.json" if car_cfg() else "无 car.json（车端功能会提示未配置）"), flush=True)
    print("  停止服务 Ctrl+C", flush=True)
    print("=" * 56, flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nbye", flush=True)


if __name__ == "__main__":
    sys.exit(main())
