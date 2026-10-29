#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""任务一全流程：推图 → 改速度 → 起 nav → 初始位姿 + 激光核对 → 小目标 → 全程。

只用标准库 + PuTTY 的 plink/pscp（和网页「一键推车」同一套）。

常用:
    python run_task1.py                       # 只做本地预检 + 看车在不在（不碰车）
    python run_task1.py --check               # 同上，另外把车上环境查一遍
    python run_task1.py --all                 # 全流程（中间停三次等你确认）
    python run_task1.py --all --yes           # 全流程不暂停（谨慎）
    python run_task1.py --dry --all           # 只打印要执行的命令，不连车

单步:
    --push            推地图(test_map) + out_test.csv
    --speed 0.30      改真正被加载的那份 nav yaml 的速度
    --nav             重启 nav.sh 并等到 ready
    --pose            发初始位姿 + 激光叠图打分
    --pose=x,y,yaw    同上，指定位姿（yaw 用度）
    --test 1.5        沿路线发一个 1.5 m 的小目标
    --go              起 go.py 跑全程（后台，日志 go.log）
    --status          车上现在什么状态
    --stop            急停：停 nav 控制 + 直接给底盘发零速

安全: --stop 只是软件急停，车边的人始终优先按物理急停。
"""
import argparse
import hashlib
import io
import json
import math
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import serve as S          # noqa: E402
import export_csv          # noqa: E402
import ackermann as AK     # noqa: E402

OUT = os.path.join(HERE, "out")
WS = "/home/bianbu/racecar"
MAP_DIR = "src/racecar/map"
TARGET = "test_map"
THR = 0.30
DRY = False
LOGF = None
CFG = None
STATE = {"map": None, "rows": [], "pose": None, "stamp": ""}


# ------------------------------------------------------------------ 小工具
def log(*a):
    line = " ".join(str(x) for x in a)
    print(line, flush=True)
    if LOGF and not LOGF.closed:
        LOGF.write(line + "\n")
        LOGF.flush()


def die(msg, code=1):
    log("")
    log("!! " + msg)
    raise SystemExit(code)


def hr(title=""):
    log("")
    log("=" * 72)
    if title:
        log(title)
        log("-" * 72)


def need_cfg():
    if DRY:
        return {"host": "10.42.0.241"}
    if not CFG:
        die("车端未配置：%s\n"
            "  1) copy car.example.json car.json\n"
            "  2) 改 plink / pscp 两行（Windows 默认 C:\\Program Files\\PuTTY\\）\n"
            "  3) python car_doctor.py 自检（双击 car_doctor.cmd 也行）"
            % (S.CAR_ERR or "car.json 不存在"))
    return CFG


def sh(cmd, timeout=60, quiet=False):
    """在车上跑一条命令，返回 (rc, output)。

    注意：plink 会把命令里的换行压成空格，多行脚本必须走 run_script()。
    """
    cmd = cmd.replace("\r", "")
    if "\n" in cmd:                      # 保险：单行化（多行脚本请用 run_script）
        cmd = "; ".join(x.strip() for x in cmd.splitlines() if x.strip())
    if DRY:
        log("  [给车] " + cmd)
        return 0, ""
    return S.car_plink(need_cfg(), cmd, timeout)


def run_script(name, text, timeout=180):
    """把一段 shell 脚本传上车再 bash 它（plink 不能直接发多行命令）。"""
    local = os.path.join(OUT, name)
    with open(local, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text if text.startswith("#!") else "#!/bin/bash\n" + text)
    remote = "/tmp/" + name
    rc, out = up(local, remote)
    if DRY:
        log("  [给车] sed -i 's/\\r$//' %s; bash %s" % (remote, remote))
        return 0, ""
    if rc != 0:
        return rc, "上传脚本 %s 失败: %s" % (name, out.strip()[-200:])
    return sh("sed -i 's/\r$//' %s 2>/dev/null; bash %s" % (remote, remote), timeout=timeout)


def sh_ros(cmd, timeout=90):
    """带 ROS 环境的命令。"""
    pre = (". /opt/ros/humble/setup.bash 2>/dev/null || . /opt/ros/*/setup.bash 2>/dev/null; "
           ". install/setup.bash 2>/dev/null; . install/local_setup.bash 2>/dev/null; ")
    return sh("cd %s && %s%s" % (WS, pre, cmd), timeout)


def up(local, remote, timeout=180):
    if DRY:
        log("  [上传] %s → %s" % (os.path.basename(local), remote))
        return 0, ""
    return S.car_pscp(need_cfg(), local, remote, timeout)


def down(remote, local, timeout=180):
    if DRY:
        log("  [下载] %s → %s" % (remote, os.path.basename(local)))
        return 0, ""
    return S.car_pscp_down(need_cfg(), remote, local, timeout)


def md5_local(path):
    h = hashlib.md5()
    with open(path, "rb") as fh:
        for b in iter(lambda: fh.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def md5_remote(path):
    rc, out = sh("md5sum %s 2>/dev/null" % path)
    if rc != 0:
        return ""
    m = re.match(r"\s*([0-9a-f]{32})", out)
    return m.group(1) if m else ""


def ask(prompt, default_yes=True):
    if DRY or YES:
        log("  ? " + prompt + "  → 自动继续（--yes/--dry）")
        return True
    try:
        a = input("  ? " + prompt + " [%s]: " % ("回车=是" if default_yes else "回车=否")).strip().lower()
    except EOFError:
        return False
    if not a:
        return default_yes
    return a not in ("n", "no", "否", "不")


# ------------------------------------------------------------------ 预检
def preflight(mapname, force=False):
    ent = S.load_map(mapname, fresh=True)
    if ent is None:
        die("本地没有这张图: %s（maps/ 下找不到 %s.pgm）" % (mapname, mapname))
    anno = S.load_anno(mapname)
    wps = anno.get("waypoints") or []
    if len(wps) < 2:
        die("%s 只有 %d 个路径点" % (mapname, len(wps)))

    rows = export_csv.rows_of(wps)
    rep = S.route_report(ent, wps, THR)
    STATE.update({"map": mapname, "rows": rows, "stamp": time.strftime("%Y%m%d_%H%M%S")})

    hr("1. 本地预检：%s" % mapname)
    log("  点 %d · 总长 %.2f m · 最窄 %.2f m · <%.2f m 的段 %d 个"
        % (len(wps), rep["len"], rep["min_clearance"], THR, rep["bad_count"]))
    log("  起终点距 %.2f m · 地图 %d×%d px · %.2f m/px · origin %s"
        % (_loop_gap(wps), ent["w"], ent["h"], ent["res"], ent["origin"]))
    bad = [s for s in rep["segments"] if s["bad"]]
    for s in bad:
        log("  !! 第 %d→%d 段最窄 %.2f m，在 %s"
            % (s["i"] + 1, s["i"] + 2, s["min_clearance"], s["at"]))
    if bad and not force:
        die("路线有 %d 段窄于 %.2f m，先修路线（或确认要跑就加 --force）" % (len(bad), THR))
    if not bad:
        log("  路线可跑 ✔")
    return rows


def _loop_gap(wps):
    if len(wps) < 2:
        return 0.0
    a, b = wps[-1], wps[0]
    return math.hypot(b["x"] - a["x"], b["y"] - a["y"])


# ------------------------------------------------------------------ 车在不在 / 环境
def car_online():
    if DRY:
        return True
    rc, out = sh("echo PING_OK; hostname; date +%H:%M:%S", timeout=15)
    return rc == 0 and "PING_OK" in out


def go_csv_path():
    """go.py 里 DEFAULT_CSV_PATH 的真实路径。"""
    if DRY:
        return WS + "/src/racecar/scripts/out_test.csv"
    rc, out = sh("grep -m1 DEFAULT_CSV_PATH %s/src/racecar/scripts/go.py 2>/dev/null" % WS)
    m = re.search(r"['\"](/[^'\"]+\.csv)['\"]", out or "")
    if m:
        return m.group(1)
    return WS + "/out_test.csv"


def step_check(rows):
    hr("2. 车上环境")
    if not car_online():
        die("连不上车（%s）。确认车开机、和电脑在同一个网络，再试" % ((CFG or {}).get("host", "?")))

    script = r"""#!/bin/bash
cd %(ws)s || exit 3
echo "--- 时间（车上的钟）---"; date
echo "--- nav.sh ---"; sed -n '1,12p' nav.sh 2>/dev/null
echo "--- launch（去掉注释行）---"
for f in $(find src -maxdepth 4 -name 'Run_nav.launch.py' 2>/dev/null); do
  echo "[$f]"
  grep -nE "param_dir|nav_.*\.yaml|test_map" "$f" | grep -v '^[[:space:]]*#' | head -8
done
echo "--- go.py 的 csv 默认路径 ---"
grep -nE "DEFAULT_CSV_PATH" src/racecar/scripts/go.py 2>/dev/null
echo "--- 航点 csv ---"
ls -l $(grep -m1 -oE "/[^'\"]+\.csv" src/racecar/scripts/go.py 2>/dev/null) 2>/dev/null || echo "(还没有)"
echo "--- 车上地图 ---"
ls -l src/racecar/map/test_map.pgm src/racecar/map/test_map.yaml 2>/dev/null
md5sum src/racecar/map/test_map.pgm 2>/dev/null
echo "--- 地图页当前地图（.active_map）---"
if [ -f .active_map ]; then echo "当前: $(cat .active_map)"; else echo "(没有 .active_map，默认 test_map)"; fi
ls -1 src/racecar/map/*.yaml 2>/dev/null | sed 's#.*/##' | tail -12
echo "--- install 里的地图（软链就不用管）---"
ls -l install/racecar/share/racecar/map/test_map.pgm 2>/dev/null
echo "--- 进程 ---"
pgrep -af '[n]av\.sh|[g]o\.py|[R]un_nav|[R]un_car|[r]acecar_web|[p]ublisher_imu_node|[r]elay\.py' | head -20
echo "--- ROS 节点 ---"
. /opt/ros/humble/setup.bash 2>/dev/null; . install/setup.bash 2>/dev/null
timeout 10 ros2 node list 2>&1 | head -20
echo "--- 关键话题 ---"
timeout 8 ros2 topic list 2>/dev/null | grep -E "^/(scan|cmd_vel|car_cmd_vel|initialpose|amcl_pose|map)$"
echo "--- END ---"
""" % {"ws": WS}
    rc, out = run_script("anno_diag.sh", script, timeout=150)
    log(out.strip() or "(没有输出，rc=%s)" % rc)

    if STATE["map"]:
        local = md5_local(S.map_pgm(STATE["map"]))
        remote = md5_remote("%s/%s/%s.pgm" % (WS, MAP_DIR, TARGET))
        if not remote:
            log("  车上还没有 %s/%s.pgm" % (MAP_DIR, TARGET))
        elif remote == local:
            log("  地图一致 ✔  车上 %s/%s.pgm 已经就是 %s" % (MAP_DIR, TARGET, STATE["map"]))
        else:
            log("  地图不一致 → 需要 --push（车上 %s… / 本地 %s…）" % (remote[:8], local[:8]))
    csvp = go_csv_path()
    log("  go.py 读的 csv: %s" % csvp)
    return out


# ------------------------------------------------------------------ 推图 + CSV
def step_push(mapname, rows):
    hr("3. 推地图 + 航点")
    stamp = STATE["stamp"]
    pgm = S.map_pgm(mapname)
    yml = S.map_yaml(mapname)
    if not os.path.isfile(pgm):
        die("本地没有 %s" % pgm)

    # yaml 里的 image 必须指向车上用的文件名
    txt = open(yml, encoding="utf-8").read() if os.path.isfile(yml) else ""
    if txt:
        txt = re.sub(r"(?m)^image:.*$", "image: %s.pgm" % TARGET, txt)
    else:
        txt = "image: %s.pgm\nresolution: %.3f\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n" % (
            TARGET, S.load_map(mapname)["res"])
    os.makedirs(OUT, exist_ok=True)
    tmpy = os.path.join(OUT, TARGET + ".yaml")
    with open(tmpy, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(txt)

    # CSV
    csv_txt = "\n".join("%.4f,%.4f,%.6f,%.6f" % r for r in rows) + "\n"
    tmpl = os.path.join(OUT, "out_test.csv")
    with open(tmpl, "w", encoding="utf-8", newline="") as fh:
        fh.write(csv_txt)
    with open(os.path.join(OUT, mapname + "_waypoints.csv"), "w", encoding="utf-8", newline="") as fh:
        fh.write(csv_txt)

    csv_remote = go_csv_path()
    log("  地图  %s → 车上 %s/%s.pgm（+ yaml）" % (mapname, MAP_DIR, TARGET))
    log("  航点  %d 点 → 车上 %s" % (len(rows), csv_remote))

    rc, out = sh("cd %s && mkdir -p %s && cp -f %s/%s.pgm %s/%s.pgm.bak_%s 2>/dev/null; "
                 "cp -f %s/%s.yaml %s/%s.yaml.bak_%s 2>/dev/null; "
                 "cp -f %s %s.bak_%s 2>/dev/null; echo BAK_OK"
                 % (WS, MAP_DIR, MAP_DIR, TARGET, MAP_DIR, TARGET, stamp,
                    MAP_DIR, TARGET, MAP_DIR, TARGET, stamp, csv_remote, csv_remote, stamp), timeout=60)
    if rc != 0 or ("BAK_OK" not in out and not DRY):
        die("车上备份失败（车在线吗？）: %s" % out.strip()[-300:])

    rc, out = up(pgm, "%s/%s/%s.pgm" % (WS, MAP_DIR, TARGET))
    if rc != 0:
        die("传 pgm 失败: %s" % out.strip()[-300:])
    rc, out = up(tmpy, "%s/%s/%s.yaml" % (WS, MAP_DIR, TARGET))
    if rc != 0:
        die("传 yaml 失败: %s" % out.strip()[-300:])
    rc, out = up(tmpl, csv_remote)
    if rc != 0:
        die("传 out_test.csv 失败: %s" % out.strip()[-300:])

    local_md5 = md5_local(pgm)
    remote_md5 = md5_remote("%s/%s/%s.pgm" % (WS, MAP_DIR, TARGET))
    if remote_md5 and remote_md5 != local_md5:
        die("推完 md5 对不上（车上 %s / 本地 %s），别跑" % (remote_md5[:8], local_md5[:8]))
    log("  pgm md5 %s ✔" % local_md5[:12])

    # install/ 里如果是真文件（不是软链接），也要同步一份，否则 nav 读的是旧图
    rc, out = sh("cd %s && n=0; "
                 "for f in $(find install -name '%s.pgm' 2>/dev/null); do "
                 "  [ -L \"$f\" ] || { cp -f %s/%s.pgm \"$f\" && n=$((n+1)); }; done; "
                 "for f in $(find install -name '%s.yaml' 2>/dev/null); do "
                 "  [ -L \"$f\" ] || { cp -f %s/%s.yaml \"$f\" && n=$((n+1)); }; done; "
                 "echo SYNCED=$n"
                 % (WS, TARGET, MAP_DIR, TARGET, TARGET, MAP_DIR, TARGET), timeout=60)
    m = re.search(r"SYNCED=(\d+)", out or "")
    log("  install/ 同步：%s 个真文件被覆盖（软链接不用管）" % (m.group(1) if m else "?"))
    rc, out = sh("wc -l < %s 2>/dev/null" % csv_remote, timeout=30)
    n_remote = (out or "").strip()
    if not n_remote.isdigit():
        log("  航点 CSV：本地 %d 行，首点 %s" % (len(rows), csv_txt.splitlines()[0]))
    elif n_remote == str(len(rows)):
        log("  车上 csv：%s 行 ✔  首点 %s" % (n_remote, csv_txt.splitlines()[0]))
    else:
        log("  !! 车上 csv 是 %s 行，本地 %d 行 —— 别跑，检查推送" % (n_remote, len(rows)))
    log("  车上旧文件都带了 .bak_%s 后缀" % stamp)


# ------------------------------------------------------------------ 改速度
# 车上的 nav_ThetaStar.yaml：只改 desired 不够——min_approach 0.50 会把速度顶回去，
# regulated_min 0.55 让转弯不掉速，前视 1.2 m 在 0.73 m 的通道里会切弯。
SPEED_PLAN = [
    ("desired_linear_vel", 0.30),
    ("min_approach_linear_velocity", 0.20),
    ("regulated_linear_scaling_min_speed", 0.15),
    ("lookahead_dist", 0.55),
    ("min_lookahead_dist", 0.40),
    ("max_lookahead_dist", 0.80),
    ("max_linear_vel", 0.35),
    ("max_speed_xy", 0.35),
    ("max_vel_x", 0.35),
    ("vx_max", 0.35),
]
SPEED_KEYS = tuple(k for k, _ in SPEED_PLAN)
SPEED_MAP = dict(SPEED_PLAN)


def find_params():
    """从 Run_nav.launch.py 里找「没被注释掉」的那份 nav yaml。"""
    if DRY:
        log("  (dry) 假定 Nav2 加载的是 nav_ThetaStar.yaml")
        return "nav_ThetaStar.yaml"
    rc, out = sh("cd %s && find src -maxdepth 5 -name 'Run_nav.launch.py' 2>/dev/null | head -3" % WS)
    launches = [l.strip() for l in (out or "").splitlines() if l.strip()]
    if not launches:
        die("车上 src/ 下找不到 Run_nav.launch.py")
    launch = launches[0]
    log("  launch: %s" % launch)

    local = os.path.join(OUT, "Run_nav.launch.py")
    rc, out = down("%s/%s" % (WS, launch), local)
    names = []
    if rc == 0 and os.path.isfile(local):
        for line in io.open(local, encoding="utf-8").read().splitlines():
            if line.lstrip().startswith("#"):
                continue
            names += re.findall(r"([A-Za-z0-9_]+\.yaml)", line.split("#", 1)[0])
    names = [n for n in dict.fromkeys(names) if n.startswith("nav")]
    log("  没被注释掉的 yaml: %s" % (", ".join(names) or "(没找到)"))
    for n in names:
        rc2, out2 = sh("ls %s/src/racecar/config/%s %s/install/racecar/share/racecar/config/%s 2>/dev/null | head -1"
                       % (WS, n, WS, n))
        if (out2 or "").strip():
            return n
    die("launch 里没有能用的 nav yaml，用 --params 指定")


def resolve_params(name):
    rc, out = sh("cd %s && find . -name '%s' 2>/dev/null | while read f; do readlink -f \"$f\"; done | sort -u"
                 % (WS, name))
    paths = [l.strip() for l in (out or "").splitlines() if l.strip().startswith("/")]
    return paths


def patch_speed(text, target):
    """只往小的方向改（幂等）。返回 (新文本, [(键, 原值, 新值)])。

    注意保留每一行自己的换行符：带行尾注释的行如果直接用正则重拼，很容易把 \n 吃掉，
    结果两行粘成一行，nav2 直接解析失败。
    """
    hits = []
    out = []

    def want(key):
        return target if key == "desired_linear_vel" else SPEED_MAP.get(key, target)

    for raw in text.splitlines(True):
        body, nl = raw, ""
        while body and body[-1] in "\r\n":
            nl = body[-1] + nl
            body = body[:-1]

        m = re.match(r"^(\s*)([A-Za-z_][A-Za-z0-9_]*)(\s*:\s*)([-+]?\d*\.?\d+)(\s*(?:#.*)?)$", body)
        if m and m.group(2) in SPEED_MAP:
            key = m.group(2)
            old = float(m.group(4))
            new = want(key)
            if old > new + 1e-9:
                hits.append((key, old, new))
                body = "%s%s%s%.2f%s" % (m.group(1), key, m.group(3), new, m.group(5) or "")
            out.append(body + nl)
            continue

        m2 = re.match(r"^(\s*)(max_velocity|min_velocity)(\s*:\s*)\[([^\]]+)\](.*)$", body)
        if m2:
            nums = [x.strip() for x in m2.group(4).split(",")]
            lim = 0.35
            try:
                v = float(nums[0])
            except (ValueError, IndexError):
                out.append(body + nl)
                continue
            if m2.group(2) == "max_velocity" and v > lim + 1e-9:
                nums[0] = "%.2f" % lim
                hits.append(("max_velocity[x]", v, lim))
                body = "%s%s%s[%s]%s" % (m2.group(1), m2.group(2), m2.group(3),
                                         ", ".join(nums), m2.group(5))
            elif m2.group(2) == "min_velocity" and v < -lim - 1e-9:
                nums[0] = "%.2f" % -lim
                hits.append(("min_velocity[x]", v, -lim))
                body = "%s%s%s[%s]%s" % (m2.group(1), m2.group(2), m2.group(3),
                                         ", ".join(nums), m2.group(5))
        out.append(body + nl)
    return "".join(out), hits


def step_speed(name, target):
    hr("4. 速度 → %.2f m/s" % target)
    if DRY:
        log("  (dry) 会从 launch 里找出真正加载的 nav yaml，把 %s 改成 %.2f"
            % ("/".join(SPEED_KEYS), target))
        return
    paths = resolve_params(name)
    if not paths:
        die("车上找不到 %s" % name)
    log("  实际文件: " + ", ".join(paths))
    log("  计划: " + ", ".join("%s=%.2f" % (k, v if k != "desired_linear_vel" else target)
                              for k, v in SPEED_PLAN))

    for p in paths:
        local = os.path.join(OUT, "params_" + os.path.basename(p))
        rc, out = down(p, local)
        if rc != 0:
            die("下载 %s 失败: %s" % (p, out.strip()[-200:]))
        txt = open(local, encoding="utf-8").read()
        new, hits = patch_speed(txt, target)
        vel_before = [l.strip() for l in txt.splitlines() if re.search(r"vel|speed", l, re.I)][:12]
        if not hits:
            log("  %s 已经是 ≤ %.2f，不用改" % (p, target))
            log("    相关行: " + " | ".join(vel_before))
            continue
        for k, old, newv in hits:
            log("    %-34s %6.2f → %.2f" % (k, old, newv))
        with open(local, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(new)
        rc, out = sh("cp -f %s %s.bak_%s && echo OK" % (p, p, STATE["stamp"]), timeout=30)
        if rc != 0 or "OK" not in out:
            die("备份 %s 失败: %s" % (p, out.strip()[-200:]))
        rc, out = up(local, p)
        if rc != 0:
            die("回传 %s 失败: %s" % (p, out.strip()[-200:]))
        log("  已写回（备份 %s.bak_%s）" % (p, STATE["stamp"]))

    rc, out = sh("cd %s && grep -nE 'vel|speed' $(find . -name '%s' | head -1) 2>/dev/null | head -15"
                 % (WS, name))
    log("  改完相关行:\n    " + "\n    ".join((out or "").strip().splitlines()))


# ------------------------------------------------------------------ 起 nav
def step_nav(wait_s=300):
    hr("5. 重启 nav")
    quiet_amcl_initial_pose()
    rc, out = sh("cd %s && ls -1 nav.sh scripts/nav.sh 2>/dev/null | head -1" % WS, timeout=30)
    navsh = (out or "").strip().splitlines()
    navsh = navsh[0].strip() if navsh else ""
    if not navsh:
        if DRY:
            navsh = "nav.sh"
        else:
            die("在 %s 下找不到 nav.sh（也看 scripts/nav.sh）。先确认车上工作区结构" % WS)
    log("  启动脚本: %s" % navsh)

    log("  先清掉旧的（go.py / nav.sh / Run_nav / Run_car），避免两套底盘抢话题")
    # 光杀 launch 不够：launch 被 kill 后，它拉起来的节点可能变成孤儿继续跑，
    # 两个 lslidar 抢同一个 /dev/laser 会让 /scan 掉到 4.6 Hz、数据还被切碎（踩过）。
    kill_patterns = ["[g]o.py", "[r]elay.py", "[n]av.sh", "[R]un_nav.launch.py",
                     "[R]un_car.launch.py", "[l]slidar_driver_node",
                     "[r]f2o_laser_odometry_node", "[r]acecar_driver_node",
                     "[p]ublisher_imu_node", "[c]omponent_container",
                     "[w]aypoint_cycle", "[m]ap_localizer.py"]
    rc, out = sh("; ".join("pkill -f '%s'" % p for p in kill_patterns) + "; sleep 4; "
                 + "; ".join("pkill -9 -f '%s'" % p for p in kill_patterns) + "; sleep 1; "
                 "rm -f /dev/shm/fastrtps_* 2>/dev/null; "
                 "pgrep -af '[l]slidar|[r]f2o|[r]acecar_driver|[c]omponent_container|[n]av.sh|[g]o.py' "
                 "|| echo ALL_CLEAR", timeout=60)
    log("  " + (out or "").strip().replace("\n", "\n  ")[-600:])

    # nav.sh 里直接调 ros2，必须先把 ROS 环境 source 好（交互终端里是 .bashrc 做的）
    wrapper = """#!/bin/bash
cd %s || exit 3
. /opt/ros/humble/setup.bash
. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null
echo "[run_nav] ros2=$(command -v ros2)"
exec bash %s
""" % (WS, navsh)
    local_tmp = os.path.join(OUT, "run_nav.sh")
    with open(local_tmp, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(wrapper)
    rc, out = up(local_tmp, "/tmp/run_nav.sh")
    if rc != 0 and not DRY:
        die("传 run_nav.sh 失败: %s" % out.strip()[-200:])
    log("  启动: bash %s（日志 ~/racecar/nav.log）" % navsh)
    rc, out = sh("cd %s && rm -f nav.log && "
                 "(nohup bash /tmp/run_nav.sh > nav.log 2>&1 < /dev/null & echo STARTED_$!)"
                 % WS, timeout=40)
    log("  " + (out or "").strip())
    if not DRY and "STARTED_" not in (out or ""):
        die("nav.sh 没起来，看看 nav.log")
    if DRY:
        log("  (dry) 会每 6 秒轮询一次 /navigate_to_pose + amcl/map_server 的 lifecycle")
        return

    t0 = time.time()
    ok_action = ok_amcl = False
    while time.time() - t0 < wait_s:
        time.sleep(6)
        rc, alive = sh("pgrep -f '[r]un_nav.sh|[n]av.sh|[R]un_nav.launch.py' | head -1", timeout=25)
        if not DRY and not (alive or "").strip():
            rc2, tail = sh("cd %s && tail -n 30 nav.log" % WS, timeout=30)
            log((tail or "").strip()[-2000:])
            die("nav 起来就退了（日志见上）。常见：ROS 环境没 source / 串口被占 / 地图坏")
        rc, out = sh_ros("timeout 8 ros2 action list 2>/dev/null | grep -c navigate_to_pose", timeout=40)
        ok_action = rc == 0 and (out or "").strip() not in ("", "0")
        if ok_action:
            rc2, out2 = sh_ros("timeout 8 ros2 lifecycle get /amcl 2>/dev/null", timeout=40)
            ok_amcl = "active" in (out2 or "")
            rc3, out3 = sh_ros("timeout 8 ros2 lifecycle get /map_server 2>/dev/null", timeout=40)
            if ok_amcl and "active" in (out3 or ""):
                break
        log("  …等了 %ds（action=%s amcl=%s）" % (int(time.time() - t0), ok_action, ok_amcl))

    if not (ok_action and ok_amcl):
        # ros2 CLI 的 DDS 发现在这块板子上时好时坏，用日志兜底：
        # localization + navigation 两个 lifecycle manager 都打出 "Managed nodes are active" 就算起来了
        rc, out = sh("cd %s && grep -c 'Managed nodes are active' nav.log 2>/dev/null" % WS, timeout=30)
        try:
            n_active = int((out or "0").strip().splitlines()[-1])
        except (ValueError, IndexError):
            n_active = 0
        log("  日志里 lifecycle 'Managed nodes are active' 出现 %d 次（该是 2 次）" % n_active)
        if n_active >= 2:
            log("  按日志判定 nav 已就绪 ✔（ros2 CLI 发现慢，不影响跑）")
            return
        rc, out = sh("cd %s && tail -n 50 nav.log" % WS, timeout=40)
        log((out or "").strip()[-3000:])
        die("nav 没就绪。先看上面的 nav.log；常见原因：地图文件坏 / launch 报错 / 底盘串口没起来")

    log("  nav 就绪 ✔（用了 %d s）" % int(time.time() - t0))
    rc, out = sh("cd %s && grep -nE 'nav_.*yaml|test_map|AMCL|error|Error|Failed' nav.log | tail -20" % WS,
                 timeout=40)
    log("  日志要点:\n    " + "\n    ".join((out or "").strip().splitlines()))


# ------------------------------------------------------------------ slam_toolbox 定位
SLAM_YAML = """slam_toolbox:
  ros__parameters:
    use_sim_time: false
    odom_frame: odom
    map_frame: map
    base_frame: base_footprint
    scan_topic: /scan
    mode: localization
    map_file_name: %(map)s
    map_start_pose: [%(x).3f, %(y).3f, %(yaw).3f]
    map_start_at_dock: true
    debug_logging: false
    throttle_scans: 1
    transform_publish_period: 0.02
    map_update_interval: 0.5
    resolution: 0.05
    max_laser_range: 8.0
    minimum_time_interval: 0.2
    transform_timeout: 0.5
    tf_buffer_duration: 30.0
    stack_size_to_use: 40000000
    enable_interactive_mode: false
    use_scan_matching: true
    use_scan_barycenter: true
    minimum_travel_distance: 0.1
    minimum_travel_heading: 0.1
    scan_buffer_size: 10
    scan_buffer_maximum_scan_distance: 8.0
    correlation_search_space_dimension: 0.5
    correlation_search_space_resolution: 0.01
    correlation_search_space_smear_deviation: 0.1
"""


def _start_car_stack():
    """起 Run_car（雷达 + 底盘 + IMU + RF2O），已经有就不重复起。"""
    rc, out = sh("pgrep -f '[l]slidar_driver_node' | head -1", timeout=20)
    if (out or "").strip():
        log("  雷达/底盘已经在跑，不重复启动")
        return
    wrapper = """#!/bin/bash
cd %s || exit 3
. /opt/ros/humble/setup.bash
. install/setup.bash 2>/dev/null
exec ros2 launch racecar Run_car.launch.py
""" % WS
    local = os.path.join(OUT, "run_car.sh")
    with open(local, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(wrapper)
    rc, out = up(local, "/tmp/run_car.sh")
    if rc != 0 and not DRY:
        die("传 run_car.sh 失败: %s" % out.strip()[-200:])
    sh("pkill -f '[R]un_car.launch.py'; sleep 2; cd %s && rm -f car.log && "
       "(nohup bash /tmp/run_car.sh > car.log 2>&1 < /dev/null & echo CAR_$!)" % WS, timeout=40)
    log("  等待雷达和里程计…")
    if DRY:
        log("  (dry) 会轮询 /scan 直到出现")
        return
    for _ in range(30):
        time.sleep(3)
        rc, out = sh_ros("timeout 8 ros2 topic list 2>/dev/null | grep -cE '^/scan$'", timeout=30)
        if (out or "").strip().endswith("1"):
            log("  /scan 已发布 ✔")
            return
    rc, out = sh("cd %s && tail -n 20 car.log" % WS, timeout=30)
    log((out or "").strip()[-1500:])
    die("雷达/底盘没起来")


def quiet_amcl_initial_pose():
    """别让 AMCL 插手 map→odom。

    - tf_broadcast: false —— AMCL 不再发 map→odom（位姿由自带定位节点发）
    - set_initial_pose: False —— 启动时不按 (0,0,0) 抢着发一次
    注意行尾可能带中文注释，正则要允许 True 后面跟东西。
    """
    try:
        name = find_params()
        paths = resolve_params(name)
    except SystemExit:
        log("  (找不到 nav yaml，跳过 AMCL 处理)")
        return
    for path in paths:
        local = os.path.join(OUT, "amcl_" + os.path.basename(path))
        rc, out = down(path, local)
        if rc != 0:
            continue
        txt = io.open(local, encoding="utf-8").read()
        new_txt = re.sub(r"(?m)^(\s*)tf_broadcast:\s*[Tt]rue\b", r"\1tf_broadcast: false", txt)
        new_txt = re.sub(r"(?m)^(\s*)set_initial_pose:\s*True\b", r"\1set_initial_pose: False", new_txt)
        if new_txt == txt:
            log("  %s 的 AMCL 已经静音（tf_broadcast=false）" % os.path.basename(path))
            continue
        io.open(local, "w", encoding="utf-8", newline="\n").write(new_txt)
        rc, out = sh("cp -f %s %s.bak_slam && echo OK" % (path, path), timeout=30)
        if rc != 0 or "OK" not in out:
            die("备份 %s 失败" % path)
        rc, out = up(local, path)
        if rc != 0:
            die("回传 %s 失败" % path)
        log("  已静音 AMCL 的 TF 广播（备份 %s.bak_slam）" % os.path.basename(path))


def ensure_fastdds():
    """把 UDP-only 的 Fast DDS profile 推到 /tmp（/tmp 重启会清空，缺了会回落到 SHM）。"""
    local = os.path.join(HERE, "fastdds_udp.xml")
    if not os.path.isfile(local):
        return
    rc, out = sh("test -f /tmp/fastdds_udp.xml && echo HAVE || echo MISS", timeout=20)
    if "HAVE" in (out or ""):
        return
    rc, out = up(local, "/tmp/fastdds_udp.xml")
    if rc == 0:
        log("  已补 /tmp/fastdds_udp.xml（UDP-only，避免 SHM 脏）")
    else:
        log("  ⚠ /tmp/fastdds_udp.xml 传不上去：%s" % (out or "").strip()[-120:])


def step_install():
    """把控制台/循迹要用的脚本装到车上（换场地/重装后跑一次）。"""
    hr("装工具脚本到车上")
    target = WS + "/src/racecar/scripts"
    for f in ("path_follower.py", "pursuit_geom.py", "map_localizer.py",
              "scan_match.py", "ackermann.py", "waypoint_follower.py",
              "steer_probe.py", "car_params.json"):
        rc, out = up(os.path.join(HERE, f), "%s/%s" % (target, f))
        if rc != 0 and not DRY:
            die("传 %s 失败: %s" % (f, out.strip()[-200:]))
        log("  %s ✔" % f)
    # 圆弧化路线 → 控制台/节点默认的 out_smooth.csv
    smooth_local = os.path.join(OUT, "test_map_run_smooth.csv")
    if os.path.isfile(smooth_local):
        rc, out = up(smooth_local, "%s/out_smooth.csv" % target)
        if rc != 0 and not DRY:
            die("传 out_smooth.csv 失败: %s" % out.strip()[-200:])
        log("  out_smooth.csv ✔（圆弧化路线）")
    else:
        log("  ⚠ 缺 %s；先跑 python route_smooth.py test_map_run" % smooth_local)
    rc, out = up(os.path.join(HERE, "map_static.sh"), WS + "/map_static.sh")
    if rc != 0 and not DRY:
        die("传 map_static.sh 失败")
    sh("chmod +x %s/map_static.sh" % WS, timeout=20)
    log("  map_static.sh ✔")
    log("  控制台地图页的「启动定位 / 加载地图 / 发车」就是跑这些脚本。")


def step_loc(pose_arg=None):
    """自带的扫描匹配定位：直接发 map→odom（AMCL 坏、slam_toolbox 缺 posegraph 时的兜底）。"""
    hr("自带定位（扫描匹配 → map→odom）")
    ensure_fastdds()
    quiet_amcl_initial_pose()
    _start_car_stack()

    if pose_arg and pose_arg != "@default":
        try:
            parts = [float(v) for v in pose_arg.split(",")]
            assert len(parts) == 3
        except (ValueError, AssertionError):
            die("--loc 要写 x,y,yaw度，例如 --loc=-7.10,4.50,-27")
    else:
        x, y, yaw = _default_pose()
        parts = [x, y, math.degrees(yaw)]
        log("  起始位姿用第 1 个航点：(%.2f, %.2f, %.1f°)" % tuple(parts))

    for f in ("map_localizer.py", "scan_match.py", "pose_probe.py"):
        rc, out = up(os.path.join(HERE, f), "/tmp/" + f)
        if rc != 0 and not DRY:
            die("传 %s 失败: %s" % (f, out.strip()[-200:]))

    map_yaml = "%s/%s/%s.yaml" % (WS, MAP_DIR, TARGET)
    # 默认（--target 没显式改）跟随地图页的「当前地图」；.active_map 指到哪张就用哪张。
    if TARGET == "test_map":
        rc, out = sh("cat %s/.active_map 2>/dev/null" % WS, timeout=15)
        act = (out or "").strip()
        if act:
            rc, chk = sh("test -f %s/%s/%s.yaml && echo yes" % (WS, MAP_DIR, act), timeout=15)
            if "yes" in (chk or ""):
                map_yaml = "%s/%s/%s.yaml" % (WS, MAP_DIR, act)
                log("  当前地图（地图页 .active_map）：%s" % act)
            else:
                log("  .active_map 指向 %s，但车上没有这张图；仍用 %s" % (act, TARGET))
    wrapper = """#!/bin/bash
cd %s || exit 3
. /opt/ros/humble/setup.bash
. install/setup.bash 2>/dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp.xml
exec python3 /tmp/map_localizer.py --map %s --start=%s --rate 3.0 --freeze-flag /tmp/loc_hold
""" % (WS, map_yaml, ",".join("%.3f" % v for v in parts))
    local = os.path.join(OUT, "run_loc.sh")
    with open(local, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(wrapper)
    rc, out = up(local, "/tmp/run_loc.sh")
    if rc != 0 and not DRY:
        die("传 run_loc.sh 失败: %s" % out.strip()[-200:])
    sh("pkill -f '[m]ap_localizer.py'; pkill -f '[l]ocalization_slam_toolbox_node'; "
       "rm -f /tmp/loc_hold; [ -f /tmp/loc_hold_wanted ] && touch /tmp/loc_hold; sleep 2; "
       "cd %s && rm -f loc.log && (nohup bash /tmp/run_loc.sh > loc.log 2>&1 < /dev/null & "
       "echo LOC_$!)" % WS, timeout=40)

    if DRY:
        log("  (dry) 会等 map→base_footprint 建好后打印位姿")
        return "@dry"
    for _ in range(15):
        time.sleep(3)
        rc, out = sh_ros("timeout 30 python3 /tmp/pose_probe.py 2>/dev/null", timeout=45)
        m = re.search(r"POSE\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)", out or "")
        if m:
            log("  ✔ 定位已建立：%s" % m.group(0))
            log("  对照起始位姿 (%.2f, %.2f, %.1f°) —— 差得多说明起点/朝向填错了" % tuple(parts))
            rc2, tail = sh("cd %s && tail -n 5 loc.log" % WS, timeout=30)
            log("  " + (tail or "").strip().replace("\n", "\n  ")[-600:])
            log("")
            log("  打开 http://%s:8088 的地图页：蓝色车头三角 + 红色激光点，激光要和墙重合"
                % ((CFG or {}).get("host", "10.42.0.241")))
            return m.group(0)
        log("  …等定位建立")
    rc, out = sh("cd %s && tail -n 30 loc.log" % WS, timeout=30)
    log((out or "").strip()[-2000:])
    die("自带定位没起来，看上面的 loc.log")


def step_slam(pose_arg=None):
    """用 slam_toolbox 的 localization 模式吃现成地图做定位（AMCL 在这块板子上是坏的）。"""
    hr("slam_toolbox 定位（替代 AMCL）")
    quiet_amcl_initial_pose()
    _start_car_stack()

    if pose_arg and pose_arg != "@default":
        try:
            parts = [float(v) for v in pose_arg.split(",")]
            assert len(parts) == 3
            x, y, yaw = parts[0], parts[1], math.radians(parts[2])
        except (ValueError, AssertionError):
            die("--slam 要写 x,y,yaw度，例如 --slam=-7.10,4.50,-27")
    else:
        x, y, yaw = _default_pose()
        log("  起始位姿用第 1 个航点：(%.2f, %.2f, %.1f°)" % (x, y, math.degrees(yaw)))

    cfg_txt = SLAM_YAML % {"map": "%s/%s/%s" % (WS, MAP_DIR, TARGET), "x": x, "y": y, "yaw": yaw}
    local = os.path.join(OUT, "slam_loc.yaml")
    with open(local, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(cfg_txt)
    rc, out = up(local, "/tmp/slam_loc.yaml")
    if rc != 0 and not DRY:
        die("传 slam_loc.yaml 失败: %s" % out.strip()[-200:])

    wrapper = """#!/bin/bash
cd %s || exit 3
. /opt/ros/humble/setup.bash
. install/setup.bash 2>/dev/null
exec ros2 run slam_toolbox localization_slam_toolbox_node --ros-args --params-file /tmp/slam_loc.yaml
""" % WS
    local = os.path.join(OUT, "run_slam.sh")
    with open(local, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(wrapper)
    rc, out = up(local, "/tmp/run_slam.sh")
    if rc != 0 and not DRY:
        die("传 run_slam.sh 失败: %s" % out.strip()[-200:])
    sh("pkill -f '[l]ocalization_slam_toolbox_node'; sleep 2; "
       "cd %s && rm -f slam.log && (nohup bash /tmp/run_slam.sh > slam.log 2>&1 < /dev/null & "
       "echo SLAM_$!)" % WS, timeout=40)

    # 等 map -> base_footprint 能查
    probe = "timeout 30 python3 /tmp/pose_probe.py 2>/dev/null"
    rc, out = up(os.path.join(HERE, "pose_probe.py"), "/tmp/pose_probe.py")
    if rc != 0 and not DRY:
        log("  (pose_probe 没传上去，跳过位姿核对)")
    pose = ""
    if DRY:
        log("  (dry) 会轮询 map→base_footprint，建好后打印位姿")
        return "@dry"
    for _ in range(20):
        time.sleep(3)
        rc, out = sh_ros(probe, timeout=45)
        m = re.search(r"POSE\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)", out or "")
        if m:
            pose = m.group(0)
            break
        log("  …等 slam_toolbox 建好 map→base（还没）")
    if not pose:
        rc, out = sh("cd %s && tail -n 25 slam.log" % WS, timeout=30)
        log((out or "").strip()[-1500:])
        die("slam_toolbox 没给出 map→base。看上面的 slam.log")

    log("  ✔ 定位已建立：%s" % pose)
    log("  对照起始位姿 (%.2f,  %.2f,  %.1f°) —— 差得多说明起点/朝向填错了" %
        (x, y, math.degrees(yaw)))
    log("")
    log("  现在打开 http://%s:8088 的地图页：应该能看到蓝色车头三角 + 红色激光点，"
        "激光要和图上的墙重合" % ((CFG or {}).get("host", "10.42.0.241")))
    return pose



# ------------------------------------------------------------------ 初始位姿
def _default_pose():
    r0 = STATE["rows"][0]
    return r0[0], r0[1], 2 * math.atan2(r0[2], r0[3])


def publish_pose(x, y, yaw):
    qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
    cov = ("[0.25, 0, 0, 0, 0, 0, 0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "
           "0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.0685]")
    msg = ('{header: {frame_id: "map"}, pose: {pose: {position: {x: %.3f, y: %.3f, z: 0.0}, '
           'orientation: {x: 0.0, y: 0.0, z: %.6f, w: %.6f}}, covariance: %s}}'
           % (x, y, qz, qw, cov))
    # 注意：amcl 的 /initialpose 订阅是 BEST_EFFORT，而且 --once 会在 DDS 发现完成前就发完，
    # 实测这样发 AMCL 收不到（日志里没有 initialPoseReceived）。连发几条。
    rc, out = sh_ros("timeout 25 ros2 topic pub -r 2 --times 3 /initialpose "
                     "geometry_msgs/msg/PoseWithCovarianceStamped '%s' 2>&1 | tail -3" % msg, timeout=40)
    return rc, out


def read_pose():
    rc, out = sh_ros("timeout 12 ros2 topic echo /amcl_pose --once 2>/dev/null", timeout=40)
    txt = out or ""
    pos = re.search(r"position:\s*\n\s*x:\s*(-?[\d.]+)\s*\n\s*y:\s*(-?[\d.]+)", txt)
    q = re.search(r"orientation:\s*\n\s*x:\s*(-?[\d.eE+-]+)\s*\n\s*y:\s*(-?[\d.eE+-]+)\s*\n"
                  r"\s*z:\s*(-?[\d.eE+-]+)\s*\n\s*w:\s*(-?[\d.eE+-]+)", txt)
    if not pos or not q:
        return None
    z, w = float(q.group(3)), float(q.group(4))
    return float(pos.group(1)), float(pos.group(2)), 2 * math.atan2(z, w)


def scan_dump():
    """推一次性脚本上车，跑一帧 /scan 转 map 帧，拉回来。返回 dict 或 None。"""
    local_py = os.path.join(HERE, "scan_dump.py")
    rc, out = up(local_py, "/tmp/scan_dump.py")
    if rc != 0:
        log("  !! 推 scan_dump.py 失败: %s" % out.strip()[-200:])
        return None
    rc, out = sh_ros("rm -f /tmp/scan_map.json; timeout 30 python3 /tmp/scan_dump.py", timeout=60)
    log("  " + (out or "").strip().replace("\n", "\n  ")[-800:])
    local_json = os.path.join(OUT, "scan_%s.json" % STATE["stamp"])
    try:
        os.remove(local_json)
    except OSError:
        pass
    rc, out = down("/tmp/scan_map.json", local_json)
    if rc != 0 or not os.path.isfile(local_json):
        log("  !! 没拿到扫描数据")
        return None
    try:
        return json.load(open(local_json, encoding="utf-8"))
    except ValueError:
        return None


_DT_OCC = "_dt_occ"


def _scan_dt(ent):
    """到「墙的表面」的距离（只算真障碍 0，且要求旁边是自由格 254）。

    直接用 occupied 的 DT 会有个大平台：墙是 2~3 格厚的，扫描点滑进墙里 0.1 m 还是 0 分，
    搜索就会随便挑一个偏的位姿。只留「表面」这一圈，分数才有唯一的最低点。
    """
    dt = ent.get(_DT_OCC)
    if dt is None:
        w, h, data = ent["w"], ent["h"], ent["data"]
        surf = [0] * (w * h)
        for r in range(h):
            for c in range(w):
                i = r * w + c
                if data[i] != 0:
                    continue
                if (c > 0 and data[i - 1] == 254) or (c + 1 < w and data[i + 1] == 254) \
                        or (r > 0 and data[i - w] == 254) or (r + 1 < h and data[i + w] == 254):
                    surf[i] = 1
        dt = S.chamfer_dt(surf, w, h)
        ent[_DT_OCC] = dt
    return dt


def _scan_stats(ent, pts, base, dx=0.0, dy=0.0, dyaw=0.0):
    dt = _scan_dt(ent)
    res, w, h = ent["res"], ent["w"], ent["h"]
    ox, oy = ent["origin"][0], ent["origin"][1]
    bx, by = base[0], base[1]
    c, s = math.cos(dyaw), math.sin(dyaw)
    ds = []
    for px, py in pts:
        rx, ry = px - bx, py - by
        qx = bx + dx + c * rx - s * ry
        qy = by + dy + s * rx + c * ry
        col = int(round((qx - ox) / res))
        row = int(round(h - (qy - oy) / res))
        if 0 <= col < w and 0 <= row < h:
            ds.append(dt[row * w + col] * res)
        else:
            ds.append(1.5)
    if not ds:
        return None
    ds.sort()
    n = len(ds)
    med = ds[n // 2]
    good = sum(1 for d in ds if d < 0.15) / float(n)
    k = max(1, int(n * 0.6))
    robust = sum(ds[:k]) / k
    return {"med": med, "good": good, "robust": robust, "n": n}


def best_fit(ent, pts, base, coarse=1.0, step=0.1, yaw_range=0.35):
    """在 base 附近搜「扫描最贴合地图」的位姿修正量 (dx, dy, dyaw)。

    打分用「最小的 60% 距离的均值」：扫描里总有些点打在人/锥桶/未建图的东西上，
    取最小的 60% 能把这些外点丢掉。
    """
    def try_(dx, dy, dyaw):
        st = _scan_stats(ent, pts, base, dx, dy, dyaw)
        if not st:
            return
        # DT 是 5 cm 一格的，很多位姿分数完全一样；同分时偏向「修正量最小」，
        # 免得在一个平台里随便挑一个偏得最远的
        key = st["robust"] + 1e-3 * (abs(dx) + abs(dy) + 0.5 * abs(dyaw))
        if key < best[4] - 1e-12:
            best[:] = [dx, dy, dyaw, st, key]

    st0 = _scan_stats(ent, pts, base)
    best = [0.0, 0.0, 0.0, st0, st0["robust"]]
    n = int(coarse / step)
    ny = int(yaw_range / 0.0875)
    for ix in range(-n, n + 1):
        for iy in range(-n, n + 1):
            for iw in range(-ny, ny + 1):
                try_(ix * step, iy * step, iw * 0.0875)
    for stp, wstp in ((0.03, 0.012), (0.01, 0.004)):
        cx, cy, cw = best[0], best[1], best[2]
        for ix in range(-4, 5):
            for iy in range(-4, 5):
                for iw in range(-4, 5):
                    try_(cx + ix * stp, cy + iy * stp, cw + iw * wstp)
    return tuple(best[:4])


def scan_check(base):
    """跑一帧激光，和地图对一遍。返回 (dx, dy, dyaw, stats)。"""
    hr("6. 激光核对（扫描 vs 地图）")
    data = scan_dump()
    if not data or not data.get("pts"):
        log("  跳过自动核对（拿不到扫描）。请自己在 RViz/8088 控制台看：激光和墙要重合")
        return None

    ent = S.load_map(STATE["map"], fresh=True)
    pts = data["pts"]
    rb = data.get("robot") or list(base)
    log("  扫描 %d 点 · AMCL 当前位姿 (%.2f, %.2f, %.1f°)"
        % (len(pts), rb[0], rb[1], math.degrees(rb[2])))

    st0 = _scan_stats(ent, pts, rb)
    log("  按当前位姿：中位偏差 %.2f m · %.0f%% 的点离墙 <0.15 m"
        % (st0["med"], st0["good"] * 100))
    if st0["med"] <= 0.10 and st0["good"] >= 0.60:
        log("  贴合 ✔ 不用改")
        return (0.0, 0.0, 0.0, st0)

    log("  对不上，在附近搜（±1.0 m / ±20°）…")
    dx, dy, dyaw, st = best_fit(ent, pts, rb)
    x, y, yaw = rb[0] + dx, rb[1] + dy, rb[2] + dyaw
    log("  最佳修正：dx %+.2f m · dy %+.2f m · dyaw %+.1f° → 中位偏差 %.2f m · %.0f%% 贴合"
        % (dx, dy, math.degrees(dyaw), st["med"], st["good"] * 100))
    log("  建议位姿：--pose=%.2f,%.2f,%.1f" % (x, y, math.degrees(yaw)))
    if max(abs(dx), abs(dy)) > 0.95:
        log("  !! 修正量顶到了搜索边界（±1 m）：说明起点可能压根不在这附近，别靠自动修正")
    if st["med"] > 0.20:
        log("  !! 还是对不上：先别跑。检查起点是不是在这张图里、雷达有没有被挡、地图是不是这张")
    elif st["med"] > 0.10 or abs(dx) > 0.12 or abs(dy) > 0.12:
        log("  △ 偏差偏大，建议按上面的建议位姿重发一次")
    else:
        log("  可以接受 ✔")
    return (dx, dy, dyaw, st)


def step_pose(pose_arg, auto):
    hr("6'. 初始位姿")
    if pose_arg and pose_arg != "@default":
        try:
            parts = [float(v) for v in pose_arg.split(",")]
            assert len(parts) == 3
        except (ValueError, AssertionError):
            die("--pose 要写 x,y,yaw度，例如 --pose=-7.10,4.50,-27")
        x, y, yaw = parts[0], parts[1], math.radians(parts[2])
    else:
        x, y, yaw = _default_pose()
        log("  没指定位姿，用第 1 个航点当默认：")
        log("    起点附近：第1点 (-6.98, 4.85) · 最后一点 (-7.23, 4.13)（首尾相距 %.2f m）"
            % _loop_gap([{"x": r[0], "y": r[1]} for r in STATE["rows"]]))
        log("    车停在起点框里更靠后的位置，就用 --pose=-7.10,4.50,-27 这样指一下")
    log("  发布 /initialpose：(%.3f, %.3f, %.1f°)" % (x, y, math.degrees(yaw)))
    rc, out = publish_pose(x, y, yaw)
    log("  " + (out or "").strip()[-300:])
    if not DRY:
        time.sleep(4)
    p = read_pose()
    if p and (abs(p[0] - x) > 0.30 or abs(p[1] - y) > 0.30):
        log("  AMCL 没接受（现在还在 (%.2f, %.2f, %.1f°)），再发一次…"
            % (p[0], p[1], math.degrees(p[2])))
        publish_pose(x, y, yaw)
        if not DRY:
            time.sleep(3)
        p = read_pose()
    if p:
        log("  AMCL 收到： (%.2f, %.2f, %.1f°)" % (p[0], p[1], math.degrees(p[2])))
        if abs(p[0] - x) > 0.30 or abs(p[1] - y) > 0.30:
            log("  !! 还是没接受：确认 /initialpose 有订阅者（ros2 topic info /initialpose -v）")
        x, y, yaw = p
    else:
        log("  (没读到 /amcl_pose，可能 AMCL 还没更新；仍按发布值核对)")

    res = scan_check((x, y, yaw))
    if res and auto:
        dx, dy, dyaw, st = res
        if abs(dx) > 0.12 or abs(dy) > 0.12 or abs(dyaw) > 0.06:
            nx, ny, nyaw = x + dx, y + dy, yaw + dyaw
            log("  --auto：按最佳修正重发一次 (%.2f, %.2f, %.1f°)" % (nx, ny, math.degrees(nyaw)))
            publish_pose(nx, ny, nyaw)
            if not DRY:
                time.sleep(4)
            res = scan_check((nx, ny, nyaw))
    STATE["pose"] = res
    return res


# ------------------------------------------------------------------ 小目标
def point_at(rows, dist):
    acc = 0.0
    for i in range(len(rows) - 1):
        x0, y0 = rows[i][0], rows[i][1]
        x1, y1 = rows[i + 1][0], rows[i + 1][1]
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1e-6:
            continue
        if acc + L >= dist:
            t = (dist - acc) / L
            return (x0 + (x1 - x0) * t, y0 + (y1 - y0) * t,
                    math.atan2(y1 - y0, x1 - x0), i + 1)
        acc += L
    x, y, qz, qw = rows[-1]
    return x, y, 2 * math.atan2(qz, qw), len(rows) - 1


def send_goal(x, y, yaw, timeout_s=120):
    qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
    msg = ('{pose: {header: {frame_id: "map"}, pose: {position: {x: %.3f, y: %.3f, z: 0.0}, '
           'orientation: {x: 0.0, y: 0.0, z: %.6f, w: %.6f}}}}' % (x, y, qz, qw))
    rc, out = sh_ros("timeout %d ros2 action send_goal /navigate_to_pose "
                     "nav2_msgs/action/NavigateToPose '%s'" % (timeout_s, msg), timeout=timeout_s + 30)
    return out or ""


def step_test(dist):
    hr("7. 小目标试跑 %.1f m" % dist)
    rows = STATE["rows"]
    x, y, yaw, seg = point_at(rows, dist)
    log("  目标 (%.2f, %.2f, %.1f°)（在第 %d 段上）" % (x, y, math.degrees(yaw), seg))

    # 底盘听 /car_cmd_vel，nav2 发 /cmd_vel，平时是 go.py 在中间转发。
    # 小目标时 go.py 还没起（起了它就整条路线跑起来了），所以先挂一个临时转发器。
    script = """#!/bin/bash
cd %s || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null
exec python3 /tmp/relay.py
""" % WS
    local = os.path.join(OUT, "run_relay.sh")
    with open(local, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(script)
    rc, out = up(os.path.join(HERE, "relay.py"), "/tmp/relay.py")
    if rc != 0:
        die("传 relay.py 失败: %s" % out.strip()[-200:])
    rc, out = up(local, "/tmp/run_relay.sh")
    if rc != 0:
        die("传 run_relay.sh 失败: %s" % out.strip()[-200:])
    rc, out = sh("pkill -f '[r]elay.py'; sleep 1; chmod +x /tmp/run_relay.sh; "
                 "cd %s && rm -f relay.log && (nohup bash /tmp/run_relay.sh > relay.log 2>&1 "
                 "< /dev/null & echo RELAY_$!)" % WS, timeout=40)
    if DRY:
        log("  (dry) 会起临时转发器 /cmd_vel → /car_cmd_vel，再发目标")
    else:
        ok = False
        for _ in range(8):
            time.sleep(2)
            rc, out = sh("pgrep -af '[r]elay.py' | head -3", timeout=30)
            if (out or "").strip():
                ok = True
                break
            log("  …等转发器起来")
        if not ok:
            rc2, tail = sh("cd %s && tail -n 20 relay.log" % WS, timeout=30)
            log((tail or "").strip()[-800:])
            die("临时转发器没起来（/cmd_vel → /car_cmd_vel）。没有它车根本不会动")
        log("  临时转发器已起：/cmd_vel → /car_cmd_vel")

    for _ in range(12):
        rc, aout = sh_ros("timeout 10 ros2 action info /navigate_to_pose 2>/dev/null | grep -c 'Action servers: 1'",
                          timeout=30)
        if not DRY and (aout or "").strip().endswith("1"):
            break
        log("  …等 /navigate_to_pose 的 action server")
        time.sleep(5)
    else:
        if not DRY:
            rc, aout = sh_ros("timeout 10 ros2 action info /navigate_to_pose 2>/dev/null", timeout=30)
            log((aout or "").strip())
            die("没有 /navigate_to_pose 服务器（nav2 没起来或又掉了），先 --nav 重来")

    log("  发 /navigate_to_pose …（车会动，人站急停旁边）")
    out = send_goal(x, y, yaw, timeout_s=120)
    log((out or "").strip()[-1500:])

    # 收尾：杀掉转发器 + 补零速，免得它拿着最后一帧指令继续走
    sh("pkill -f '[r]elay.py'", timeout=30)
    sh_ros("timeout 8 ros2 topic pub -r 10 --times 10 /car_cmd_vel geometry_msgs/msg/Twist "
           "'{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'", timeout=20)

    if "SUCCEEDED" in out:
        log("  小目标成功 ✔")
        log("  注意：车现在停在前方 %.1f m 处，go.py 会先掉头回到第 1 点再开始跑（多花 ~10 秒）。" % dist)
        log("        不想让它掉头，就把车推回起点框，重跑 --pose 再 --go。")
        return True
    if "ABORTED" in out or "CANCELED" in out or "failed" in out.lower():
        log("  !! 小目标失败：先别跑全程。看 nav.log / 代价地图是不是把路堵了")
        return False
    log("  ? 没解析到结果，自己看上面的输出")
    return None


# ------------------------------------------------------------------ 全程
def step_go():
    hr("8. 跑全程（go.py）")
    script = """#!/bin/bash
cd %s || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null
echo "[go] cwd=$(pwd) csv=$(wc -l < out_test.csv 2>/dev/null) 行"
exec ros2 run racecar go.py
""" % WS
    local = os.path.join(OUT, "run_go.sh")
    with open(local, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(script)
    rc, out = up(local, "/tmp/run_go.sh")
    if rc != 0:
        die("传 run_go.sh 失败: %s" % out.strip()[-200:])
    rc, out = sh("pkill -f '[g]o.py'; pkill -f '[r]elay.py'; sleep 1; chmod +x /tmp/run_go.sh; "
                 "cd %s && rm -f go.log && (nohup bash /tmp/run_go.sh > go.log 2>&1 < /dev/null & "
                 "echo GO_STARTED_$!)" % WS, timeout=40)
    log("  " + (out or "").strip())
    if not DRY:
        time.sleep(8)
    rc, out = sh("cd %s && tail -n 40 go.log" % WS, timeout=40)
    log("  go.log:\n    " + "\n    ".join((out or "").strip().splitlines()))
    log("")
    log("  已经在后台跑。盯日志:  python run_task1.py --status")
    log("  要停:            python run_task1.py --stop      （或直接按车上的物理急停）")


def step_follow(extra=""):
    """自己的循迹：waypoint_follower.py 直接发 /car_cmd_vel（不用 nav2）。

    extra 是原样传给路径节点的参数，例如：
      --follow="--dry"
      --follow="--vcruise 0.12 --max-travel 0.30"
      --follow="--vcruise 0.18"
    注意：不带 --dry 就是**真的会让车走**。
    """
    hr("自己的循迹（阿克曼 waypoint_follower，绕开 nav2）")
    ensure_fastdds()
    if "--log-csv" not in extra:
        extra = (extra + " --log-csv /tmp/follow.csv").strip()
    if "--status-file" not in extra:
        extra = (extra + " --status-file /tmp/follow_status.json").strip()
    if "--dry" not in extra:
        log("  ⚠ 这次是**真发速度**：车会按航点走。手放急停，确认场地没人。")

    # 新节点 + 控制核心 + 参数 + 路线，都先传到 /tmp，避免车端旧文件混用
    route_local = os.path.join(OUT, "test_map_run_smooth.csv")
    if not os.path.isfile(route_local):
        die("缺 %s；先在 PC 上跑 python route_smooth.py test_map_run" % route_local)
    for f in ("waypoint_follower.py", "ackermann.py", "car_params.json"):
        rc, out = up(os.path.join(HERE, f), "/tmp/" + f)
        if rc != 0 and not DRY:
            die("传 %s 失败: %s" % (f, out.strip()[-200:]))
    rc, out = up(route_local, "/tmp/racecar_route.csv")
    if rc != 0 and not DRY:
        die("传路线失败: %s" % out.strip()[-200:])
    try:
        route_len = AK.Route(AK.load_route_csv(route_local)).total
    except Exception:  # noqa: BLE001
        route_len = 0.0
    log("  路线 /tmp/racecar_route.csv（smooth，%.2f m）" % route_len)

    script = """#!/bin/bash
cd %s || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp.xml
exec python3 -u /tmp/waypoint_follower.py \
  --route /tmp/racecar_route.csv --params /tmp/car_params.json %s
""" % (WS, extra)
    local = os.path.join(OUT, "run_follow.sh")
    with open(local, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(script)
    rc, out = up(local, "/tmp/run_follow.sh")
    if rc != 0 and not DRY:
        die("传 run_follow.sh 失败: %s" % out.strip()[-200:])
    rc, out = sh("pkill -f '[w]aypoint_follower.py'; pkill -f '[p]ath_follower.py'; sleep 1; "
                 "chmod +x /tmp/run_follow.sh; "
                 "cd %s && rm -f follow.log && (nohup bash /tmp/run_follow.sh > follow.log 2>&1 "
                 "< /dev/null & echo FOLLOW_$!)" % WS, timeout=40)
    log("  " + (out or "").strip())
    if not DRY:
        time.sleep(7)
    rc, out = sh("cd %s && tail -n 60 follow.log" % WS, timeout=40)
    log("  follow.log:\n    " + "\n    ".join((out or "").strip().splitlines()))
    log("")
    log("  已经在后台跑。盯日志:  python run_task1.py --status")
    log("  轨迹在车上 /tmp/follow.csv，跑完用 --pull 取回来")
    log("  要停:            python run_task1.py --stop")


def step_steer(extra=""):
    """静态打舵标定：linear.x 恒为 0，只发 angular.z。

    extra 原样传给 steer_probe.py，例如：
      --steer="--values=0.77"
      --steer="--values=-0.77 --seconds 2"
      --steer="--values=0.30,0.55,0.77"
    """
    hr("静态打舵标定（车不会平移，手放急停）")
    ensure_fastdds()
    rc, out = sh("pgrep -af '[w]aypoint_follower.py|[p]ath_follower.py|[g]o.py' || true",
                 timeout=20)
    if (out or "").strip():
        die("还有循迹/导航在跑，会抢 /car_cmd_vel：\n    %s\n  先 python run_task1.py --stop"
            % (out or "").strip())
    rc, out = up(os.path.join(HERE, "steer_probe.py"), "/tmp/steer_probe.py")
    if rc != 0 and not DRY:
        die("传 steer_probe.py 失败: %s" % out.strip()[-200:])
    log("  提醒：全车通电、底盘在跑；车不会前进，但中位偏差可能让它轻微动。")
    log("  看前轮：正 angular.z 朝左 = steer_sign 1；朝右 = steer_sign -1。")
    rc, out = sh_ros("python3 -u /tmp/steer_probe.py %s" % extra, timeout=600)
    log("  " + "\n  ".join((out or "").strip().splitlines()))
    log("")
    log("  量完把 δmax（取左右较小值）和 steer_sign 填进 car_params.json，")
    log("  再跑 python test_ackermann_unit.py 和 test_ackermann.py --route smooth")


def step_pull():
    """把循迹的轨迹 CSV 和 follow.log 取回 PC 的 out/ 目录。"""
    hr("取回循迹轨迹 / 日志")
    os.makedirs(OUT, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    for remote, name in (("/tmp/follow.csv", "follow_%s.csv" % ts),
                         (WS + "/follow.log", "follow_%s.log" % ts)):
        local = os.path.join(OUT, name)
        rc, out = down(remote, local)
        if rc == 0:
            log("  %s → %s" % (remote, local))
        else:
            log("  %s 取不回来：%s" % (remote, (out or "").strip()[-160:]))


# ------------------------------------------------------------------ 状态 / 急停
def step_status():
    hr("状态")
    rc, out = sh("cd %s && echo '--- 进程 ---'; pgrep -af '[n]av.sh|[g]o.py|[p]ath_follower.py|[w]aypoint_follower.py|[R]un_nav|[R]un_car'; "
                 "echo '--- follow.log ---'; tail -n 12 follow.log 2>/dev/null; "
                 "echo '--- nav.log ---'; tail -n 12 nav.log 2>/dev/null; "
                 "echo '--- go.log ---'; tail -n 20 go.log 2>/dev/null" % WS, timeout=60)
    log((out or "").strip())
    rc, out = sh_ros("timeout 10 ros2 lifecycle get /amcl 2>/dev/null; "
                     "timeout 10 ros2 lifecycle get /bt_navigator 2>/dev/null", timeout=40)
    log("  生命周期: " + " | ".join((out or "").strip().splitlines()))
    p = read_pose()
    log("  位姿: %s" % (("(%.2f, %.2f, %.1f°)" % (p[0], p[1], math.degrees(p[2]))) if p else "读不到"))


def step_stop(keep_nav=False):
    hr("急停")
    log("  0) 先停自己的循迹（它直接往 /car_cmd_vel 发速度）")
    sh("pkill -f '[w]aypoint_follower.py'; pkill -f '[p]ath_follower.py'; sleep 1; "
       "pgrep -af '[w]aypoint_follower.py|[p]ath_follower.py' || echo FOLLOW_STOPPED",
       timeout=20)
    log("  1) 先让 go.py 转发零速（它在 /cmd_vel → /car_cmd_vel 之间）")
    sh_ros("timeout 8 ros2 topic pub -r 10 --times 12 /cmd_vel geometry_msgs/msg/Twist "
           "'{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'", timeout=20)
    log("  2) 直接给底盘发零速（绕过 go.py）")
    sh_ros("timeout 8 ros2 topic pub -r 10 --times 20 /car_cmd_vel geometry_msgs/msg/Twist "
           "'{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'", timeout=20)
    if not keep_nav:
        log("  3) 停 nav（控制器的 /cmd_vel 没了）")
        sh("pkill -f '[R]un_nav.launch.py'; pkill -f '[n]av.sh'; sleep 1; "
           "pgrep -af '[R]un_nav|[n]av.sh' || echo NAV_STOPPED", timeout=30)
        sh_ros("timeout 8 ros2 topic pub -r 10 --times 12 /car_cmd_vel geometry_msgs/msg/Twist "
               "'{linear: {x: 0.0}, angular: {z: 0.0}}'", timeout=20)
    log("  4) 停 go.py")
    sh("pkill -f '[g]o.py'; pkill -f '[r]elay.py'; sleep 1; pgrep -af '[g]o.py|[r]elay.py' || echo GO_STOPPED", timeout=30)
    log("  完成。物理急停永远优先。")


# ------------------------------------------------------------------ main
YES = False


def main():
    global DRY, YES, LOGF, CFG, TARGET, MAP_DIR
    argv = sys.argv[1:]
    # 让 --pose -6.9,4.8,-27 这种写法也能用
    fixed = []
    i = 0
    while i < len(argv):
        if argv[i] in ("--pose", "--speed", "--test") and i + 1 < len(argv) \
                and not argv[i + 1].startswith("-"):
            fixed.append(argv[i] + "=" + argv[i + 1])
            i += 2
            continue
        fixed.append(argv[i])
        i += 1
    argv = fixed

    ap = argparse.ArgumentParser(add_help=True, description="任务一全流程")
    ap.add_argument("--map", default="test_map_run")
    ap.add_argument("--target", default=TARGET)
    ap.add_argument("--dir", default=MAP_DIR)
    ap.add_argument("--params", default="", help="手动指定 nav yaml 文件名")
    ap.add_argument("--pose", nargs="?", const="@default", default=None,
                    help="x,y,yaw度；不写就用第 1 个航点")
    ap.add_argument("--slam", nargs="?", const="@default", default=None,
                    help="用 slam_toolbox 定位（需要 .posegraph，一般没有）")
    ap.add_argument("--loc", nargs="?", const="@default", default=None,
                    help="用自带的扫描匹配定位（推荐，替代 AMCL）；可带 x,y,yaw度")
    ap.add_argument("--speed", nargs="?", const="0.30", default=None)
    ap.add_argument("--test", nargs="?", const="1.5", default=None)
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--install", action="store_true", help="把循迹/定位脚本装到车上")
    ap.add_argument("--push", action="store_true")
    ap.add_argument("--nav", action="store_true")
    ap.add_argument("--go", action="store_true")
    ap.add_argument("--follow", nargs="?", const="", default=None,
                    help="自己的循迹（绕开 nav2）；值原样传给节点，例如 --follow=\"--dry\"")
    ap.add_argument("--steer", nargs="?", const="", default=None,
                    help="静态打舵标定（车不动）；例如 --steer=\"--values=0.30,0.55,0.77\"")
    ap.add_argument("--status", action="store_true")
    ap.add_argument("--pull", action="store_true", help="取回 /tmp/follow.csv 和 follow.log")
    ap.add_argument("--stop", action="store_true")
    ap.add_argument("--keep-nav", action="store_true")
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--auto", action="store_true", help="激光核对后自动按最佳修正重发位姿")
    ap.add_argument("--yes", action="store_true")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--dry", action="store_true", help="只打印命令，不连车")
    a = ap.parse_args(argv)

    TARGET, MAP_DIR = a.target, a.dir
    DRY, YES = a.dry, a.yes
    CFG = S.car_cfg()

    os.makedirs(OUT, exist_ok=True)
    logf = os.path.join(OUT, "run_%s.log" % time.strftime("%Y%m%d_%H%M%S"))
    LOGF = open(logf, "w", encoding="utf-8")

    try:
        if a.stop:
            step_stop(a.keep_nav)
            return
        if a.status:
            step_status()
            return
        if a.pull:
            step_pull()
            return

        rows = preflight(a.map, a.force)

        if a.all:
            step_check(rows)
            step_push(a.map, rows)
            step_speed(a.params or find_params(), 0.30)
            step_nav()
            if not ask("车现在确实停在起点框里、朝向也对吗？", True):
                die("好，先把车摆好再重跑 --all（或用 --pose=x,y,yaw 指定）")
            # AMCL 在这台车上坏掉，定位统一走自带的扫描匹配
            step_loc(a.loc if a.loc is not None else (a.pose or "@default"))
            log("")
            log("  打开 http://%s:8088 的地图页看一眼：蓝色车头三角 + 红色激光点，"
                "激光要和墙重合" % ((CFG or {}).get("host", "10.42.0.241")))
            if not ask("控制台里激光和墙对得上、车头方向也对吗？", True):
                die("先别跑。用 --slam=x,y,yaw 重来一次，把车实际位置/朝向填进去")
            step_test(float(a.test) if a.test else 1.5)
            if not ask("小目标的方向/位姿对吗？要开始全程吗？", True):
                log("  已停下。要单独跑全程: --go")
                return
            step_go()
            return

        done = False
        if a.check:
            step_check(rows)
            done = True
        if a.install:
            step_install()
            done = True
        if a.push:
            step_push(a.map, rows)
            done = True
        if a.speed is not None:
            step_speed(a.params or find_params(), float(a.speed))
            done = True
        if a.nav:
            step_nav()
            done = True
        if a.slam is not None:
            step_slam(a.slam)
            done = True
        if a.loc is not None:
            step_loc(a.loc)
            done = True
        if a.pose is not None:
            step_pose(a.pose, a.auto)
            done = True
        if a.test is not None:
            step_test(float(a.test))
            done = True
        if a.go:
            step_go()
            done = True
        if a.steer is not None:
            step_steer(a.steer)
            done = True
        if a.follow is not None:
            step_follow(a.follow)
            done = True
        if not done:
            log("")
            log("  只做了本地预检。要动车的步骤：")
            log("    --check 看车上环境 / --push 推图 / --speed 0.30 改速度 / --nav 起导航")
            log("    --loc 自带扫描匹配定位（推荐）/ --slam slam_toolbox / --pose 给 AMCL 发位姿")
            log("    --test 1.5 小目标 / --go 全程")
            log("    --steer=\"--values=0.30,0.55,0.77\" 静态打舵标定（车不动）")
            log("    或者一条 --all（会停三次等你确认）")
            log("")
            log("  这条图导出: python export_csv.py %s --stdout" % a.map)
    finally:
        print("", flush=True)
        print("日志: %s" % logf, flush=True)
        if LOGF:
            LOGF.close()


if __name__ == "__main__":
    main()
