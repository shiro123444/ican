"""One-click competition command runner with live log streaming and dynamic asset scanning."""
from collections import deque
import json
import os
import re
import shlex
import signal
import subprocess
import threading
import time

IS_POSIX = hasattr(os, "setsid")

DEFAULT_RACE_COMMANDS = [
    {
        "id": "race_v7",
        "label": "一键跑正式比赛 (v7)",
        "desc": "自动按当前选择的路线/地图/视觉参数启动并实时输出日志",
        "group": "比赛",
        "primary": True,
        "cmd": "PLAN_FILE={{PLAN_JSON}} FIELD_YAML={{MAP_YAML}} LIGHT_BACKEND={{LIGHT_BACKEND}} EXTRA_ARGS=\"{{EXTRA_ARGS}}\" bash {{WS}}/go_task1_v7.sh",
    },
    {
        "id": "race_direct",
        "label": "直接跑 task1_ros.py",
        "desc": "直接运行所选路线和地图（自动跳过 SHA256/几何拦截）",
        "group": "比赛",
        "cmd": "python3 -u {{TDIR}}/task1_ros.py {{PLAN_JSON}} --field {{MAP_YAML}} --arm --no-checks {{EXTRA_ARGS}}",
    },
    {
        "id": "vision_horizontal",
        "label": "启动平式红绿灯视觉",
        "desc": "释放网页摄像头并启动 horizontal 模式视觉节点",
        "group": "准备",
        "cmd": "curl -s -X POST 'http://127.0.0.1:8088/api/camera?on=0&sec=600' >/dev/null || true; pkill -TERM -f '[y]olo_traffic_light_node.py' 2>/dev/null || true; sleep 0.3; export PYTHONPATH={{TDIR}}:{{WS}}:${PYTHONPATH:-}; python3 -u {{TDIR}}/yolo_traffic_light_node.py --ros-args -p light_backend:={{LIGHT_BACKEND}}",
    },
    {
        "id": "vision_yolo",
        "label": "启动 YOLO 模型识别",
        "desc": "使用下方所选 .onnx 模型文件启动红绿灯识别",
        "group": "准备",
        "cmd": "curl -s -X POST 'http://127.0.0.1:8088/api/camera?on=0&sec=600' >/dev/null || true; pkill -TERM -f '[y]olo_traffic_light_node.py' 2>/dev/null || true; sleep 0.3; export PYTHONPATH={{TDIR}}:{{WS}}:${PYTHONPATH:-}; python3 -u {{TDIR}}/yolo_traffic_light_node.py --ros-args -p light_backend:=yolo -p model_path:={{MODEL_PATH}}",
    },
    {
        "id": "chassis_up",
        "label": "启动底盘 + 雷达 + IMU",
        "desc": "拉起 Run_car.launch.py",
        "group": "准备",
        "cmd": "cd {{WS}} && ros2 launch racecar Run_car.launch.py",
    },
    {
        "id": "map_gmapping",
        "label": "启动 GMapping 建图",
        "desc": "自带底盘 + RF2O + GMapping（新场地建图）",
        "group": "建图",
        "cmd": "cd {{WS}} && bash gmapping.sh",
    },
    {
        "id": "map_save",
        "label": "保存当前新地图",
        "desc": "把 /map 存成带时间戳的新图到 src/racecar/map/",
        "group": "建图",
        "cmd": "NAME=field_$(date +%Y%m%d_%H%M%S); ros2 run nav2_map_server map_saver_cli -f {{WS}}/src/racecar/map/$NAME && echo \"SAVED=$NAME\"",
    },
    {
        "id": "bb_start",
        "label": "开启黑匣子 (20Hz)",
        "desc": "调用 8088 接口开始记录黑匣子 CSV",
        "group": "记录",
        "cmd": "curl -s -X POST 'http://127.0.0.1:8088/api/blackbox/start?name=race_lap&hz=20' && echo",
    },
    {
        "id": "bb_stop",
        "label": "停止黑匣子",
        "desc": "结束记录并自动落盘 CSV",
        "group": "记录",
        "cmd": "curl -s -X POST 'http://127.0.0.1:8088/api/blackbox/stop' && echo",
    },
    {
        "id": "cleanup",
        "label": "清理残留进程",
        "desc": "强杀重复的 SLAM / 底盘 / 雷达 / IMU",
        "group": "维护",
        "cmd": "bash {{WS}}/cleanup_dup.sh",
    },
    {
        "id": "diag_status",
        "label": "查看状态与话题",
        "desc": "检查节点、话题、进程、负载和日志",
        "group": "维护",
        "cmd": "echo '=== 负载 ==='; uptime; echo '=== 关键进程 ==='; pgrep -af 'racecar_web|replayd|blackboxd|racecar_driver|lslidar|publisher_imu|gmapping|rf2o|task1_ros|yolo_traffic_light' || true; echo '=== ROS 话题 ==='; timeout 5 ros2 topic list 2>&1 || true; echo '=== 比赛日志尾部 ==='; tail -n 20 {{TDIR}}/lap_latest/race.log 2>/dev/null || true",
    },
    {
        "id": "restart_services",
        "label": "重启回放 / 黑匣子",
        "desc": "升级脚本后一键重启后台服务",
        "group": "维护",
        "cmd": "cd {{WS}} && bash replay_restart.sh && bash blackbox_restart.sh && echo 'OK'",
    },
]


def task_dir(workspace):
    ws = os.path.abspath(workspace or os.path.expanduser("~/racecar"))
    parent = os.path.dirname(ws)
    cand = os.path.join(parent, "task1-camera-Wcm32fs9")
    if os.path.isdir(cand):
        return cand
    try:
        for name in sorted(os.listdir(parent)):
            if name.startswith("task1-"):
                full = os.path.join(parent, name)
                if os.path.isdir(full):
                    return full
    except OSError:
        pass
    return ws


def _cmds_file(workspace):
    return os.path.join(os.path.abspath(workspace or "."), "race_commands.json")


def _default_file():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "race_commands.json")


def _clean_items(items):
    clean = []
    for idx, it in enumerate(items):
        if not isinstance(it, dict):
            continue
        label = str(it.get("label") or "").strip()
        cmd = str(it.get("cmd") or "").strip()
        if not label or not cmd:
            continue
        clean.append({
            "id": str(it.get("id") or f"cmd_{idx+1}").strip(),
            "label": label,
            "desc": str(it.get("desc") or "").strip(),
            "group": str(it.get("group") or "自定义").strip(),
            "primary": bool(it.get("primary")),
            "cmd": cmd,
        })
    return clean


def load_commands(workspace):
    for path in (_cmds_file(workspace), _default_file()):
        try:
            with open(path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            items = data.get("commands") if isinstance(data, dict) else data
            if isinstance(items, list) and items:
                clean = _clean_items(items)
                if clean:
                    return {"commands": clean, "source": path}
        except (OSError, ValueError, TypeError):
            continue
    return {"commands": [dict(c) for c in DEFAULT_RACE_COMMANDS], "source": "builtin"}


def save_commands(workspace, items):
    if not isinstance(items, list):
        raise ValueError("commands 必须是数组")
    clean = _clean_items(items)
    fp = _cmds_file(workspace)
    os.makedirs(os.path.dirname(fp) or ".", exist_ok=True)
    tmp = fp + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump({"version": 1, "commands": clean}, fh, ensure_ascii=False, indent=2)
    os.replace(tmp, fp)
    return {"commands": clean, "source": fp}


def reset_commands(workspace):
    try:
        os.remove(_cmds_file(workspace))
    except OSError:
        pass
    return load_commands(workspace)


def scan_assets(workspace, active_map_name=""):
    ws = os.path.abspath(workspace or os.path.expanduser("~/racecar"))
    tdir = task_dir(ws)
    maps, plans, models, scripts = [], [], [], []
    seen = set()

    def add_unique(target, path):
        rp = os.path.abspath(path)
        if rp in seen:
            return
        seen.add(rp)
        try:
            st = os.stat(rp)
            target.append({"path": rp, "name": os.path.basename(rp), "mtime": int(st.st_mtime), "size": int(st.st_size)})
        except OSError:
            pass

    for d in (os.path.join(ws, "src", "racecar", "map"), os.path.join(ws, "maps"), ws):
        if os.path.isdir(d):
            try:
                for name in os.listdir(d):
                    if name.endswith(".yaml") and os.path.isfile(os.path.join(d, name[:-5] + ".pgm")):
                        add_unique(maps, os.path.join(d, name))
            except OSError:
                pass

    plan_dirs = [tdir, ws]
    rel_root = os.path.join(ws, "competition", "releases")
    if os.path.isdir(rel_root):
        try:
            for sub in sorted(os.listdir(rel_root), reverse=True)[:8]:
                p = os.path.join(rel_root, sub)
                if os.path.isdir(p):
                    plan_dirs.append(p)
        except OSError:
            pass
    for d in plan_dirs:
        if os.path.isdir(d):
            try:
                for name in os.listdir(d):
                    if name.startswith("plan") and name.endswith(".json"):
                        add_unique(plans, os.path.join(d, name))
            except OSError:
                pass

    for d in (tdir, ws, os.path.join(ws, "src", "racecar", "RedandGreen"), os.path.join(ws, "RedandGreen"), os.path.join(ws, "models")):
        if os.path.isdir(d):
            try:
                for name in os.listdir(d):
                    if name.endswith(".onnx"):
                        add_unique(models, os.path.join(d, name))
            except OSError:
                pass

    for d in (ws, tdir):
        if os.path.isdir(d):
            try:
                for name in os.listdir(d):
                    if name.endswith(".sh") and ("task1" in name or "go_" in name or name in ("car.sh", "gmapping.sh", "cartographer.sh", "cleanup_dup.sh")):
                        add_unique(scripts, os.path.join(d, name))
            except OSError:
                pass

    for arr in (maps, plans, models, scripts):
        arr.sort(key=lambda x: x["mtime"], reverse=True)

    active_map = ""
    if active_map_name:
        for m in maps:
            if os.path.splitext(m["name"])[0] == active_map_name:
                active_map = m["path"]
                break

    return {
        "ws": ws,
        "tdir": tdir,
        "active_map": active_map or (maps[0]["path"] if maps else ""),
        "default_plan": plans[0]["path"] if plans else "",
        "default_model": models[0]["path"] if models else "",
        "maps": maps,
        "plans": plans,
        "models": models,
        "scripts": scripts,
    }


def _expand(template, vars_map):
    return re.sub(r"\{\{([A-Z0-9_]+)\}\}", lambda m: str(vars_map.get(m.group(1), "")), template)


class RaceRunner:
    def __init__(self, get_workspace):
        self._get_ws = get_workspace
        self.lock = threading.Lock()
        self.proc = None
        self.cmd = ""
        self.label = ""
        self.started_at = 0.0
        self.ended_at = 0.0
        self.rc = None
        self.seq = 0
        self.lines = deque(maxlen=2000)

    def _append(self, text):
        now = time.strftime("%H:%M:%S")
        with self.lock:
            self.seq += 1
            self.lines.append({"seq": self.seq, "t": now, "text": text})
        try:
            ws = self._get_ws()
            with open(os.path.join(ws, "runner_latest.log"), "a", encoding="utf-8", errors="replace") as fh:
                fh.write(f"[{now}] {text}\n")
        except OSError:
            pass

    def running(self):
        with self.lock:
            return bool(self.proc is not None and self.proc.poll() is None)

    def start(self, raw_cmd, label="", vars_map=None):
        raw_cmd = str(raw_cmd or "").strip()
        if not raw_cmd:
            raise ValueError("命令不能为空")
        ws = os.path.abspath(self._get_ws())
        tdir = task_dir(ws)
        full_vars = {
            "WS": ws,
            "TDIR": tdir,
            "MAP_YAML": "",
            "PLAN_JSON": "",
            "MODEL_PATH": "",
            "LIGHT_BACKEND": "horizontal",
            "EXTRA_ARGS": "",
        }
        if isinstance(vars_map, dict):
            for k, v in vars_map.items():
                if v is not None:
                    full_vars[str(k).upper()] = str(v)
        cmd = _expand(raw_cmd, full_vars)

        if self.running():
            self.stop("被新命令替换")
            time.sleep(0.2)

        with self.lock:
            self.cmd = cmd
            self.label = str(label or "终端指令").strip()
            self.started_at = time.time()
            self.ended_at = 0.0
            self.rc = None
        self._append(f"$ [{self.label}] {cmd}")

        if IS_POSIX:
            wrapped = (
                f"cd {shlex.quote(ws)} 2>/dev/null || true; "
                "[ -f /opt/ros/humble/setup.bash ] && . /opt/ros/humble/setup.bash >/dev/null 2>&1 || true; "
                f"[ -f {shlex.quote(ws + '/install/setup.bash')} ] && . {shlex.quote(ws + '/install/setup.bash')} >/dev/null 2>&1 || true; "
                f"{cmd}"
            )
            popen_args = ["bash", "-lc", wrapped]
            kw = {"start_new_session": True}
        else:
            popen_args = ["cmd.exe", "/c", cmd]
            kw = {}

        proc = subprocess.Popen(
            popen_args,
            cwd=ws if os.path.isdir(ws) else None,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            bufsize=1,
            text=True,
            encoding="utf-8",
            errors="replace",
            **kw,
        )
        with self.lock:
            self.proc = proc

        def pump():
            try:
                if proc.stdout is not None:
                    for line in iter(proc.stdout.readline, ""):
                        self._append(line.rstrip("\r\n"))
            except Exception as exc:  # noqa: BLE001
                self._append(f"[runner] 读取输出异常: {exc}")
            finally:
                rc = proc.wait()
                with self.lock:
                    if self.proc is proc:
                        self.rc = rc
                        self.ended_at = time.time()
                self._append(f"[退出] rc={rc}")

        threading.Thread(target=pump, daemon=True).start()
        return self.status(since=0, include_lines=False)

    def stop(self, reason="用户停止"):
        with self.lock:
            proc = self.proc
        if proc is None or proc.poll() is not None:
            return False, "当前没有在跑的命令"
        self._append(f"[停止] {reason} (pid={proc.pid})")
        steps = (("SIGINT", getattr(signal, "SIGINT", signal.SIGTERM), 1.5),
                 ("SIGTERM", signal.SIGTERM, 1.0),
                 ("SIGKILL", getattr(signal, "SIGKILL", signal.SIGTERM), 0.5))
        for sig_name, sig, wait_s in steps:
            if proc.poll() is not None:
                break
            try:
                if IS_POSIX:
                    os.killpg(proc.pid, sig)
                elif sig_name == "SIGKILL":
                    proc.kill()
                else:
                    proc.terminate()
            except ProcessLookupError:
                break
            except Exception:  # noqa: BLE001
                pass
            deadline = time.time() + wait_s
            while time.time() < deadline and proc.poll() is None:
                time.sleep(0.05)
        return True, "已发送停止信号"

    def clear(self):
        with self.lock:
            self.lines.clear()

    def status(self, since=0, include_lines=True):
        with self.lock:
            running = bool(self.proc is not None and self.proc.poll() is None)
            pid = self.proc.pid if running else None
            end_t = time.time() if running else (self.ended_at or self.started_at)
            elapsed = round(max(0.0, end_t - self.started_at), 1) if self.started_at else 0.0
            out = {
                "ok": True,
                "running": running,
                "pid": pid,
                "label": self.label,
                "cmd": self.cmd,
                "rc": self.rc,
                "elapsed": elapsed,
                "seq": self.seq,
            }
            if include_lines:
                out["lines"] = [ln for ln in self.lines if ln["seq"] > since]
            return out
