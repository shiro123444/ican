#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""forward.py —— 跨平台本机 -> 小车 8088 端口转发管理（macOS / Linux / Windows）。

模式：
  relay（默认）本机 TCP 中继 pc/lan_relay.py（保留真实来源 IP，能完整操作开关与安全锁）
  ssh          OpenSSH / PuTTY -L 本地转发（车端看到 127.0.0.1，会被 REMOTE_LOCK 限制动作）

用法：
    python3 pc/forward.py start [--car-ip 10.42.0.241] [--port 8088] [--mode relay|ssh]
    python3 pc/forward.py stop [--port 8088]
    python3 pc/forward.py status [--port 8088]
"""
import argparse
import os
import shutil
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request

PC_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(PC_DIR)
ANNO_DIR = os.path.join(ROOT, "map_anno")
for d in (PC_DIR, ANNO_DIR):
    if d not in sys.path:
        sys.path.insert(0, d)
import car_ssh   # noqa: E402
import net_util  # noqa: E402


def _pid_file(port):
    return os.path.join(PC_DIR, "forward_%d.pid" % int(port))


def _log_file(port):
    return os.path.join(PC_DIR, "forward_%d.log" % int(port))


def _read_pid_meta(port):
    p = _pid_file(port)
    if not os.path.isfile(p):
        return None, None
    try:
        lines = [x.strip() for x in open(p, "r", encoding="utf-8").read().splitlines()]
    except OSError:
        return None, None
    pid = int(lines[0]) if lines and lines[0].isdigit() else None
    cleanup = lines[1] if len(lines) > 1 and lines[1] else None
    return pid, cleanup


def _write_pid_meta(port, pid, cleanup_dir=None):
    with open(_pid_file(port), "w", encoding="utf-8", newline="\n") as fh:
        fh.write("%d\n" % int(pid))
        if cleanup_dir:
            fh.write("%s\n" % cleanup_dir)


def _pid_alive(pid):
    if not pid or pid <= 0:
        return False
    if os.name == "nt":
        try:
            p = subprocess.run(["tasklist", "/FI", "PID eq %d" % pid, "/NH"],
                               capture_output=True, text=True, timeout=3)
            return str(pid) in (p.stdout or "")
        except OSError:
            return False
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def _terminate_pid(pid, timeout=3.0):
    if not _pid_alive(pid):
        return
    if os.name == "nt":
        try:
            subprocess.run(["taskkill", "/F", "/PID", str(pid)],
                           capture_output=True, timeout=5)
        except OSError:
            pass
        return
    try:
        os.kill(pid, signal.SIGTERM)
    except OSError:
        return
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if not _pid_alive(pid):
            return
        time.sleep(0.1)
    try:
        os.kill(pid, signal.SIGKILL)
    except OSError:
        pass
    time.sleep(0.1)


def _port_owner_hint(port):
    if shutil.which("lsof"):
        try:
            p = subprocess.run(["lsof", "-nP", "-iTCP:%d" % port, "-sTCP:LISTEN"],
                               capture_output=True, text=True, timeout=3)
            if p.stdout.strip():
                return p.stdout.strip()
        except OSError:
            pass
    if shutil.which("ss"):
        try:
            p = subprocess.run(["ss", "-ltnp", "sport = :%d" % port],
                               capture_output=True, text=True, timeout=3)
            if p.stdout.strip():
                return p.stdout.strip()
        except OSError:
            pass
    return ""


def stop_forward(port=8088, quiet=False):
    pid, cleanup_dir = _read_pid_meta(port)
    if pid is not None:
        _terminate_pid(pid)
    if cleanup_dir and os.path.isdir(cleanup_dir):
        shutil.rmtree(cleanup_dir, ignore_errors=True)
    pf = _pid_file(port)
    if os.path.isfile(pf):
        try:
            os.remove(pf)
        except OSError:
            pass

    for _ in range(30):
        if not net_util.tcp_port_open("127.0.0.1", port, timeout=0.15):
            if not quiet:
                print("%d 已释放" % port)
            return 0
        time.sleep(0.15)

    hint = _port_owner_hint(port)
    if not quiet:
        print("端口 %d 仍被占用，请手动检查：" % port)
        if hint:
            print(hint)
    return 1


def start_forward(car_ip="", port=8088, car_port=None, mode="relay",
                  listen="0.0.0.0", car_json=None, no_check=False):
    cfg, _ = car_ssh.load_car_cfg(car_json or car_ssh.DEFAULT_CAR_JSON)
    target_ip = str(car_ip or (cfg or {}).get("host") or "10.42.0.241").strip()
    target_port = int(car_port or port)

    stop_forward(port=port, quiet=True)
    if net_util.tcp_port_open("127.0.0.1", port, timeout=0.2):
        print("端口 %d 被其他程序占用，先关掉它再试" % port, file=sys.stderr)
        hint = _port_owner_hint(port)
        if hint:
            print(hint, file=sys.stderr)
        return 1

    log_path = _log_file(port)
    cleanup_dir = None
    env = None

    if mode == "relay":
        relay_script = os.path.join(PC_DIR, "lan_relay.py")
        cmd = [
            sys.executable, "-u", relay_script,
            "--listen", listen, "--port", str(port),
            "--target", "%s:%d" % (target_ip, target_port),
        ]
    else:
        if not cfg:
            cfg = {"host": target_ip, "port": 22, "user": "bianbu", "password": ""}
        elif car_ip:
            cfg = dict(cfg, host=target_ip)
        cmd, env, cleanup_dir, err = car_ssh.build_tunnel_command(
            cfg, listen, port, remote_port=target_port)
        if not cmd:
            print("启动 SSH 隧道失败：%s" % err, file=sys.stderr)
            return 1

    spawn_kw = {
        "stdin": subprocess.DEVNULL,
        "env": env,
    }
    if os.name == "posix":
        spawn_kw["start_new_session"] = True
    elif os.name == "nt":
        flags = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0) | getattr(subprocess, "DETACHED_PROCESS", 0)
        if flags:
            spawn_kw["creationflags"] = flags

    log_fh = open(log_path, "w", encoding="utf-8", errors="replace")
    spawn_kw["stdout"] = log_fh
    spawn_kw["stderr"] = subprocess.STDOUT

    try:
        proc = subprocess.Popen(cmd, **spawn_kw)
    except OSError as exc:
        log_fh.close()
        if cleanup_dir:
            shutil.rmtree(cleanup_dir, ignore_errors=True)
        print("启动转发进程失败：%s" % exc, file=sys.stderr)
        return 1
    finally:
        log_fh.close()

    _write_pid_meta(port, proc.pid, cleanup_dir=cleanup_dir)

    ready = False
    end = time.monotonic() + 5.0
    probe_host = "127.0.0.1" if listen in ("0.0.0.0", "::", "") else listen
    while time.monotonic() < end:
        if proc.poll() is not None:
            break
        if net_util.tcp_port_open(probe_host, port, timeout=0.25):
            ready = True
            break
        time.sleep(0.15)

    if not ready:
        tail = ""
        try:
            tail = "\n".join(open(log_path, "r", encoding="utf-8", errors="replace").read().splitlines()[-10:])
        except OSError:
            pass
        stop_forward(port=port, quiet=True)
        print("启动失败（端口 %d 未就绪），日志: %s" % (port, log_path), file=sys.stderr)
        if tail:
            print(tail, file=sys.stderr)
        return 1

    code = "SKIP"
    if not no_check:
        try:
            with urllib.request.urlopen("http://%s:%d/api/status" % (probe_host, port), timeout=5) as resp:
                code = str(resp.status)
        except urllib.error.HTTPError as exc:
            code = str(exc.code)
        except Exception:  # noqa: BLE001
            code = "ERR"

    print("OK  [%s]  PID %d  %s:%d -> %s:%d  自检 HTTP %s"
          % (mode, proc.pid, listen, port, target_ip, target_port, code))
    if listen in ("0.0.0.0", "::"):
        for ip in net_util.lan_ipv4_addrs():
            print("    局域网访问: http://%s:%d" % (ip, port))
    print("  日志: %s" % log_path)
    print("  停止: python3 %s stop --port %d" % (os.path.relpath(__file__, ROOT), port))
    if not no_check and code != "200":
        return 1
    return 0


def status_forward(port=8088):
    pid, _ = _read_pid_meta(port)
    alive = _pid_alive(pid) if pid else False
    listening = net_util.tcp_port_open("127.0.0.1", port, timeout=0.3)
    print("port=%d  pid=%s (%s)  listening=%s"
          % (port, pid if pid else "-", "alive" if alive else "stopped", listening))
    return 0 if (alive and listening) else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description="本机 -> 车端 Web 端口转发管理")
    ap.add_argument("action", nargs="?", default="start", choices=["start", "stop", "status"])
    ap.add_argument("--car-ip", default="", help="车端 IP（默认读 map_anno/car.json）")
    ap.add_argument("--port", type=int, default=8088, help="本机监听端口（默认 8088）")
    ap.add_argument("--car-port", type=int, default=0, help="车端目标端口（默认与 --port 相同）")
    ap.add_argument("--mode", default="relay", choices=["relay", "ssh"], help="relay（默认）或 ssh")
    ap.add_argument("--listen", default="0.0.0.0", help="本机监听地址（默认 0.0.0.0）")
    ap.add_argument("--car-json", default=None, help="指定 car.json 路径")
    ap.add_argument("--no-check", action="store_true", help="启动后跳过 /api/status HTTP 自检")
    args = ap.parse_args(argv)

    if args.action == "stop":
        return stop_forward(port=args.port)
    if args.action == "status":
        return status_forward(port=args.port)
    return start_forward(
        car_ip=args.car_ip,
        port=args.port,
        car_port=(args.car_port or args.port),
        mode=args.mode,
        listen=args.listen,
        car_json=args.car_json,
        no_check=args.no_check,
    )


if __name__ == "__main__":
    sys.exit(main())
