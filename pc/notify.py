#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""notify.py —— 跨平台桌面提醒（macOS / Linux / Windows）。"""
import argparse
import os
import shutil
import subprocess
import sys

PC_DIR = os.path.dirname(os.path.abspath(__file__))


def _as_text_escape(s):
    return str(s or "").replace("\\", "\\\\").replace('"', '\\"')


def notify(title="Racecar 助手", msg="需要你看一眼车", critical=False):
    if sys.platform == "darwin":
        if shutil.which("afplay") and os.path.isfile("/System/Library/Sounds/Ping.aiff"):
            try:
                subprocess.Popen(["afplay", "/System/Library/Sounds/Ping.aiff"],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError:
                pass
        if shutil.which("osascript"):
            t_esc, m_esc = _as_text_escape(title), _as_text_escape(msg)
            if critical:
                script = 'display alert "%s" message "%s" as critical buttons {"知道了"} default button 1' % (t_esc, m_esc)
            else:
                script = 'display notification "%s" with title "%s" sound name "Glass"' % (m_esc, t_esc)
            subprocess.run(["osascript", "-e", script], check=False)
            return 0
    elif sys.platform.startswith("linux"):
        sys.stdout.write("\a")
        sys.stdout.flush()
        if critical and (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")) and shutil.which("zenity"):
            subprocess.run(["zenity", "--warning", "--title", title, "--text", msg], check=False)
            return 0
        if (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")) and shutil.which("notify-send"):
            urgency = "critical" if critical else "normal"
            subprocess.run(["notify-send", "-u", urgency, title, msg], check=False)
            return 0
    elif sys.platform == "win32":
        ps1 = os.path.join(PC_DIR, "notify_pc.ps1")
        pwsh = shutil.which("powershell") or shutil.which("pwsh")
        if pwsh and os.path.isfile(ps1):
            cmd = [pwsh, "-ExecutionPolicy", "Bypass", "-File", ps1, "-Title", title, "-Msg", msg]
            if critical:
                cmd.append("-Critical")
            return subprocess.run(cmd, check=False).returncode

    print("[%s%s] %s" % (title, "!" if critical else "", msg), flush=True)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="跨平台桌面提醒")
    ap.add_argument("--title", default="Racecar 助手")
    ap.add_argument("--msg", default="需要你看一眼车")
    ap.add_argument("--critical", action="store_true")
    args = ap.parse_args(argv)
    return notify(title=args.title, msg=args.msg, critical=args.critical)


if __name__ == "__main__":
    sys.exit(main())
