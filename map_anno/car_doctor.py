#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""car_doctor.py —— 车端连接自检（跨平台：macOS / Linux / Windows，纯标准库）

第一次配 car.json 后跑一遍；换电脑、换车、车重刷系统后也跑一遍。
必须全绿的是：配置存在 / JSON 合法 / host+user 齐全 / 认证方式齐全 /
  SSH/SCP 工具可用（macOS/Linux 用系统 ssh/scp，Windows 优先 PuTTY 也可 OpenSSH）/
  car.json 被 git 忽略。
车不在线时，端口和登录检查只提示（⚠️），不算失败。

用法:
    python3 map_anno/car_doctor.py
    python3 map_anno/car_doctor.py --offline     # 只查本地配置，不碰网络
"""
import argparse
import json
import os
import socket
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import car_ssh  # noqa: E402

CAR_JSON = car_ssh.DEFAULT_CAR_JSON
ROOT = os.path.dirname(HERE)

OK, WARN, BAD = "[OK]  ", "[WARN]", "[FAIL]"

bad = 0
warn = 0


def ok(msg, extra=""):
    print("%s %s%s" % (OK, msg, ("  " + extra) if extra else ""))


def warning(msg, extra=""):
    global warn
    warn += 1
    print("%s %s%s" % (WARN, msg, ("\n        " + extra.replace("\n", "\n        ")) if extra else ""))


def fail(msg, extra=""):
    global bad
    bad += 1
    print("%s %s%s" % (BAD, msg, ("\n        " + extra.replace("\n", "\n        ")) if extra else ""))


def main():
    global bad, warn
    bad = 0
    warn = 0
    ap = argparse.ArgumentParser(description="车端连接自检")
    ap.add_argument("--offline", action="store_true", help="跳过端口/登录检查")
    ap.add_argument("--car-json", default=CAR_JSON, help="指定 car.json 路径")
    args = ap.parse_args()

    car_json_path = os.path.abspath(os.path.expanduser(args.car_json))

    print("=" * 62)
    print("  car_doctor —— 车端连接自检   平台: %s" % sys.platform)
    print("  配置: %s" % car_json_path)
    print("=" * 62)

    # 1) car.json 是否存在
    if not os.path.isfile(car_json_path):
        fail("找不到 car.json", car_ssh.car_hint("文件不存在"))
        summary()
        return

    # 2) JSON 是否合法
    try:
        with open(car_json_path, "r", encoding="utf-8") as fh:
            cfg = json.load(fh)
    except ValueError as exc:
        fail("car.json 不是合法 JSON：%s" % exc,
             "常见原因：\n"
             "  - 最后一项多了逗号（JSON 不允许尾逗号）\n"
             "  - 写了 // 或 /* */ 注释（JSON 不支持，说明写进 \"_help\" 数组）\n"
             "  - Windows 路径反斜杠没转义：要写 C:\\\\Program Files\\\\...")
        summary()
        return
    except OSError as exc:
        fail("car.json 读不出来：%s" % exc)
        summary()
        return
    if not isinstance(cfg, dict):
        fail("car.json 顶层必须是 JSON 对象")
        summary()
        return
    ok("car.json 存在且是合法 JSON")

    # 3) 必填字段 & 传输工具解析
    info = car_ssh.resolve_transport(cfg)
    missing = [k for k in ("host", "user") if not str(cfg.get(k) or "").strip()]
    if missing:
        fail("car.json 缺少字段：%s" % ", ".join(missing),
             "对照 car.example.json 补齐；host 是车的 WiFi 热点地址。")
    else:
        ok("host / user 已填", "%s@%s:%d" % (cfg.get("user"), cfg.get("host"), car_ssh.car_port(cfg)))

    pw = str(cfg.get("password") or "")
    key_cand = info.get("identity_file") or (car_ssh.has_default_ssh_key() if info.get("mode") == "openssh" else None)
    if pw:
        ok("password 已填", "（%d 个字符，已隐藏）" % len(pw))
    elif info.get("mode") == "openssh" and key_cand:
        warning("password 为空，将尝试 SSH 密钥认证", key_cand)
    else:
        fail("password 为空",
             "没有配置密码或 SSH 私钥（identity_file），非交互连接无法认证。")

    if info.get("identity_file"):
        if os.path.isfile(info["identity_file"]):
            ok("identity_file 存在", info["identity_file"])
        else:
            fail("identity_file 不存在", info["identity_file"])

    if not str(cfg.get("hostkey") or "").strip():
        warning("hostkey 为空",
                "OpenSSH 会使用 StrictHostKeyChecking=accept-new（首次信任），PuTTY 建议填写 hostkey。")
    else:
        ok("hostkey 已配置", car_ssh.normalize_fingerprint(cfg["hostkey"]))

    # 4) SSH / SCP 传输能力
    if info["mode"] == "openssh":
        ok("SSH 传输方式：OpenSSH", "ssh=%s | scp=%s" % (info["ssh"], info["scp"]))
        if info["keyscan"] and info["keygen"]:
            ok("hostkey 工具可用", "%s / %s" % (info["keyscan"], info["keygen"]))
        elif str(cfg.get("hostkey") or "").strip():
            fail("已配置 hostkey，但找不到 ssh-keyscan / ssh-keygen")
        else:
            warning("找不到 ssh-keyscan / ssh-keygen，将跳过预设指纹预检")
    elif info["mode"] == "putty":
        ok("SSH 传输方式：PuTTY", "plink=%s | pscp=%s" % (info["ssh"], info["scp"]))
    else:
        fail("找不到可用的 SSH/SCP 工具", info["err"])

    # 5) git 忽略检查（防止队友误提交本机密码）
    if not os.path.isdir(os.path.join(ROOT, ".git")):
        warning("仓库还没 git init，跳过 car.json 忽略检查")
    else:
        try:
            check_target = car_json_path if car_json_path.startswith(ROOT + os.sep) else CAR_JSON
            p = subprocess.run(["git", "check-ignore", "-q", check_target],
                               cwd=ROOT, capture_output=True)
            if p.returncode == 0:
                ok("car.json 已被 .gitignore 忽略")
            else:
                fail("car.json 没有被 git 忽略！",
                     "检查仓库根的 .gitignore 是否还有这一行：\n  map_anno/car.json")
        except OSError:
            warning("找不到 git 命令，跳过忽略检查")

    if args.offline or not (info["mode"] and cfg.get("host")):
        summary()
        return

    # 6) 端口可达（车没开就只是提示）
    host = str(cfg["host"]).strip()
    port = car_ssh.car_port(cfg)
    try:
        with socket.create_connection((host, port), timeout=3):
            ok("%d 端口可连" % port, host)
    except OSError as exc:
        warning("连不上 %s:%d（车没开机 / 没连车热点 / IP 或端口变了）" % (host, port), str(exc))
        summary()
        return

    # 7) SSH 登录 + 远端目录
    ws = car_ssh.car_remote_ws(cfg)
    remote = "echo CAR_DOCTOR_OK; test -d '%s' && echo WS_OK" % ws
    rc, out = car_ssh.car_exec(cfg, remote, timeout=20)

    if rc == -1:
        warning("SSH 登录超时（20s）", "车可能很忙；先确认网页控制台能打开。")
    elif car_ssh.is_hostkey_mismatch(out):
        if info["mode"] == "openssh":
            fix_cmd = "ssh-keyscan -p %d %s 2>/dev/null | ssh-keygen -lf -" % (port, host)
        else:
            fix_cmd = '"%s" -ssh -P %d %s@%s' % (info["ssh"], port, cfg.get("user"), host)
        fail("hostkey 不匹配（车重刷过系统或目标主机变更？）",
             "确认主机无误后获取新的 SHA256 指纹并填回 car.json 的 hostkey：\n  " + fix_cmd)
    elif car_ssh.is_auth_failure(out):
        fail("SSH 认证失败（密码或私钥不对）", "检查 car.json 的 user / password / identity_file。")
    elif "CAR_DOCTOR_OK" not in out:
        fail("SSH 登录失败（rc=%s）" % rc, out.strip()[-400:] or "（没有输出）")
    else:
        ok("SSH 登录成功", "%s@%s (%s)" % (cfg.get("user"), host, info["mode"]))
        if "WS_OK" in out:
            ok("远端目录存在", ws)
        else:
            warning("远端目录不存在", "%s\n车端 workspace 路径变了？改 car.json 的 remote_ws。" % ws)

    summary()


def summary():
    py = "python" if sys.platform == "win32" else "python3"
    print("-" * 62)
    if bad:
        print("结果：%d 项必须修（[FAIL]），%d 项提示（[WARN]）" % (bad, warn))
        print("修完再跑一遍：%s map_anno/car_doctor.py" % py)
        sys.exit(1)
    print("结果：全部通过 ✅" + ("（%d 项提示）" % warn if warn else ""))
    print("下一步：%s map_anno/serve.py --open   →  http://127.0.0.1:8099" % py)
    sys.exit(0)


if __name__ == "__main__":
    main()
