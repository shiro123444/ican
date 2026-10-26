#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""car_doctor.py —— 车端连接自检（纯标准库，不连车也能跑前 4 项）

第一次配 car.json 后跑一遍；换电脑、换车、车重刷系统后也跑一遍。
必须全绿的是：配置存在 / JSON 合法 / host+user+password 齐全 / plink+pscp 找得到 / car.json 被 git 忽略。
车不在线时，端口和登录检查只提示（⚠️），不算失败。

用法:
    python car_doctor.py
    python car_doctor.py --offline     # 只查本地配置，不碰网络
"""
import argparse
import json
import os
import shutil
import socket
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CAR_JSON = os.path.join(HERE, "car.json")
EXAMPLE = os.path.join(HERE, "car.example.json")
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


def resolve(binary, label):
    """car.json 里可以写完整路径，也可以只写命令名（走 PATH）。"""
    if not binary:
        found = shutil.which(label)
        return found
    if os.sep in binary or "/" in binary:
        return binary if os.path.isfile(binary) else None
    return shutil.which(binary)


def main():
    ap = argparse.ArgumentParser(description="车端连接自检")
    ap.add_argument("--offline", action="store_true", help="跳过端口/登录检查")
    args = ap.parse_args()

    print("=" * 62)
    print("  car_doctor —— 车端连接自检   目录: %s" % HERE)
    print("=" * 62)

    # 1) car.json 是否存在
    if not os.path.isfile(CAR_JSON):
        fail("找不到 car.json",
             "第一次用先复制模板：\n"
             "  copy car.example.json car.json\n"
             "然后改 plink / pscp 两行，再跑本脚本。")
        summary()
        return

    # 2) JSON 是否合法
    try:
        with open(CAR_JSON, "r", encoding="utf-8") as fh:
            cfg = json.load(fh)
    except ValueError as exc:
        fail("car.json 不是合法 JSON：%s" % exc,
             "常见原因：\n"
             "  - 最后一项多了逗号（JSON 不允许尾逗号）\n"
             "  - 写了 // 或 /* */ 注释（JSON 不支持，说明写进 \"_help\" 数组）\n"
             "  - 反斜杠没转义：路径要写 C:\\\\Program Files\\\\PuTTY\\\\plink.exe")
        summary()
        return
    except OSError as exc:
        fail("car.json 读不出来：%s" % exc)
        summary()
        return
    ok("car.json 存在且是合法 JSON")

    # 3) 必填字段
    missing = [k for k in ("host", "user") if not str(cfg.get(k) or "").strip()]
    if missing:
        fail("car.json 缺少字段：%s" % ", ".join(missing),
             "对照 car.example.json 补齐；host 是车的 WiFi 热点地址。")
    else:
        ok("host / user 已填", "%s@%s%s" % (cfg.get("user"), cfg.get("host"),
                                          (":%s" % cfg.get("port")) if cfg.get("port") else ""))

    if not str(cfg.get("password") or ""):
        fail("password 为空",
             "这套工具用 plink -pw 传密码；没有密码连不上（改 serve.py 用密钥是另一件事）。")
    else:
        ok("password 已填", "（%d 个字符，已隐藏）" % len(str(cfg.get("password"))))

    if not cfg.get("hostkey"):
        warning("hostkey 为空",
                "会退回 plink 的首次确认，-batch 下可能直接失败。建议填上（doctor 登录检查通过后会告诉你值）。")

    # 4) plink / pscp
    plink = resolve(cfg.get("plink"), "plink")
    pscp = resolve(cfg.get("pscp"), "pscp")
    if plink:
        ok("plink 可用", plink)
    else:
        fail("找不到 plink",
             "装 PuTTY，或在 car.json 里把 plink 写成完整路径，例如：\n"
             "  \"plink\": \"C:\\\\Program Files\\\\PuTTY\\\\plink.exe\"\n"
             "下载：https://www.putty.org/")
    if pscp:
        ok("pscp 可用", pscp)
    else:
        fail("找不到 pscp",
             "pscp 和 plink 是同一个安装包里的；写法同上。")

    # 5) git 忽略检查（防止队友误提交本机密码）
    if not os.path.isdir(os.path.join(ROOT, ".git")):
        warning("仓库还没 git init，跳过 car.json 忽略检查")
    else:
        try:
            p = subprocess.run(["git", "check-ignore", "-q", CAR_JSON],
                               cwd=ROOT, capture_output=True)
            if p.returncode == 0:
                ok("car.json 已被 .gitignore 忽略")
            else:
                fail("car.json 没有被 git 忽略！",
                     "检查仓库根的 .gitignore 是否还有这一行：\n  map_anno/car.json")
        except OSError:
            warning("找不到 git 命令，跳过忽略检查")

    if args.offline or not (plink and cfg.get("host")):
        summary()
        return

    # 6) 端口可达（车没开就只是提示）
    host = cfg["host"]
    try:
        port = int(cfg.get("port") or 22)
    except (TypeError, ValueError):
        port = 22
    try:
        with socket.create_connection((host, port), timeout=3):
            ok("%d 端口可连" % port, host)
    except OSError as exc:
        warning("连不上 %s:%d（车没开机 / 没连车热点 / IP 或端口变了）" % (host, port), str(exc))
        summary()
        return

    # 7) SSH 登录 + 远端目录
    ws = cfg.get("remote_ws") or "/home/bianbu/racecar"
    remote = "echo CAR_DOCTOR_OK; test -d '%s' && echo WS_OK" % ws
    cmd = [plink, "-ssh", "-batch", "-P", str(port), "-pw", str(cfg.get("password") or "")]
    if cfg.get("hostkey"):
        cmd += ["-hostkey", cfg["hostkey"]]
    cmd += ["%s@%s" % (cfg.get("user"), host), remote]

    try:
        p = subprocess.run(cmd, capture_output=True, text=True,
                           encoding="utf-8", errors="replace", timeout=20)
        out = (p.stdout or "") + (p.stderr or "")
    except subprocess.TimeoutExpired:
        warning("plink 登录超时（20s）", "车可能很忙；先确认网页控制台能打开。")
        summary()
        return
    except OSError as exc:
        fail("plink 启动失败：%s" % exc, "检查 car.json 里 plink 路径。")
        summary()
        return

    low = out.lower()
    if "does not match" in low or "host key" in low and "match" in low:
        fail("hostkey 不匹配（车重刷过系统？）",
             "在 PC 上执行一次，按提示接受并抄下新的 SHA256 指纹：\n"
             '  "%s" -ssh -P %d %s@%s\n'
             "然后填回 car.json 的 hostkey。" % (plink, port, cfg.get("user"), host))
    elif "access denied" in low or "wrong password" in low:
        fail("密码被拒绝", "检查 car.json 的 user / password。")
    elif "CAR_DOCTOR_OK" not in out:
        fail("SSH 登录失败", out.strip()[-400:] or "（没有输出）")
    else:
        ok("SSH 登录成功", "%s@%s" % (cfg.get("user"), host))
        if "WS_OK" in out:
            ok("远端目录存在", ws)
        else:
            warning("远端目录不存在", "%s\n车端 workspace 路径变了？改 car.json 的 remote_ws。" % ws)

    summary()


def summary():
    print("-" * 62)
    if bad:
        print("结果：%d 项必须修（[FAIL]），%d 项提示（[WARN]）" % (bad, warn))
        print("修完再跑一遍：python car_doctor.py")
        sys.exit(1)
    print("结果：全部通过 ✅" + ("（%d 项提示）" % warn if warn else ""))
    print("下一步：python serve.py   →  http://127.0.0.1:8099")
    sys.exit(0)


if __name__ == "__main__":
    main()
