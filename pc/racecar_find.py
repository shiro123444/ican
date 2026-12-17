#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
racecar_find.py —— 在 PC 上自动发现同一局域网里的无人车（车端 Web 控制台）

原理：车端 racecar_web.py 每隔 2 秒向 UDP 45678 广播自己的 IP；
      本脚本监听该端口，并主动发一次探测包让车立即回应。

用法：
    python3 racecar_find.py            # 监听 + 发一次探测
    python3 racecar_find.py --watch    # 持续监听
    python3 racecar_find.py --probe 10.42.0.241   # 只探某一台
"""

import argparse
import json
import os
import socket
import sys
import time

PC_DIR = os.path.dirname(os.path.abspath(__file__))
if PC_DIR not in sys.path:
    sys.path.insert(0, PC_DIR)
import net_util  # noqa: E402

DISCOVERY_PORT = 45678
PROBE = b"RACECAR_DISCOVER"


def probe(target=None, port=DISCOVERY_PORT):
    targets = [target] if target else net_util.broadcast_targets()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    try:
        for tgt in targets:
            try:
                s.sendto(PROBE, (tgt, port))
            except OSError as exc:
                print(f"探测 {tgt} 失败: {exc}")
    finally:
        s.close()


def listen(port, once=False, timeout=5.0):
    try:
        s = net_util.bind_udp_discovery(port)
    except OSError as exc:
        print(f"无法监听 UDP {port}: {exc}")
        return
    s.settimeout(timeout)
    print(f"正在监听 UDP {port} …（Ctrl+C 退出）")
    seen = {}
    try:
        while True:
            try:
                data, addr = s.recvfrom(4096)
            except socket.timeout:
                if once:
                    break
                continue
            try:
                info = json.loads(data.decode())
            except (ValueError, UnicodeDecodeError):
                continue
            if info.get("type") != "racecar":
                continue
            ip = info.get("ip", addr[0])
            if ip in seen and time.time() - seen[ip] < 3:
                continue
            seen[ip] = time.time()
            print(
                f"\n发现无人车: {info.get('name','?')}"
                f"\n  地址      : {ip}"
                f"\n  Web 控制台: http://{ip}:{info.get('web_port', 8088)}"
                f"\n  SSH       : ssh {info.get('user','bianbu')}@{ip} -p {info.get('ssh_port', 22)}"
                f"\n"
            )
            if once:
                break
    except KeyboardInterrupt:
        pass
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser(description="发现局域网里的无人车")
    ap.add_argument("--watch", action="store_true", help="持续监听")
    ap.add_argument("--probe", metavar="IP", help="只探测指定 IP")
    ap.add_argument("--port", type=int, default=DISCOVERY_PORT)
    args = ap.parse_args()

    if args.probe:
        # 单播探测指定设备
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(3.0)
        try:
            s.sendto(PROBE, (args.probe, args.port))
            data, _ = s.recvfrom(4096)
            info = json.loads(data.decode())
            print(json.dumps(info, ensure_ascii=False, indent=2))
            print(f"\nWeb 控制台: http://{info.get('ip')}:{info.get('web_port', 8088)}")
        except socket.timeout:
            print(f"{args.probe} 没有回应（检查是否在同一网段、车端服务是否在跑）")
        except OSError as exc:
            print(f"出错: {exc}")
        finally:
            s.close()
        return

    probe()
    listen(args.port, once=not args.watch)


if __name__ == "__main__":
    sys.exit(main())
