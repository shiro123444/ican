#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""net_util.py —— 跨平台局域网 IP、定向广播与 UDP 发现辅助（纯标准库）。"""
import ipaddress
import os
import re
import shutil
import socket
import subprocess
import sys
import webbrowser

_INET_RE = re.compile(r"\binet\s+(\d+\.\d+\.\d+\.\d+)(?:/\d+)?([^\n]*)")
_WIN_IP_RE = re.compile(r"IPv4[^:\r\n]*:\s*(\d+\.\d+\.\d+\.\d+)")
_BRD_RE = re.compile(r"\b(?:broadcast|brd)\s+(\d+\.\d+\.\d+\.\d+)|Bcast:(\d+\.\d+\.\d+\.\d+)")


def _valid_lan_ip(ip):
    try:
        addr = ipaddress.IPv4Address(ip)
    except ipaddress.AddressValueError:
        return False
    return not (addr.is_loopback or addr.is_link_local or addr.is_unspecified)


def _run_text(cmd, timeout=3):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout,
                           encoding="utf-8", errors="replace")
        return p.stdout or ""
    except (OSError, subprocess.TimeoutExpired):
        return ""


def _collect_iface_net():
    ips = []
    brds = []
    seen_ip = set()
    seen_brd = set()

    def add_ip(v):
        if _valid_lan_ip(v) and v not in seen_ip:
            seen_ip.add(v)
            ips.append(v)

    def add_brd(v):
        try:
            addr = ipaddress.IPv4Address(v)
        except ipaddress.AddressValueError:
            return
        if not addr.is_loopback and not addr.is_unspecified and v not in seen_brd:
            seen_brd.add(v)
            brds.append(v)

    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(("8.8.8.8", 80))
            add_ip(s.getsockname()[0])
        finally:
            s.close()
    except OSError:
        pass

    out = ""
    if sys.platform.startswith("linux") and shutil.which("ip"):
        out = _run_text(["ip", "-4", "-o", "addr", "show"])
    if not out and shutil.which("ifconfig"):
        out = _run_text(["ifconfig"])
    if out:
        for m in _INET_RE.finditer(out):
            ip, tail = m.group(1), m.group(2)
            add_ip(ip)
            if _valid_lan_ip(ip):
                bm = _BRD_RE.search(tail)
                if bm:
                    add_brd(bm.group(1) or bm.group(2))
    elif sys.platform == "win32" and shutil.which("ipconfig"):
        for m in _WIN_IP_RE.finditer(_run_text(["ipconfig"])):
            add_ip(m.group(1))

    try:
        for item in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            add_ip(item[4][0])
    except OSError:
        pass

    return ips, brds


def lan_ipv4_addrs():
    """返回本机可用的非回环/非 169.254 IPv4 地址列表。"""
    ips, _ = _collect_iface_net()
    return ips


def primary_lan_ip():
    """返回主局域网 IPv4，取不到时退回 127.0.0.1。"""
    ips = lan_ipv4_addrs()
    return ips[0] if ips else "127.0.0.1"


def broadcast_targets():
    """返回 UDP 发现目标列表：全局广播 + 各活跃网卡的定向广播地址。"""
    _, brds = _collect_iface_net()
    out = ["255.255.255.255"]
    for b in brds:
        if b not in out:
            out.append(b)
    return out


def bind_udp_discovery(port):
    """创建并绑定 UDP 发现套接字（macOS/Linux 自动启用 SO_REUSEPORT 允许并发发现）。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.bind(("", int(port)))
        return sock
    except Exception:
        sock.close()
        raise


def can_open_browser():
    if sys.platform in ("darwin", "win32"):
        return True
    return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))


def open_url(url):
    if not can_open_browser():
        return False
    try:
        return bool(webbrowser.open(url))
    except Exception:  # noqa: BLE001
        return False


def tcp_port_open(host, port, timeout=0.4):
    try:
        with socket.create_connection((host, int(port)), timeout=timeout):
            return True
    except OSError:
        return False
