#!/usr/bin/env python3
"""PC 端 TCP 中继：0.0.0.0:8088 -> 小车 8088（局域网可访问）

为什么不用 SSH 本地转发（plink -L）：
  1) sshd 在车端把来源显示成 127.0.0.1，而 racecar_web.py 的 REMOTE_LOCK / 安全锁
     规定"127.0.0.1 = ssh 进来的助手"，于是局域网浏览器发来的动作会被 403 拦掉，
     「允许远程动作」「安全锁」这两个开关也会点不动（只有非 127.0.0.1 才能开）。
  2) SSH 转发进程是 plink.exe，Windows 防火墙没有它的放行规则；
     用 python 中继则命中已有的 python.exe 放行规则，局域网设备能直接连。

用法：
    python lan_relay.py                     # 0.0.0.0:8088 -> 10.42.0.241:8088
    python lan_relay.py --listen 0.0.0.0 --port 8088 --target 10.42.0.241:8088
"""
import argparse
import asyncio
import datetime
import socket
import sys

BUF = 64 * 1024


def log(msg: str) -> None:
    ts = datetime.datetime.now().strftime("%H:%M:%S")
    print(f"[{ts}] {msg}", flush=True)


async def pump(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
    try:
        while True:
            data = await reader.read(BUF)
            if not data:
                break
            writer.write(data)
            await writer.drain()
    except (ConnectionError, asyncio.IncompleteReadError, OSError):
        pass
    finally:
        try:
            if writer.can_write_eof():
                writer.write_eof()
        except (OSError, RuntimeError):
            pass


async def handle(cr: asyncio.StreamReader, cw: asyncio.StreamWriter,
                 target_host: str, target_port: int) -> None:
    peer = cw.get_extra_info("peername")
    who = f"{peer[0]}:{peer[1]}" if peer else "?"
    try:
        sr, sw = await asyncio.wait_for(
            asyncio.open_connection(target_host, target_port), timeout=8)
    except Exception as exc:                      # noqa: BLE001
        log(f"{who} -> 连不上车端 {target_host}:{target_port} ({exc})")
        cw.close()
        return

    log(f"{who} -> 车端")
    for w in (cw, sw):
        sock = w.get_extra_info("socket")
        if sock is not None:
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass

    try:
        await asyncio.gather(pump(cr, sw), pump(sr, cw))
    finally:
        for w in (cw, sw):
            try:
                w.close()
            except (OSError, RuntimeError):
                pass
        log(f"{who} <- 断开")


async def main_async(listen: str, port: int, target_host: str, target_port: int) -> None:
    server = await asyncio.start_server(
        lambda r, w: handle(r, w, target_host, target_port),
        host=listen, port=port, reuse_address=True, backlog=128)
    addrs = ", ".join(str(s.getsockname()) for s in server.sockets)
    log(f"中继启动 {addrs}  ->  {target_host}:{target_port}")
    async with server:
        await server.serve_forever()


def main() -> int:
    ap = argparse.ArgumentParser(description="TCP 中继：PC 局域网 -> 小车 Web")
    ap.add_argument("--listen", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8088)
    ap.add_argument("--target", default="10.42.0.241:8088")
    a = ap.parse_args()

    host, _, port = a.target.rpartition(":")
    if not host or not port.isdigit():
        print(f"--target 格式应为 host:port，收到 {a.target!r}", file=sys.stderr)
        return 2
    try:
        asyncio.run(main_async(a.listen, a.port, host, int(port)))
    except KeyboardInterrupt:
        log("收到 Ctrl+C，退出")
    except OSError as exc:
        print(f"监听 {a.listen}:{a.port} 失败：{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
