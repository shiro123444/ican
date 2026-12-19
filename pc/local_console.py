#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""local_console.py —— PC 端本地控制台服务（不是纯静态托管）

为什么需要它：
  * 浏览器不能直接扫局域网 / 不能替你做连接测试；
  * 多台车的信息需要一个稳定的落盘位置（pc/cars.json），换浏览器也不丢；
  * 以后要加代理、日志下载、地图上传、端口中继，都挂在这个服务上。

它只做“控制面”，不代理车端业务：
  页面里的 /api/status、地图、MJPEG 仍然由浏览器直连车端（车端已开 CORS），
  这样多标签页可以各连各的车，视频流也不会在 PC 上多绕一层。

用法：
    python pc/local_console.py                 # http://127.0.0.1:8090
    python pc/local_console.py --host 0.0.0.0  # 让手机也能打开本地控制台
    python pc/local_console.py --open          # 启动后自动开浏览器

接口：
    GET  /                         前端页面（car/racecar_ui.html）
    GET  /favicon.ico
    GET  /local/health             能力探测；前端靠它识别“我在本地版”
    GET  /local/cars               车辆列表
    POST /local/cars               新增/更新车辆（JSON）
    DELETE /local/cars?id=xxx      删除车辆
    GET  /local/probe?host=&port=  服务端替浏览器探 /api/ping
    GET  /local/discover           UDP 45678 自动发现
"""
import argparse
import json
import os
import secrets
import socket
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PC_DIR = os.path.dirname(os.path.abspath(__file__))
if PC_DIR not in sys.path:
    sys.path.insert(0, PC_DIR)
import net_util  # noqa: E402
import lan_transfer  # noqa: E402

VERSION = 2
DISCOVERY_PORT = 45678
PROBE = b"RACECAR_DISCOVER"

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_UI = os.path.join(ROOT, "car", "racecar_ui.html")
DEFAULT_FAVICON = os.path.join(ROOT, "car", "favicon.ico")
DEFAULT_CARS = os.path.join(ROOT, "pc", "cars.json")

UI_FILE = DEFAULT_UI
FAVICON = DEFAULT_FAVICON
CARS_FILE = DEFAULT_CARS
LOCK = threading.Lock()


# ---------------------------------------------------------------------------
# 车辆配置
# ---------------------------------------------------------------------------
def clean_host(value):
    s = str(value or "").strip()
    for prefix in ("http://", "https://"):
        if s.lower().startswith(prefix):
            s = s[len(prefix):]
    s = s.split("/", 1)[0].strip()
    if s.startswith("[") and "]" in s:          # [::1]:8088
        return s
    return s


def split_host_port(value, default_port=8088):
    s = clean_host(value)
    if not s:
        return "", default_port
    if s.count(":") == 1:
        host, _, port = s.partition(":")
        if port.isdigit():
            return host, int(port)
    return s, default_port


def load_cars():
    try:
        with open(CARS_FILE, "r", encoding="utf-8") as fh:
            data = json.load(fh)
    except (OSError, ValueError):
        return []
    cars = data.get("cars") if isinstance(data, dict) else data
    if not isinstance(cars, list):
        return []
    out = []
    for c in cars:
        if not isinstance(c, dict) or not c.get("host"):
            continue
        try:
            port = int(c.get("port") or 8088)
        except (TypeError, ValueError):
            port = 8088
        out.append({
            "id": str(c.get("id") or secrets.token_hex(4)),
            "name": str(c.get("name") or c.get("host")),
            "host": str(c["host"]),
            "port": port,
            "note": str(c.get("note") or ""),
            "last_ok": c.get("last_ok"),
        })
    return out


def save_cars(cars):
    os.makedirs(os.path.dirname(CARS_FILE) or ".", exist_ok=True)
    tmp = CARS_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump({"cars": cars}, fh, ensure_ascii=False, indent=2)
        fh.write("\n")
    os.replace(tmp, CARS_FILE)


def upsert_car(payload):
    host, port = split_host_port(payload.get("host"), payload.get("port") or 8088)
    if not host:
        raise ValueError("请填车的 IP 或主机名")
    try:
        port = int(port)
    except (TypeError, ValueError):
        raise ValueError("端口必须是数字")
    if not (1 <= port <= 65535):
        raise ValueError("端口超出范围")
    with LOCK:
        cars = load_cars()
        cid = str(payload.get("id") or "").strip()
        target = next((c for c in cars if c["id"] == cid), None) if cid else None
        if target is None:
            target = next((c for c in cars if c["host"] == host and c["port"] == port), None)
        if target is None:
            target = {"id": secrets.token_hex(4), "last_ok": None}
            cars.append(target)
        target["host"] = host
        target["port"] = port
        target["name"] = str(payload.get("name") or host).strip() or host
        target["note"] = str(payload.get("note") or "").strip()
        if payload.get("last_ok"):
            target["last_ok"] = payload["last_ok"]
        save_cars(cars)
        return target


def delete_car(cid):
    with LOCK:
        cars = load_cars()
        rest = [c for c in cars if c["id"] != cid]
        if len(rest) == len(cars):
            raise KeyError(cid)
        save_cars(rest)
        return True


# ---------------------------------------------------------------------------
# 探测 / 发现
# ---------------------------------------------------------------------------
def probe_car(host, port=8088, timeout=3.0):
    host = clean_host(host)
    if not host:
        return {"ok": False, "msg": "请填车的 IP 或主机名"}
    if ":" in host and not host.startswith("["):
        host = "[" + host + "]"
    try:
        port = int(port)
    except (TypeError, ValueError):
        port = 8088
    url = "http://%s:%d/api/ping" % (host, port)
    req = urllib.request.Request(url, headers={"User-Agent": "racecar-local-console"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read(65536)
        info = json.loads(raw.decode("utf-8", "replace"))
    except urllib.error.HTTPError as exc:
        if exc.code == 404:
            return {"ok": False, "msg": "车端程序太旧（没有 /api/ping）：先部署新的 car/racecar_web.py"}
        return {"ok": False, "msg": "车端返回 HTTP %s" % exc.code}
    except urllib.error.URLError as exc:
        return {"ok": False, "msg": "连不上 %s:%s（%s）" % (host, port, exc.reason)}
    except (OSError, ValueError) as exc:
        return {"ok": False, "msg": "连不上 %s:%s（%s）" % (host, port, exc)}
    if not isinstance(info, dict) or not info.get("ok"):
        return {"ok": False, "msg": "这个地址不像车端控制台"}
    info.setdefault("web_port", port)
    info["host"] = host
    info["port"] = port
    return {"ok": True, "car": info}


def discover(timeout=2.6):
    """复用车端 UDP 45678：向全局与各网卡定向广播发探测包，再收回应。"""
    seen = {}
    sock = net_util.bind_udp_discovery(DISCOVERY_PORT)
    try:
        sock.settimeout(0.4)
        for tgt in net_util.broadcast_targets():
            try:
                sock.sendto(PROBE, (tgt, DISCOVERY_PORT))
            except OSError:
                pass
        end = time.time() + max(0.5, float(timeout))
        while time.time() < end:
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                info = json.loads(data.decode("utf-8", "replace"))
            except ValueError:
                continue
            if not isinstance(info, dict) or info.get("type") != "racecar":
                continue
            ip = str(info.get("ip") or addr[0])
            port = int(info.get("web_port") or 8088)
            key = "%s:%s" % (ip, port)
            if key in seen:
                continue
            seen[key] = {
                "name": str(info.get("name") or ip),
                "host": ip,
                "port": port,
                "ssh_port": int(info.get("ssh_port") or 22),
                "last_ok": time.time(),
            }
    finally:
        sock.close()
    return list(seen.values())


def lan_ip():
    return net_util.primary_lan_ip()


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    server_version = "RacecarLocalConsole/%d" % VERSION
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):  # noqa: A003
        if getattr(self, 'path', '').startswith('/local/transfer/'):
            return
        sys.stderr.write("[local] " + (fmt % args) + "\n")

    def _local_transfer(self):
        host = self.headers.get('Host', '')
        return (self.client_address[0] == '127.0.0.1'
                and host.split(':')[0] in ('localhost', '127.0.0.1')
                and self.headers.get('Origin') in (None, 'http://' + host))

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _json(self, obj, code=200):
        return self._send(code, json.dumps(obj, ensure_ascii=False))

    def _q(self):
        if "?" not in self.path:
            return {}
        out = {}
        for kv in self.path.split("?", 1)[1].split("&"):
            if "=" in kv:
                k, v = kv.split("=", 1)
                out[k] = urllib.parse.unquote(v)
        return out

    def _body_json(self):
        try:
            length = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            length = 0
        if length <= 0:
            return {}
        raw = self.rfile.read(min(length, 1 << 20))
        try:
            return json.loads(raw.decode("utf-8", "replace"))
        except ValueError:
            return {}

    def do_GET(self):  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path == '/transfer' and self._local_transfer():
            with open(os.path.join(PC_DIR, 'transfer.html'), 'rb') as fh:
                return self._send(200, fh.read(), 'text/html; charset=utf-8')
        if path in ("/", "/index.html"):
            try:
                with open(UI_FILE, "r", encoding="utf-8") as fh:
                    return self._send(200, fh.read(), "text/html; charset=utf-8")
            except OSError as exc:
                return self._send(500, "找不到界面文件：%s\n%s" % (UI_FILE, exc),
                                  "text/plain; charset=utf-8")
        if path == "/favicon.ico":
            try:
                with open(FAVICON, "rb") as fh:
                    data = fh.read()
            except OSError:
                return self._send(204, b"", "image/x-icon")
            return self._send(200, data, "image/x-icon")
        if path == "/local/health":
            return self._json({
                "ok": True, "mode": "local", "version": VERSION,
                "python": sys.version.split()[0],
                "capabilities": ["cars", "probe", "discover"] + (['transfer'] if self._local_transfer() else []),
                "cars_file": CARS_FILE,
                "ui_file": UI_FILE,
            })
        if path == "/local/cars":
            with LOCK:
                cars = load_cars()
            return self._json({"ok": True, "cars": cars})
        if path == "/local/probe":
            q = self._q()
            return self._json(probe_car(q.get("host", ""), q.get("port") or 8088))
        if path == "/local/discover":
            q = self._q()
            try:
                timeout = float(q.get("timeout") or 2.6)
            except ValueError:
                timeout = 2.6
            try:
                cars = discover(min(6.0, max(0.5, timeout)))
            except OSError as exc:
                return self._json({"ok": False, "msg": "UDP %d 被占用：%s" % (DISCOVERY_PORT, exc)},
                                  409)
            return self._json({"ok": True, "cars": cars})
        return self._send(404, b"not found", "text/plain")

    def do_POST(self):  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path.startswith('/local/transfer/'):
            if not self._local_transfer() or self.headers.get_content_type() != 'application/json':
                self.close_connection = True
                return self._json(dict(ok=False, msg='仅支持本机 JSON 请求'), 403)
            payload = self._body_json()
            if self.server.transfer is None:
                return self._json(dict(ok=False, msg=self.server.transfer_error), 503)
            try:
                result = self.server.transfer.action(path.split('/')[-1], payload)
                return self._json(dict(result, ok=True))
            except Exception as exc:
                return self._json(dict(ok=False, msg=str(exc)), 400)
        if path == "/local/cars":
            payload = self._body_json()
            try:
                car = upsert_car(payload)
            except ValueError as exc:
                return self._json({"ok": False, "msg": str(exc)}, 400)
            return self._json({"ok": True, "car": car})
        if path == "/local/cars/touch":
            payload = self._body_json()
            try:
                car = upsert_car(payload)
            except ValueError as exc:
                return self._json({"ok": False, "msg": str(exc)}, 400)
            return self._json({"ok": True, "car": car})
        return self._send(404, b"not found", "text/plain")

    def do_DELETE(self):  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path == "/local/cars":
            cid = self._q().get("id", "")
            try:
                delete_car(cid)
            except KeyError:
                return self._json({"ok": False, "msg": "没有这台车"}, 404)
            return self._json({"ok": True})
        return self._send(404, b"not found", "text/plain")


def main():
    global UI_FILE, FAVICON, CARS_FILE
    ap = argparse.ArgumentParser(description="Racecar 本地控制台（PC 端）")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--ui", default=DEFAULT_UI)
    ap.add_argument("--favicon", default=DEFAULT_FAVICON)
    ap.add_argument("--cars", default=DEFAULT_CARS)
    ap.add_argument('--transfer-port', type=int, default=lan_transfer.PORT)
    ap.add_argument('--transfer-config', default=os.path.join(PC_DIR, 'transfer.json'))
    ap.add_argument("--open", action="store_true", help="启动后打开浏览器")
    args = ap.parse_args()

    UI_FILE = os.path.abspath(os.path.expanduser(args.ui))
    FAVICON = os.path.abspath(os.path.expanduser(args.favicon))
    CARS_FILE = os.path.abspath(os.path.expanduser(args.cars))
    if not os.path.isfile(UI_FILE):
        print("找不到界面文件：%s" % UI_FILE, file=sys.stderr)
        print("请确认 car/racecar_ui.html 在仓库里。", file=sys.stderr)
        return 2

    url = "http://127.0.0.1:%d/" % args.port
    print("=" * 56)
    print("  Racecar 本地控制台")
    print("  浏览器打开:  %s" % url)
    if args.host != "127.0.0.1":
        ips = net_util.lan_ipv4_addrs() or [lan_ip()]
        for ip in ips:
            print("  局域网访问:  http://%s:%d/" % (ip, args.port))
    print("  界面文件:    %s" % UI_FILE)
    print("  车辆配置:    %s" % CARS_FILE)
    print("  局域网访问:  %s" % ("开（--host %s）" % args.host if args.host != "127.0.0.1" else "关（只绑 127.0.0.1）"))
    print("=" * 56, flush=True)

    if args.open:
        threading.Thread(target=lambda: (time.sleep(1.0), net_util.open_url(url)),
                         daemon=True).start()

    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    srv.transfer = None
    try:
        srv.transfer = lan_transfer.Transfer(args.transfer_config, args.transfer_port)
        print('  局域网传输:  %stransfer （TCP/UDP %d，明文）' % (url, srv.transfer.port), flush=True)
    except Exception as exc:
        srv.transfer_error = '传输服务启动失败，请检查端口和配置：%s' % exc
        print(srv.transfer_error, file=sys.stderr)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，退出")
    finally:
        srv.server_close()
        if srv.transfer:
            srv.transfer.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
