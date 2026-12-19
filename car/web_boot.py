"""Small, standard-library-only startup page shared with the full console."""
import argparse
import json
import os
from pathlib import Path
import shutil
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit


PAGE = Path(__file__).with_name('web_system.html')


def preference(workspace):
    return Path(workspace).expanduser() / '.web-lite'


class Resources:
    def __init__(self, proc='/proc'):
        self.proc = Path(proc)
        self.lock = threading.Lock()
        self.previous = None
        self.last = 0
        self.cpu = None
        self.cpu_percent()

    def cpu_percent(self):
        with self.lock:
            now = time.monotonic()
            if now - self.last >= .5:
                try:
                    with (self.proc / 'stat').open() as f:
                        ticks = [int(n) for n in f.readline().split()[1:9]]
                    total, idle = sum(ticks), ticks[3] + ticks[4]
                    if self.previous:
                        delta = total - self.previous[0]
                        if delta > 0:
                            busy = 1 - (idle - self.previous[1]) / delta
                            self.cpu = round(max(0, min(1, busy)) * 100, 1)
                    self.previous = total, idle
                except (OSError, ValueError, IndexError):
                    self.cpu = None
                self.last = now
            return self.cpu

    def read(self, workspace, lite):
        data = dict(host=socket.gethostname(), lite=lite, boot_lite=preference(workspace).exists(),
                    cores=os.cpu_count(), cpu=self.cpu_percent(), rss=None, uptime=None,
                    memory=None, swap=None, disk=None)
        try:
            fields = {}
            for line in (self.proc / 'meminfo').read_text().splitlines():
                key, value = line.split(':', 1)
                fields[key] = int(value.split()[0]) * 1024
            data['memory'] = [fields['MemTotal'] - fields['MemAvailable'], fields['MemTotal']]
            data['swap'] = [fields['SwapTotal'] - fields['SwapFree'], fields['SwapTotal']]
        except (OSError, ValueError, KeyError, IndexError):
            pass
        try:
            total, used, free = shutil.disk_usage(workspace)
            data['disk'] = [used, total, free]
        except OSError:
            pass
        try:
            data['uptime'] = int(float((self.proc / 'uptime').read_text().split()[0]))
        except (OSError, ValueError, IndexError):
            pass
        try:
            for line in (self.proc / 'self/status').read_text().splitlines():
                if line.startswith('VmRSS:'):
                    data['rss'] = int(line.split()[1]) * 1024
        except (OSError, ValueError, IndexError):
            pass
        return data


resources = Resources()


def handle(handler, workspace, lite):
    path = urlsplit(handler.path).path
    def send(code, data):
        html = isinstance(data, bytes)
        body = data if html else json.dumps(data).encode()
        handler.send_response(code)
        handler.send_header('Content-Type', ('text/html' if html else 'application/json') + '; charset=utf-8')
        handler.send_header('Content-Length', str(len(body)))
        handler.send_header('Cache-Control', 'no-store')
        handler.send_header('X-Frame-Options', 'DENY')
        handler.send_header('Connection', 'close')
        handler.close_connection = True
        handler.end_headers()
        handler.wfile.write(body)
        return True

    if handler.command == 'GET':
        if path == '/system' or (lite and path in ('/', '/index.html')):
            return send(200, PAGE.read_bytes())
        if path == '/api/system':
            return send(200, resources.read(workspace, lite))
    if handler.command == 'POST' and path in ('/api/system/start', '/api/system/boot'):
        origin = handler.headers.get('Origin', '')
        if (not origin or origin not in ('http://' + handler.headers.get('Host', ''),
                                         'https://' + handler.headers.get('Host', ''))
                or handler.headers.get('X-Racecar-System') != '1'):
            return send(403, {'error': '请从车端系统页面操作'})
        if path == '/api/system/start':
            if lite:
                result = send(202, {'ok': True})
                handler.server.activate.set()
                return result
            return send(200, {'ok': True})
        mode = handler.headers.get('X-Boot-Mode')
        if mode not in ('lite', 'full'):
            return send(400, {'error': '请选择启动模式'})
        try:
            flag = preference(workspace)
            if mode == 'lite':
                flag.touch(exist_ok=True)
            else:
                flag.unlink(missing_ok=True)
        except OSError:
            return send(500, {'error': '保存失败，请检查工作目录写入权限'})
        return send(200, {'ok': True, 'boot_lite': mode == 'lite'})
    if lite:
        return send(503, {'ok': False, 'lite': True, 'msg': '当前为轻量模式，请先进入完整控制台'})
    return False


class LiteHandler(BaseHTTPRequestHandler):
    timeout = 4

    def log_message(self, *args):
        pass

    def do_GET(self):
        handle(self, self.server.workspace, True)

    do_POST = do_GET


def before_start():
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument('--workspace', default='~/racecar')
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8088)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--lite', action='store_true')
    mode.add_argument('--full', action='store_true')
    args, rest = parser.parse_known_args()
    if args.full or '-h' in rest or '--help' in rest:
        return
    if args.lite or preference(args.workspace).exists():
        with ThreadingHTTPServer((args.host, args.port), LiteHandler) as server:
            server.workspace = Path(args.workspace).expanduser()
            server.activate = threading.Event()
            server.timeout = .15
            print(f'[web] 轻量模式 :{server.server_port}', flush=True)
            while not server.activate.is_set():
                server.handle_request()
