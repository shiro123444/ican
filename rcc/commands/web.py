"""Run one of the existing local consoles in the foreground."""

import argparse
import math
import socket
import subprocess
import sys
import time
import webbrowser
from pathlib import Path

from rcc import ROOT
from rcc.client import Client

SERVICES = {
    'race': ('map_anno/task1_live.py', 8098),
    'console': ('pc/local_console.py', 8090),
    'map': ('map_anno/serve.py', 8099),
}


def register(subparsers):
    p = subparsers.add_parser('web', help='启动本地 Web（默认正式比赛 8098）')
    p.add_argument('service', nargs='?', default='race', choices=SERVICES)
    p.add_argument('--port', type=int, help='覆盖本地端口')
    p.add_argument('--open', action=argparse.BooleanOptionalAction, help='服务就绪时打开浏览器')
    group = p.add_argument_group('正式比赛地图参数')
    group.add_argument('--field', type=Path, help='地图 YAML 路径')
    group.add_argument('--out', type=Path, help='输出目录')
    angle = group.add_mutually_exclusive_group()
    angle.add_argument('--rectify-deg', type=float)
    angle.add_argument('--auto-rectify', action=argparse.BooleanOptionalAction)
    group.add_argument('--shift-xy', type=float, nargs=2, metavar=('X', 'Y'))
    p.set_defaults(handler=run)


def healthy(service, port):
    client = Client(f'127.0.0.1:{port}', timeout=0.5)
    try:
        if service == 'map':
            return 'maps_dir' in client.get('/api/version')
        info = client.get('/local/health')
        return info.get('mode') == 'local' and ('task1' in info.get('capabilities', [])) == (service == 'race')
    except RuntimeError:
        return False


def run(ctx, args):
    script, default = SERVICES[args.service]
    port = default if args.port is None else args.port
    if not 1 <= port <= 65535:
        raise ValueError('端口范围 1–65535')
    url = f'http://127.0.0.1:{port}'
    cmd = [sys.executable, '-X', 'utf8', str(ROOT / script), '--port', str(port)]
    opts = []
    for flag, path in [('--field', args.field), ('--out', args.out)]:
        if path is not None:
            opts.extend([flag, str(path.expanduser().resolve())])
    if args.auto_rectify:
        opts.append('--auto-rectify')
    if args.rectify_deg is not None:
        opts.extend(['--rectify-deg', str(args.rectify_deg)])
    if args.shift_xy:
        opts.extend(['--shift-xy', *map(str, args.shift_xy)])
    if not all(math.isfinite(v) for v in [args.rectify_deg or 0, *(args.shift_xy or [])]):
        raise ValueError('角度和位移必须为有限数值')
    if args.service == 'race':
        cmd.extend(['--serve', *opts])
    elif opts:
        raise ValueError('地图参数仅适用于 web race')
    if args.extra:
        allowed = {'--ui', '--favicon', '--cars', '--transfer-port', '--transfer-config'}
        if args.service != 'console' or any(a.startswith('-') and a.split('=')[0] not in allowed
                                            for a in args.extra):
            raise ValueError('仅 web console 支持透传：' + ', '.join(sorted(allowed)))
    cmd.extend(args.extra)
    if ctx.dry_run:
        ctx.emit(dict(url=url, argv=cmd, open=args.open))
        return 0

    with socket.socket() as probe:
        if probe.connect_ex(('127.0.0.1', port)) == 0:
            if not healthy(args.service, port):
                raise RuntimeError(f'{port} 已被其他服务占用，改用 --port')
            if opts or args.extra:
                raise RuntimeError(f'{url} 已运行，无法对已有进程应用新参数')
            ctx.emit(dict(url=url, state='already_running'))
            if args.open:
                webbrowser.open(url)
            return 0
    if ctx.verbose:
        print(cmd, file=sys.stderr)
    proc = subprocess.Popen(cmd, stdout=sys.stderr if ctx.json else None)
    try:
        deadline = time.monotonic() + 30
        while proc.poll() is None:
            if healthy(args.service, port):
                ctx.emit(dict(url=url, state='ready', pid=proc.pid))
                if args.open:
                    webbrowser.open(url)
                return proc.wait()
            if time.monotonic() >= deadline:
                raise RuntimeError(f'{url} 启动超时')
            time.sleep(0.2)
        raise RuntimeError(f'{script} 启动失败（退出码 {proc.returncode}）')
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait()
