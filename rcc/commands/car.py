import importlib.util
import sys

from rcc import ROOT
from .web import SERVICES, healthy


def register(subparsers):
    for name, help_text in [('stop', '请求车端紧急停车'), ('status', '查看本地和车辆状态'),
                            ('doctor', '检查本地环境和车端连接')]:
        subparsers.add_parser(name, help=help_text).set_defaults(handler=run)
    p = subparsers.add_parser('car', help='车端状态和进程日志')
    p.add_argument('operation', choices=('status', 'logs'), default='status', nargs='?')
    p.add_argument('--key', default='car', help='日志进程名，默认 car')
    p.set_defaults(handler=run)


def run(ctx, args):
    if args.command == 'stop':
        if ctx.dry_run:
            ctx.emit({'dry_run': True, 'target': ctx.client.base, 'path': '/api/vehicle/stop'})
            return 0
        try:
            result = ctx.client.post('/api/vehicle/stop')
        except (RuntimeError, ValueError, OSError) as exc:
            raise RuntimeError(f'停车未获确认，请立即使用硬件急停。{exc}') from exc
        ctx.emit({'mode': result.get('mode'), 'msg': '已请求停车，请确认实车停止，必要时使用硬件急停'})
        return 0
    if args.command == 'car':
        if args.operation == 'logs':
            ctx.emit(ctx.client.get('/api/logs', key=args.key))
        else:
            ctx.emit(ctx.client.get('/api/vehicle'))
        return 0
    report = {'local': {key: dict(port=port, ready=healthy(key, port))
                        for key, (_, port) in SERVICES.items()}}
    missing = []
    if args.command == 'doctor':
        missing = [name for name in ('numpy', 'scipy') if importlib.util.find_spec(name) is None]
        report.update(python=sys.executable, root=ROOT, missing=missing)
    try:
        report['target'] = ctx.client.base
        state = ctx.client.get('/api/vehicle')
        report['vehicle'] = {k: state.get(k) for k in ('mode', 'msg', 'instance', 'versions')}
    except (RuntimeError, ValueError, OSError) as exc:
        report['error'] = str(exc)
    ctx.emit(report)
    return int(bool(missing or 'error' in report))
