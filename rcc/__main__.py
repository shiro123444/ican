"""Entrypoint for both python -m rcc and checkout launchers."""

import argparse
import importlib
import json
import pkgutil
import re
import sys
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from rcc import commands
from rcc.context import Context, settings


class Parser(argparse.ArgumentParser):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, allow_abbrev=False, **kwargs)


def parsers():
    common = Parser(prog='rcc', add_help=False)
    common.add_argument('--car', metavar='HOST[:PORT]', help='覆盖车辆地址，默认端口 8088')
    common.add_argument('--profile', help='rcc.local.json 中的预设名')
    common.add_argument('--config', help='本次任务的 JSON 文件')
    common.add_argument('--dry-run', action='store_true', help='预览操作')
    common.add_argument('--json', action='store_true', help='每行输出一个 JSON 对象')
    common.add_argument('--verbose', action='store_true', help='输出调试信息')
    root = Parser(prog='rcc', parents=[common], description='RaceCar · 比赛与车辆控制',
                  epilog='rcc help <命令> 查看具体用法；全局参数也可以跟在子命令后。')
    subs = root.add_subparsers(dest='command', metavar='命令')
    for module in pkgutil.iter_modules(commands.__path__):
        if not module.name.startswith('_'):
            importlib.import_module(f'rcc.commands.{module.name}').register(subs)
    return common, root


def option_tokens(options, argv):
    """Pass configured defaults through the same argparse checks as user flags."""
    supplied = {token.partition('=')[0] for token in argv if token.startswith('--')}
    result = []
    for key, value in options.items():
        if not re.fullmatch('[a-z][a-z0-9-]*', key):
            raise ValueError(f'配置选项名无效：{key}')
        flag = '--' + key
        if flag in supplied or '--no-' + key in supplied:
            continue
        if isinstance(value, bool):
            result.append(flag if value else '--no-' + key)
        elif isinstance(value, list):
            if not value or any(type(v) not in (int, float, str) or str(v).startswith('--') for v in value):
                raise ValueError(f'{key} 应是非空的一维参数列表')
            result.extend([flag, *map(str, value)])
        elif isinstance(value, (int, float, str)):
            result.append(f'{flag}={value}')
        else:
            raise ValueError(f'配置值无效：{key}')
    return result


def menu():
    items = {'1': ['web', '--open'], '2': ['race'], '3': ['action', 'list'],
             '4': ['status'], '5': ['web', 'map', '--open'], '6': ['doctor'], 's': ['stop']}
    print('RaceCar · RCC\n  1 比赛 Web    2 正式发车    3 动作库\n  4 查看状态    5 地图标注    6 环境诊断\n  S 紧急停车    Q 退出')
    choice = input('选择：').strip().lower()
    if choice in ('', 'q'):
        return []
    if choice not in items:
        raise ValueError('无效选择')
    return items[choice]


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    common, root = parsers()
    extra = []
    if '--' in argv:
        index = argv.index('--')
        argv, extra = argv[:index], argv[index + 1:]
    flags, tokens = common.parse_known_args(argv)
    try:
        if not tokens or tokens == ['tui']:
            if not sys.stdin.isatty() or flags.json:
                root.print_help()
                return 0
            tokens = menu()
            if not tokens:
                return 0
        if tokens[0] == 'help':
            tokens = tokens[1:] + ['--help']
        address, options = settings(flags, tokens[0])
        args = root.parse_args(tokens + option_tokens(options, tokens))
        if extra and args.command != 'web':
            root.error('只有 web 支持 -- 透传参数')
        args.extra = extra
        ctx = Context(flags, address)
        needs_terminal = (args.command in ('shutdown', 'reboot') or
                          (args.command == 'race' and getattr(args, 'action', None) != 'status') or
                          (args.command == 'action' and getattr(args, 'action_cmd', None) in ('run', 'resume')))
        if needs_terminal and not ctx.dry_run and not sys.stdin.isatty():
            raise RuntimeError('请在交互终端执行并现场确认；仅查看计划请加 --dry-run')
        if ctx.verbose:
            print(f'rcc {args.command} · {sys.executable}', file=sys.stderr)
        return args.handler(ctx, args)
    except (ValueError, RuntimeError, OSError, EOFError) as exc:
        if flags.json:
            print(json.dumps({'ok': False, 'error': str(exc)}, ensure_ascii=False))
        else:
            print(f'rcc: {exc}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    sys.exit(main())
