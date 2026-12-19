import os
import shlex
from pathlib import Path

from rcc import ROOT


def register(subparsers):
    for name, text in [('install', '注册当前仓库的 rcc'), ('uninstall', '移除当前仓库的 rcc')]:
        p = subparsers.add_parser(name, help=text)
        p.add_argument('--bin-dir', type=Path, default=Path.home() / '.local/bin')
        p.set_defaults(handler=run)


def run(ctx, args):
    directory = args.bin_dir.expanduser().resolve()
    if os.name == 'nt':
        target = directory / 'rcc.cmd'
        content = f'@echo off\n@rem racecar rcc\n"{ROOT / "rcc.cmd"}" %*\n'
    else:
        target = directory / 'rcc'
        content = f'#!/bin/sh\n# racecar rcc\nexec sh {shlex.quote(str(ROOT / "rcc.sh"))} "$@"\n'
    present = target.exists()
    if target.is_symlink() or (present and (not target.is_file() or target.read_text() != content)):
        raise RuntimeError(f'{target} 已存在且不属于本仓库，拒绝覆盖或删除')
    if args.command == 'install':
        names = ('rcc.exe', 'rcc.cmd', 'rcc.bat', 'rcc.ps1', 'rcc.com') if os.name == 'nt' else ('rcc',)
        for folder in os.get_exec_path():
            for name in names:
                other = Path(folder) / name
                if other.is_file() and other.resolve() not in (target, ROOT / 'rcc.cmd', ROOT / 'rcc.ps1'):
                    raise RuntimeError(f'已有同名命令 {other}，请先解决冲突')
        if not ctx.dry_run:
            directory.mkdir(parents=True, exist_ok=True)
            if not present:
                with target.open('x') as output:
                    output.write(content)
            if os.name != 'nt':
                target.chmod(0o755)
    elif present and not ctx.dry_run:
        target.unlink()
    ctx.emit(dict(command=args.command, path=target, dry_run=ctx.dry_run,
                  on_path=directory in [Path(p).resolve() for p in os.get_exec_path() if p]))
    return 0
