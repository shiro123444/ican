import json
import sys
from functools import cached_property
from pathlib import Path

from . import ROOT
from .client import Client


def read_object(path):
    data = json.loads(Path(path).expanduser().read_text(encoding='utf-8-sig'))
    if not isinstance(data, dict):
        raise ValueError(f'{path} 应为 JSON 对象')
    return data


def settings(flags, command):
    """Merge profile and job options. Only the CLI selects the operation."""
    profile = {}
    if flags.profile:
        profiles = read_object(ROOT / 'rcc.local.json')
        profile = profiles.get(flags.profile)
        if not isinstance(profile, dict):
            raise ValueError(f'未找到车辆预设 {flags.profile}')
    job = read_object(flags.config) if flags.config else {}
    options = {}
    for source in (profile, job):
        extra = source.keys() - {'car', 'options', 'commands'}
        commands = source.get('commands', {})
        if extra or not isinstance(commands, dict) or not isinstance(source.get('options', {}), dict):
            raise ValueError('配置仅支持 car、options 和 commands：' + ', '.join(sorted(extra)))
        # A profile may be shared by web, race, status and emergency stop.
        if command in ('stop', 'shutdown', 'reboot', 'status', 'doctor', 'install', 'uninstall'):
            continue
        overrides = commands.get(command, {})
        if not isinstance(overrides, dict):
            raise ValueError(f'commands.{command} 必须为对象')
        options.update(source.get('options', {}))
        options.update(overrides)
    return flags.car if flags.car is not None else job.get('car', profile.get('car')), options


class Context:
    def __init__(self, flags, address):
        self.dry_run = flags.dry_run
        self.json = flags.json
        self.verbose = flags.verbose
        self.address = address

    @cached_property
    def client(self):
        address = self.address
        file = ROOT / 'map_anno/car.json'
        if address is None and file.exists():
            # car.json.port is the SSH port, unrelated to the Web API.
            address = read_object(file).get('host')
        return Client(address)

    def emit(self, data):
        print(json.dumps(data, ensure_ascii=False, indent=None if self.json else 2, default=str), flush=True)

    def confirm(self, message):
        if not sys.stdin.isatty():
            raise RuntimeError('需要在交互终端现场确认')
        print(f'{message}\n输入 YES 确认，其他输入取消：', file=sys.stderr, end='', flush=True)
        if sys.stdin.readline().strip() != 'YES':
            raise RuntimeError('操作已取消')
        return True
