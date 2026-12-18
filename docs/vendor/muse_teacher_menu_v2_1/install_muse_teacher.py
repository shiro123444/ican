#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Back up and install teacher menu + manual reverse fixes. Never starts ROS nodes."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys
import tempfile
import time
import muse_calibrate as core

ROOT = Path(__file__).resolve().parent
PROJECT = Path('/home/bianbu/racecar')
CONFIG = PROJECT / 'calibration/muse_calibration.json'
VERSION = '2.0'


def seed():
    return {'schema': 1, 'device': '/dev/car', 'baud': 38400,
            'values': {'motor_stop': 1500, 'servo_center': 1530,
                       'forward_start': None, 'reverse_start': None,
                       'deadband_low': None, 'deadband_high': None},
            'verified': {'motor_stop': False, 'servo_center': False},
            'observations': [], 'note': 'Legacy launch candidates only, NOT measured.'}


def cpp_patch(text):
    if '#include "muse_calibration_defaults.hpp"' in text:
        return text
    for name, key in [('neutral_motor_pwm', 'motor_stop'), ('neutral_servo_pwm', 'servo_center')]:
        old = 'declare_parameter<int>("%s", 1500);' % name
        core.require(text.count(old) == 1, '未知C++结构，拒绝修改: ' + name)
        new = 'declare_parameter<int>("%s", muse_default("%s", 1500));' % (name, key)
        text = text.replace(old, new)
    return '#include "muse_calibration_defaults.hpp"\n' + text


def install_plan():
    core.MOTOR_BOUNDS = (1330, 1680)
    mapping = {}
    if CONFIG.exists():
        core.read_config(CONFIG)
    else:
        mapping[CONFIG] = (json.dumps(seed(), ensure_ascii=False, indent=2) + '\n').encode()
    launch_roots = [PROJECT / 'src/racecar/launch', PROJECT / 'install/racecar/share/racecar/launch']
    for directory in launch_roots:
        for candidate in directory.glob('*.launch.py'):
            path = core.inside(candidate, PROJECT)
            old = path.read_text(encoding='utf-8')
            new = core.patch_launch(old, CONFIG)
            compile(new, str(path), 'exec')
            if new != old:
                mapping[path] = new.encode('utf-8')
    scripts = PROJECT / 'src/racecar/scripts'
    teleops = [scripts / 'racecar_teleop.py'] + list((PROJECT / 'install/racecar').rglob('racecar_teleop.py'))
    for candidate in teleops:
        path = core.inside(candidate, PROJECT)
        core.require(path.is_file(), '未找到遥控程序')
        mapping[path] = (ROOT / 'racecar_teleop_fixed.py').read_bytes()
        mapping[path.parent / 'muse_teleop_logic.py'] = (ROOT / 'muse_teleop_logic.py').read_bytes()
    for name in ('racecar_driver_node.cpp', 'racecar_driver_node_one.cpp'):
        path = PROJECT / 'src/racecar_driver/src' / name
        mapping[path] = cpp_patch(path.read_text(encoding='utf-8')).encode('utf-8')
    mapping[PROJECT / 'src/racecar_driver/include/muse_calibration_defaults.hpp'] = (ROOT / 'muse_calibration_defaults.hpp').read_bytes()
    mapping = {core.inside(p, PROJECT): raw for p, raw in mapping.items()}
    for path, raw in mapping.items():
        if path.suffix == '.py':
            compile(raw, str(path), 'exec')
    return {p: raw for p, raw in mapping.items() if not p.exists() or p.read_bytes() != raw}


def original_entry(path, backup, number):
    core.inside(path, PROJECT)
    entry = {'path': str(path), 'existed': path.exists()}
    if path.exists():
        info = path.stat()
        raw = path.read_bytes()
        name = '%03d.original' % number
        core.atomic_bytes(backup / name, raw)
        entry.update(backup=name, before=core.digest(raw), mode=stat.S_IMODE(info.st_mode), uid=info.st_uid, gid=info.st_gid)
    return entry


def restore_entries(entries, backup):
    for entry in reversed(entries):
        path = core.inside(Path(entry['path']), PROJECT)
        if entry['existed']:
            old = (backup / entry['backup']).read_bytes()
            core.require(core.digest(old) == entry['before'], '备份校验失败')
            core.atomic_bytes(path, old)
            os.chmod(path, entry['mode'])
            os.chown(path, entry['uid'], entry['gid'])
        elif path.exists():
            path.unlink()  # one explicitly recorded file; no recursive removal


def rollback(manifest):
    core.ensure_no_conflicts('/dev/car')
    data = json.loads(manifest.read_text())
    core.require(data['project'] == str(PROJECT), '恢复清单不属于本车项目')
    for entry in data['files']:
        path = core.inside(Path(entry['path']), PROJECT)
        core.require(path.exists() and core.digest(path.read_bytes()) == entry['after'],
                     '安装后文件又被修改，拒绝覆盖: ' + str(path))
    core.require(data['status'] == 'installed', '清单不是已完成安装状态')
    restore_entries(data['files'], manifest.parent)
    print('已恢复安装前源码、默认配置和两个驱动可执行文件；没有启动底盘。')


def install(write):
    import pwd
    core.require(PROJECT.is_dir(), '本工具只适用于已核查的 /home/bianbu/racecar')
    changes = install_plan()
    print('计划更新:')
    for path in changes:
        print(path)
    print('不会启动车辆，不会执行串口试探；保留默认导航L1的前进规划限制。')
    if not write:
        print('仅预览；加 --apply 安装并编译底盘驱动。')
        return
    core.ensure_no_conflicts('/dev/car')
    core.require(os.geteuid() == 0, '请用 sudo')
    owner = PROJECT.stat()
    username = pwd.getpwuid(owner.st_uid).pw_name
    core.require(username == 'bianbu', '项目属主与核查车辆不一致，拒绝自动编译')
    for tool in ('runuser', 'bash', 'g++', 'colcon'):
        core.require(shutil.which(tool), '缺少工具: ' + tool)
    backup = PROJECT / 'calibration/backups' / ('teacher_install_' + str(time.time_ns()))
    backup.mkdir(parents=True, exist_ok=False)
    binaries = [PROJECT / 'install/racecar_driver/lib/racecar_driver' / name
                for name in ('racecar_driver_node', 'racecar_driver_node_one')]
    entries = [original_entry(path, backup, index) for index, path in enumerate(list(changes) + binaries)]
    manifest = {'project': str(PROJECT), 'version': VERSION, 'status': 'prepared', 'files': entries}
    manifest_path = backup / 'install_manifest.json'
    core.atomic_bytes(manifest_path, json.dumps(manifest, indent=2).encode())
    print('全部原文件与旧二进制已备份:', manifest_path, flush=True)
    try:
        for path, raw in changes.items():
            core.atomic_bytes(path, raw)
            os.chmod(path, 0o755 if path.name == 'racecar_teleop.py' else 0o644)
            os.chown(path, owner.st_uid, owner.st_gid)
            core.require(path.read_bytes() == raw, '写后回读失败')
        core.read_config(CONFIG)
        # Exercise the C++ loader against a temporary calibration file. This
        # executable only reads JSON and checks ints; no ROS or serial code.
        with tempfile.TemporaryDirectory(prefix='muse_defaults_test_') as temp:
            temp_path = Path(temp)
            fixture = temp_path / 'fixture.json'
            fixture.write_text('{"values":{"motor_stop":1507,"servo_center":1541}}')
            header = (ROOT / 'muse_calibration_defaults.hpp').read_text().replace(str(CONFIG), str(fixture))
            (temp_path / 'fixture.hpp').write_text(header)
            program = '#include "fixture.hpp"\nint main(){try{return muse_default("motor_stop",0)==1507 && muse_default("servo_center",0)==1541 ? 0 : 1;}catch(...){return 2;}}\n'
            executable = temp_path / 'check_defaults'
            subprocess.run(['g++', '-std=c++17', '-x', 'c++', '-', '-I', temp, '-o', str(executable)], input=program, text=True, check=True, timeout=120)
            subprocess.run([str(executable)], check=True, timeout=10)
            fixture.write_text('{"values":{"motor_stop":2000,"servo_center":1541}}')
            core.require(subprocess.run([str(executable)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 2,
                         'C++ 越界保护未生效')
            print('C++共享配置读取和越界拒绝测试通过。', flush=True)
        shell = ('source /opt/ros/humble/setup.bash\n'
                 'source /home/bianbu/racecar/install/setup.bash\n'
                 'exec colcon build --packages-select racecar_driver --symlink-install --event-handlers console_direct+\n')
        print('以 bianbu 身份编译两个驱动，不运行它们。', flush=True)
        subprocess.run(['runuser', '-u', username, '--', '/bin/bash', '-c', shell], cwd=str(PROJECT), check=True, timeout=900)
        for entry in entries:
            path = Path(entry['path'])
            entry['after'] = core.digest(path.read_bytes())
        manifest['status'] = 'installed'
        core.atomic_bytes(manifest_path, json.dumps(manifest, indent=2).encode())
        print('安装/编译完成；默认值仍为配置中候选值，未自动认定校准完成。')
        print('需要回滚时使用:', manifest_path)
    except BaseException:
        print('安装失败，正在恢复原文件与旧二进制。', file=sys.stderr)
        restore_entries(entries, backup)
        manifest['status'] = 'rolled_back_after_error'
        core.atomic_bytes(manifest_path, json.dumps(manifest, indent=2).encode())
        raise


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true')
    parser.add_argument('--rollback', type=Path)
    args = parser.parse_args()
    if args.rollback:
        rollback(args.rollback.resolve())
    else:
        install(args.apply)
