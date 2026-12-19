"""Supervisor-owned field records. No ROS dependency and no drive privileges."""
import csv
import json
import os
from pathlib import Path
import re
import shutil
import threading
import time
import zipfile

from task1_record import FPS, RESERVE, check_space, save_json


DEFAULTS = dict(enabled=True, video=True, motion=True, vision=True, system=True, raw=False)
RUN = re.compile(r'[0-9]{8}_[0-9]{6}_[a-f0-9]{32}')


def options(query):
    return {k: query.get('record_' + k, str(int(v))) == '1' for k, v in DEFAULTS.items()}


def read(path):
    try:
        if not path.is_symlink():
            data = json.loads(path.read_text(encoding='utf8'))
            if isinstance(data, dict):
                return data
    except (OSError, ValueError):
        pass
    return {}


def files(folder):
    base = folder.resolve()
    for path in folder.rglob('*'):
        if path.is_file() and not path.is_symlink() and path.resolve() == base / path.relative_to(folder):
            yield path


def gaps(folder, final=False):
    opts = read(folder / 'manifest.json').get('options', {})
    warnings = []
    reports = {}
    for role in ('camera', 'task'):
        if role == 'camera' and not (opts.get('video') or opts.get('vision')):
            continue
        report = reports[role] = read(folder / (role + '.json'))
        if report.get('error'):
            warnings.append(role + ': ' + report['error'])
        if final and not report.get('closed'):
            warnings.append(role + ' 未正常封存')
        for key, label in [('dropped_frames', '录像丢帧'), ('dropped', '队列丢弃'), ('read_errors', '相机读取失败')]:
            if report.get(key):
                warnings.append(f'{role} {label} {report[key]}')
    if final:
        for role, key, enabled, label in [('task', 'states', True, '任务状态'),
                ('camera', 'frames', opts.get('video'), '录像'),
                ('camera', 'observations', opts.get('vision'), '视觉观测'),
                ('task', 'imu', opts.get('raw'), 'IMU'), ('task', 'scan', opts.get('raw'), '雷达')]:
            if enabled and not reports.get(role, {}).get(key):
                warnings.append('缺少' + label)
        if any(folder.glob('*.part.avi')):
            warnings.append('存在未封存录像段')
    return reports, warnings


class RunStore:
    def __init__(self, root):
        self.root = root / 'runs'
        self.active = None
        self.error = ''
        self.lock = threading.Lock()
        self.downloads = set()

    def folders(self):
        if not self.root.exists():
            return []
        if self.root.is_symlink():
            raise ValueError('记录目录不允许使用符号链接')
        def started(folder):
            stamp = read(folder / 'manifest.json').get('started')
            return stamp if isinstance(stamp, (int, float)) else folder.stat().st_mtime
        return sorted((p for p in self.root.iterdir() if RUN.fullmatch(p.name)
                       and not p.is_symlink() and p.is_dir()), key=started, reverse=True)

    def recover(self):
        # Called only after checking for surviving managed processes at boot.
        try:
            for folder in self.folders():
                if not read(folder / 'summary.json'):
                    reports, warnings = gaps(folder, True)
                    save_json(folder / 'summary.json', dict(result='interrupted', partial=True,
                              reason='异常中断，结束时间未知', warnings=['记录截断'] + warnings, reports=reports))
        except Exception as exc:
            self.error = str(exc)

    def begin(self, run_id, release, field, speed, opts):
        self.error = ''
        if not opts['enabled']:
            return None
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            with self.lock:
                folders = self.folders()
                # Opt-in: zero keeps all runs. Never evict an interrupted,
                # pinned, unrecognized or currently downloading record.
                limit = int(os.getenv('TASK1_KEEP_RUNS', '0'))
                if limit > 0:
                    for old in folders[limit-1:]:
                        if (old not in self.downloads and not (old / '.keep').exists()
                                and read(old / 'manifest.json').get('run_id') == old.name[-32:]
                                and read(old / 'summary.json').get('result') in ('finished', 'cancelled', 'stopped', 'failed')):
                            shutil.rmtree(old)
            check_space(self.root)
            folder = self.root / (time.strftime('%Y%m%d_%H%M%S_') + run_id)
            folder.mkdir()
            run = Run(folder, release, field, speed, opts, run_id)
            self.active = run
            run.open()
            return run
        except Exception as exc:
            self.error = '记录启动失败：' + str(exc)
            if self.active:
                self.end('failed', self.error, {})
            return None

    def end(self, result, reason, latest):
        run = self.active
        if run:
            try:
                run.close(result, reason, latest)
            except Exception as exc:
                self.error = '封存失败：' + str(exc)
            finally:
                self.active = None

    def listing(self):
        items = []
        for folder in self.folders():
            meta = read(folder / 'manifest.json')
            summary = read(folder / 'summary.json')
            active = self.active
            running = active is not None and active.folder == folder
            if running:
                reports, warnings = gaps(folder)
                summary = dict(result='recording', reports=reports, warnings=warnings + active.warnings)
            size = 0
            for path in files(folder):
                try:
                    size += path.stat().st_size
                except FileNotFoundError:
                    continue  # Atomic metadata and segment renames during recording.
            items.append(dict(name=folder.name, speed=meta.get('speed'), version=meta.get('version'),
                              size=size,
                              locked=(folder / '.keep').exists(), sealed=bool(summary) and not running,
                              **summary))
        free = shutil.disk_usage(self.root if self.root.exists() else self.root.parent.parent).free
        return dict(ok=True, items=items, free=free, reserve=RESERVE, error=self.error,
                    minutes=max(0, (free - RESERVE) // (60 * 1024 ** 2)))

    def _sealed(self, name):
        if not isinstance(name, str) or not RUN.fullmatch(name):
            raise ValueError('无效的记录名')
        folder = self.root / name
        active = self.active
        if (self.root.is_symlink() or folder.is_symlink() or not read(folder / 'summary.json')
                or (active and active.folder == folder)):
            raise ValueError('记录不存在或尚未封存')
        return folder

    def pin(self, name, keep):
        with self.lock:
            marker = self._sealed(name) / '.keep'
            if keep:
                marker.touch(exist_ok=True)
            else:
                marker.unlink(missing_ok=True)

    def download(self, name, handler):
        with self.lock:
            folder = self._sealed(name)
            if folder in self.downloads:
                raise ValueError('该记录正在下载')
            self.downloads.add(folder)
        try:
            handler.send_response(200)
            handler.send_header('Content-Type', 'application/zip')
            handler.send_header('Content-Disposition', f'attachment; filename="{name}.zip"')
            handler.send_header('Cache-Control', 'no-store')
            handler.send_header('Connection', 'close')
            handler.close_connection = True
            handler.end_headers()
            with zipfile.ZipFile(handler.wfile, 'w', allowZip64=True) as archive:
                for path in files(folder):
                    archive.write(path, path.relative_to(folder))
        finally:
            with self.lock:
                self.downloads.discard(folder)


class Run:
    def __init__(self, folder, release, field, speed, opts, run_id):
        self.folder, self.release, self.opts = folder, release, opts
        self.meta = dict(run_id=run_id, started=time.time(), mono=time.monotonic(), field=field,
                         speed=speed, version=release.name, options=opts, fps=FPS,
                         deployment=read(release / 'manifest.json'))
        self.warnings = []
        self.stop = threading.Event()
        self.system = None
        self.log = folder.parent.parent / 'task1.log'
        self.offset = None
        self.env = ''

    def open(self):
        save_json(self.folder / 'manifest.json', self.meta)
        self.offset = self.log.stat().st_size if self.log.exists() else 0
        if (self.release / 'task1_record.py').is_file():
            self.env = json.dumps(dict(folder=str(self.folder.resolve()), options=self.opts))
        else:
            self.warnings.append('旧版方案缺少记录模块，请重新仿真并部署')
        if self.opts['system']:
            self.system = threading.Thread(target=self._sample, daemon=True)
            self.system.start()

    def _sample(self):
        try:
            with (self.folder / 'system.csv').open('x', newline='', encoding='utf8') as file:
                writer = csv.writer(file)
                writer.writerow(['mono', 'cpu_percent', 'available_kib', 'temp_mC', 'free_bytes', 'dropped_frames'])
                prev = None
                while not self.stop.is_set():
                    check_space(self.folder)
                    cpu = available = temp = ''
                    if Path('/proc/stat').exists():
                        values = list(map(int, Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
                        total, idle = sum(values), sum(values[3:5])
                        if prev and total > prev[0]:
                            cpu = round(100 * (1 - (idle - prev[1]) / (total - prev[0])), 1)
                        prev = total, idle
                        available = next((s.split()[1] for s in Path('/proc/meminfo').read_text().splitlines()
                                          if s.startswith('MemAvailable:')), '')
                        sensor = Path('/sys/class/thermal/thermal_zone0/temp')
                        if sensor.exists():
                            temp = sensor.read_text().strip()
                    writer.writerow([time.monotonic(), cpu, available, temp, shutil.disk_usage(self.folder).free,
                                     read(self.folder / 'camera.json').get('dropped_frames', 0)])
                    file.flush()
                    self.stop.wait(1)
        except Exception as exc:
            self.warnings.append('系统采样中断：' + str(exc))

    def close(self, result, reason, latest):
        self.stop.set()
        if self.system and self.system.is_alive():
            self.system.join(.5)
        reports, warnings = gaps(self.folder, True)
        warnings.extend(self.warnings)
        if result == 'finished' and self.opts['motion'] and not reports['task'].get('commands'):
            warnings.append('缺少控制指令')
        summary = dict(result=result, reason=reason, ended=time.time(), phase=latest.get('phase'),
                       duration=round(time.monotonic() - self.meta['mono'], 3), recoveries=latest.get('recoveries'),
                       reports=reports, warnings=warnings)
        try:
            check_space(self.folder)
            with (self.folder / 'task1.log').open('wb') as out:
                if self.offset is not None and self.log.exists():
                    with self.log.open('rb') as src:
                        src.seek(self.offset)
                        while True:
                            chunk = src.read(256 * 1024)
                            if not chunk:
                                break
                            check_space(self.folder)
                            out.write(chunk)
                out.write(f'\n{result}: {reason}\n'.encode())
            with (self.folder / 'events.jsonl').open('a', encoding='utf8') as out:
                out.write(json.dumps(dict(mono=time.monotonic(), result=result, reason=reason), ensure_ascii=False) + '\n')
            config = self.folder / 'config'
            config.mkdir()
            for name in (self.meta['field'] + '.pgm', self.meta['field'] + '.yaml',
                         'plan_' + self.meta['speed'] + '.json', 'car_params.json'):
                src = self.release / name
                if src.stat().st_size > shutil.disk_usage(self.folder).free - RESERVE:
                    raise OSError('配置快照空间不足')
                shutil.copyfile(src, config / name)
        except OSError as exc:
            warnings.append('归档不完整：' + str(exc))
        summary['partial'] = bool(warnings)
        save_json(self.folder / 'summary.json', summary)
