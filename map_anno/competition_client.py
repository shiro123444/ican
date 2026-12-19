"""PC-only file transfer for the 8098 console. No driver or race processes here."""
import json
import math
from pathlib import Path
import re
import shlex
import sys
import tempfile
import time
import urllib.parse
import uuid

import car_ssh
from scan_match import read_map_yaml, read_pgm

HERE = Path(__file__).resolve().parent
CAR = HERE.parent / 'car'
sys.path.insert(0, str(CAR))
from competition_store import PLANS, RUNTIME, digest


def build_files(field, out):
    paths = [field, field.with_suffix('.pgm'), *(out / name for name in PLANS)]
    paths += [HERE / name if (HERE / name).is_file() else CAR / name for name in RUNTIME]
    return {path.name: path for path in paths}


def checksums(field, out):
    return {name: digest(path) for name, path in build_files(field, out).items()}


class CarClient:
    def __init__(self, instance):
        self.cfg, err = car_ssh.load_car_cfg()
        if err:
            raise ValueError(car_ssh.car_hint(err))
        self.ws = car_ssh.car_remote_ws(self.cfg)
        self.instance = instance
        status = self.request('/api/vehicle', post=False) if instance else {}
        if not instance or status.get('instance') != instance:
            raise ValueError('所选车辆与 car.json 的 SSH 目标不一致，或车端已重启')
        self.current = status['versions']['current']

    def run(self, cmd):
        rc, output = car_ssh.car_exec(self.cfg, cmd, timeout=45)
        if rc:
            raise RuntimeError(output.strip() or '车端连接失败')
        return output

    def request(self, path, post=True, **params):
        if post:
            params['instance'] = self.instance
        url = 'http://127.0.0.1:8088' + path + '?' + urllib.parse.urlencode(params)
        payload = json.loads(self.run('curl -sS --max-time 40 ' + ('-X POST ' if post else '') + shlex.quote(url)))
        if not payload.get('ok'):
            raise ValueError(payload.get('msg') or '车端拒绝请求')
        return payload

    def deploy(self, field, out, built):
        if not built or checksums(field, out) != built:
            raise ValueError('地图、路线或程序已变化，请重新仿真')
        version = time.strftime('%Y%m%d_%H%M%S_') + uuid.uuid4().hex[:12]
        remote = f'{self.ws}/competition/releases/{version}'
        self.run('mkdir -p ' + shlex.quote(remote))
        paths = list(build_files(field, out).values())
        with tempfile.TemporaryDirectory() as temp:
            manifest = Path(temp) / 'manifest.json'
            manifest.write_text(json.dumps(dict(version=version, simulation_passed=True,
                                                field=field.stem, files=built)), encoding='utf-8')
            rc, output = car_ssh.car_upload(self.cfg, paths + [manifest], remote + '/', timeout=90)
            if rc:
                raise RuntimeError('上传中断，未激活新版本：' + output.strip())
        self.request('/api/vehicle/activate', version=version, current=self.current)
        self.current = version
        return dict(ok=True, version=version, remote_ws=remote, uploaded=list(built))

    def download(self, name, out, expected=None, exact=False):
        if not re.fullmatch(r'[\w-]{1,48}', name):
            raise ValueError('地图名称应为 1–48 个中英文、数字、下划线或短横线')
        # Use a fresh directory, even for retries. Never pair two different captures.
        folder = out / 'raw' / uuid.uuid4().hex
        folder.mkdir(parents=True)
        for sub in (['src/racecar/map/'] if exact else ['src/racecar/map/', '', 'maps/', 'src/racecar/maps/']):
            for ext in ('pgm', 'yaml'):
                path = folder / f'{name}.{ext}'
                rc, _ = car_ssh.car_download(self.cfg, f'{self.ws}/{sub}{path.name}', str(path), timeout=30)
                if rc or not path.is_file():
                    break
                if expected and digest(path) != expected[ext]:
                    raise ValueError('地图文件校验失败：' + ext)
            else:
                pgm = folder / (name + '.pgm')
                with pgm.open('rb') as f:
                    if f.read(2) != b'P5':
                        raise ValueError('需要 P5 灰度地图')
                w, h, raw = read_pgm(str(pgm))
                text = path.read_text(encoding='utf-8')
                for key in ('resolution', 'origin'):
                    if not re.search(r'(?m)^\s*' + key + ':', text):
                        raise ValueError('地图缺少 ' + key)
                res, origin = read_map_yaml(str(path))
                if (w <= 0 or h <= 0 or len(raw) != w*h or res <= 0 or
                        not all(map(math.isfinite, (res, *origin)))):
                    raise ValueError('无效地图')
                return path
        raise ValueError(f'未能下载 {name}.pgm 和 .yaml')

    def finish_map(self, name, out, retry=None):
        name = name or time.strftime('field_%Y%m%d_%H%M%S')
        if not re.fullmatch(r'[\w-]{1,48}', name):
            raise ValueError('请检查地图名称')
        held = self.request('/api/vehicle/hold_map', session=retry['session'] if retry else '')
        token = held['hold']
        result = dict(ok=False, name=name)
        try:
            if retry:
                hashes = retry['hashes']
            else:
                saved = self.request('/api/map/save', name=name, overwrite=0, set_active=1, hold=token)
                hashes = saved['checksums']
            try:
                field = self.download(name, out, hashes, exact=True)
            except Exception as exc:
                result = dict(ok=False, name=name, retry=dict(hashes=hashes, session=held['session']),
                              error=f'车端已保存 {name}，请重试下载：{exc}')
            else:
                try:
                    self.request('/api/map/slam', engine=held['mapping'][0], on=0, hold=token)
                    result = dict(ok=True, name=name, field_yaml=str(field), msg=f'已保存并校验 {name}，建图已停止')
                except Exception as exc:
                    result = dict(ok=False, name=name, field_yaml=str(field), error=f'已下载 {name}，请检查并手动停止建图：{exc}')
        except Exception as exc:
            result = dict(ok=False, name=name, error=f'保存 {name} 未确认，请检查车端地图列表：{exc}')
        finally:
            try:
                self.request('/api/vehicle/release_map', hold=token)
            except Exception as exc:
                result.update(ok=False, error=(result.get('error') or result.get('msg', '')) +
                              f'；未确认释放存图锁，请检查车端状态：{exc}')
        return result
