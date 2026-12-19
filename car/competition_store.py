"""Immutable Task 1 deployments. Only the small index is replaced on activation."""
import hashlib
import json
from pathlib import Path
import re


RUNTIME = ('ackermann.py', 'car_params.json', 'scan_match.py', 'task1_race.py',
           'task1_ros.py', 'yolo_traffic_light_node.py', 'task1_crosswalk.py', 'task1_signal.py',
           'task1_record.py')
PLANS = ('plan_safe.json', 'plan_fast.json')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class CompetitionStore:
    def __init__(self, workspace):
        self.root = Path(workspace) / 'competition'
        self.index = self.root / 'index.json'

    def versions(self):
        if not self.index.exists():
            return dict(current='', previous='')
        index = json.loads(self.index.read_text(encoding='utf-8'))
        if not isinstance(index, dict) or not all(isinstance(index.get(k), str) for k in ('current', 'previous')):
            raise ValueError('版本索引损坏，请检查 competition/index.json')
        return index

    def verify(self, version):
        if not isinstance(version, str) or not re.fullmatch(r'[0-9]{8}_[0-9]{6}_[a-f0-9]{12}', version):
            raise ValueError('请先部署有效的比赛方案')
        folder = self.root / 'releases' / version
        manifest = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
        if not isinstance(manifest, dict) or not isinstance(manifest.get('files'), dict):
            raise ValueError('无效的部署清单')
        field = manifest.get('field')
        if (manifest.get('version') != version or manifest.get('simulation_passed') is not True
                or not isinstance(field, str) or not re.fullmatch(r'[\w-]{1,48}', field)):
            raise ValueError('版本或仿真校验失败')
        expected = {*RUNTIME, *PLANS, field + '.yaml', field + '.pgm'}
        # Keep previously verified releases usable for rollback. Never import
        # a recorder from a release where the module is not in the manifest.
        if not (folder / 'task1_record.py').exists():
            expected.remove('task1_record.py')
        if set(manifest['files']) != expected:
            raise ValueError('部署清单不完整')
        for name, checksum in manifest['files'].items():
            if (folder / name).is_symlink() or digest(folder / name) != checksum:
                raise ValueError('文件校验失败：' + name)
        for name in PLANS:
            plan = json.loads((folder / name).read_text(encoding='utf-8'))
            for ext in ('pgm', 'yaml'):
                if not isinstance(plan, dict) or plan.get(ext + '_sha256') != manifest['files'][field + '.' + ext]:
                    raise ValueError('路线与地图不匹配：' + name)
        return folder, field

    def activate(self, version):
        self.verify(version)
        old = self.versions()['current']
        if old != version:
            tmp = self.index.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(current=version, previous=old)), encoding='utf-8')
            tmp.replace(self.index)
        return self.versions()
