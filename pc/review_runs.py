"""Review local Task 1 ZIPs or fetch one sealed record from a car."""
import argparse
from bisect import bisect_right
import csv
import html
import io
import json
from pathlib import Path
import re
import shutil
import sys
import tempfile
from urllib.request import urlopen
import zipfile

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'map_anno'))
from scan_match import read_map_yaml


def fetch(car, name, out):
    if not re.fullmatch(r'[0-9]{8}_[0-9]{6}_[a-f0-9]{32}', name):
        raise ValueError('请填写完整的记录目录名')
    target = out / (name + '.zip')
    if not target.exists():
        with urlopen(car.rstrip('/') + '/api/vehicle/run.zip?name=' + name, timeout=45) as src, \
                target.with_suffix('.part').open('wb') as dest:
            shutil.copyfileobj(src, dest)
        with zipfile.ZipFile(dest.name) as archive:
            if archive.testzip() or json.loads(archive.read('manifest.json'))['run_id'] != name[-32:]:
                raise ValueError('下载校验失败')
        Path(dest.name).replace(target)
    return target


def rows(archive, name):
    if name not in archive.namelist():
        return []
    text = archive.read(name).decode('utf8')
    if name.endswith('.csv'):
        return list(csv.DictReader(io.StringIO(text)))
    result = []
    for line in text.splitlines():
        try:
            result.append(json.loads(line))
        except ValueError:
            if not json.loads(archive.read('summary.json')).get('partial'):
                raise
    return result


def timeline(data, key='mono'):
    times = [float(row[key]) for row in data]
    def at(t):
        i = bisect_right(times, t) - 1
        return data[i] if i >= 0 and t - times[i] < .5 else {}
    return at


def course(archive, meta, tmp):
    field = meta['field']
    name = 'config/plan_' + meta['speed'] + '.json'
    if not all(f in archive.namelist() for f in [name, 'config/'+field+'.pgm', 'config/'+field+'.yaml']):
        return np.zeros((320, 320, 3), np.uint8), lambda x, y: (-1, -1)
    yaml = tmp / 'map.yaml'
    yaml.write_bytes(archive.read('config/'+field+'.yaml'))
    res, (x0, y0) = read_map_yaml(yaml)
    image = cv2.imdecode(np.frombuffer(archive.read('config/'+field+'.pgm'), np.uint8), cv2.IMREAD_COLOR)
    h, w = image.shape[:2]
    scale = 320 / max(h, w)
    canvas = np.full((320, 320, 3), 236, np.uint8)
    small = cv2.resize(image, (max(1, round(w*scale)), max(1, round(h*scale))))
    canvas[:small.shape[0], :small.shape[1]] = small
    def xy(x, y):
        return round((x-x0)*scale/res), round((h-(y-y0)/res)*scale)
    track = [xy(p[1], p[2]) for p in json.loads(archive.read(name)).get('track', [])]
    if track:
        cv2.polylines(canvas, [np.int32(track)], False, (230, 92, 32), 2)
    return canvas, xy


def overlay(archive, meta, dest, tmp):
    frames = rows(archive, 'frames.csv')
    if not frames:
        return 0
    state = timeline(rows(archive, 'status.jsonl'))
    command = timeline(rows(archive, 'control.csv'))
    observations = rows(archive, 'vision.jsonl')
    observed = timeline(observations, 'captured')
    canvas, xy = course(archive, meta, tmp)
    fps = meta['fps']
    video = cv2.VideoWriter(str(dest), cv2.VideoWriter_fourcc(*'mp4v'), fps, (960, 480))
    if not video.isOpened():
        raise OSError('无法创建复盘视频')
    src, segment, last = None, '', None
    count = 0
    try:
        for frame in frames:
            if frame['segment'] != segment:
                if src is not None:
                    src.release()
                    src = None
                segment = frame['segment']
                if segment not in archive.namelist():
                    continue
                path = tmp / 'segment.avi'
                with archive.open(segment) as data, path.open('wb') as file:
                    shutil.copyfileobj(data, file)
                src = cv2.VideoCapture(str(path))
            if src is None:
                continue
            if int(frame['index']) != round(src.get(cv2.CAP_PROP_POS_FRAMES)):
                src.set(cv2.CAP_PROP_POS_FRAMES, int(frame['index']))
            ok, img = src.read()
            if not ok:
                raise OSError('无法解码 ' + segment)
            t = float(frame['captured'])
            s, cmd, obs = state(t), command(t), observed(t)
            if str(obs.get('sequence')) == frame['sequence']:
                for x, y, w, h in obs.get('boxes', []):
                    cv2.rectangle(img, (x,y), (x+w,y+h), (0,255,255), 2)
            if s.get('x') is not None and s.get('y') is not None:
                point = xy(s['x'], s['y'])
                if last is not None:
                    cv2.line(canvas, last, point, (0,105,245), 2)
                last = point
            else:
                last = None
            view = np.zeros((480, 960, 3), np.uint8)
            view[:, :640] = cv2.resize(img, (640, 480))
            view[:320, 640:] = canvas
            lines = [f"{t-meta['mono']:.2f}s  {s.get('phase','-')}  #{frame['sequence']}",
                     f"v {s.get('speed','-')} / {s.get('v_target','-')} m/s",
                     f"steer {cmd.get('steer','-')[:7]}  xte {cmd.get('xte','-')[:7]}",
                     f"{obs.get('light','-')}   walk {str(obs.get('walk') or '-')[:19]}",
                     f"next {s.get('next_event','-')}  recover {s.get('recoveries','-')}"]
            for i, text in enumerate(lines):
                cv2.putText(view, text, (648, 344 + 30*i), cv2.FONT_HERSHEY_SIMPLEX, .5, (245,245,245), 1, cv2.LINE_AA)
            video.write(view)
            count += 1
    finally:
        if src is not None:
            src.release()
        video.release()
    return count


def review(path, out):
    with zipfile.ZipFile(path) as archive, tempfile.TemporaryDirectory() as tmp:
        if archive.testzip():
            raise ValueError('ZIP 校验失败：' + str(path))
        meta = json.loads(archive.read('manifest.json'))
        summary = json.loads(archive.read('summary.json'))
        dest = out / (path.stem + '.mp4')
        count = overlay(archive, meta, dest, Path(tmp))
        report = dict(run_id=meta['run_id'], version=meta['version'], speed=meta['speed'],
                      result=summary['result'], duration=summary.get('duration'), recoveries=summary.get('recoveries'),
                      frames=count, reason=summary.get('reason'), warnings='；'.join(summary['warnings']))
        body = ''.join(f'<p>{k}：{html.escape(str(v))}</p>' for k, v in report.items())
        if count:
            body += f'<p>蓝线为计划，橙线为实际。逐帧按采集时间匹配，缺帧处时间会跳过。</p><video controls width="960" src="{html.escape(dest.name)}"></video>'
        body += '<pre>' + html.escape('\n'.join(json.dumps(e, ensure_ascii=False) for e in rows(archive, 'events.jsonl'))) + '</pre>'
        dest.with_suffix('.html').write_text('<meta charset="utf-8"><title>场测复盘</title><h1>场测复盘</h1>' + body, encoding='utf8')
        return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archives', type=Path, nargs='*')
    parser.add_argument('--out', type=Path, default=Path('review'))
    parser.add_argument('--car', help='http://车端IP:8088')
    parser.add_argument('--name', help='车端 runs 下的目录名')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.car and args.name:
        args.archives.append(fetch(args.car, args.name, args.out))
    if not args.archives:
        parser.error('请指定 ZIP 文件或 --car 和 --name')
    reports = [review(path, args.out) for path in args.archives]
    with (args.out / 'comparison.csv').open('w', encoding='utf-8-sig', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=reports[0])
        writer.writeheader()
        writer.writerows(reports)
    print(args.out.resolve())


if __name__ == '__main__':
    main()
