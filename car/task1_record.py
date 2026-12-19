"""Bounded, best-effort side channels for managed Task 1 processes only."""
import csv
import json
import os
from pathlib import Path
import queue
import shutil
import threading
import time


FPS = 12
SEGMENT = 10
RESERVE = 1024 ** 3


def save_json(path, doc):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(doc, ensure_ascii=False, allow_nan=False), encoding='utf8')
    temp.replace(path)


def check_space(path):
    if shutil.disk_usage(path).free <= RESERVE:
        raise OSError('剩余空间不足 1 GiB，已停止记录')


class Recorder:
    def __init__(self, folder, role, options):
        self.folder, self.role, self.options = folder, role, options
        self.queue = queue.Queue(16 if role == 'camera' else 512)
        self.stop = threading.Event()
        self.stats = dict(dropped=0, dropped_frames=0, read_errors=0, sampled_out=0,
                          frames=0, observations=0, states=0, commands=0, scan=0, imu=0,
                          error='', closed=False)
        self.next_capture = 0
        self.handles = {}
        self.video = None
        self.last_event = None
        self.log_count = 0
        self.thread = threading.Thread(target=self._work, daemon=True)
        self.thread.start()

    def offer(self, kind, data):
        if self.stop.is_set():
            return
        try:
            self.queue.put_nowait((kind, time.monotonic(), data))
        except queue.Full:
            self.stats['dropped_frames' if kind == 'frame' else 'dropped'] += 1

    def frame(self, seq, captured, image):
        if not self.options['video'] or self.stop.is_set():
            return
        if captured < self.next_capture:
            self.stats['sampled_out'] += 1
            return
        self.next_capture = max(self.next_capture + 1/FPS, captured + .5/FPS)
        # VideoCapture.read returns a fresh array. All inference/annotation
        # consumers treat this object as read-only; retain it until encoding.
        self.offer('frame', (seq, captured, time.time(), image))

    def close(self):
        self.stop.set()
        self.thread.join(timeout=.8)

    def _report(self):
        save_json(self.folder / (self.role + '.json'), self.stats)

    def _work(self):
        next_check = 0
        try:
            while not self.stop.is_set() or not self.queue.empty():
                now = time.monotonic()
                if now >= next_check:
                    check_space(self.folder)
                    for file in self.handles.values():
                        file.flush()
                    self._report()
                    next_check = now + .5
                try:
                    kind, stamp, data = self.queue.get(timeout=.1)
                except queue.Empty:
                    continue
                self._write(kind, stamp, data)
        except Exception as exc:
            self.stats['error'] = str(exc) or type(exc).__name__
            self.stop.set()
        finally:
            for close in [self._seal_video, *(f.close for f in self.handles.values())]:
                try:
                    close()
                except Exception as exc:
                    self.stats['error'] = str(exc)
            self.stats['closed'] = True
            try:
                self._report()
            except OSError:
                pass  # Absence of a closed report is itself a recorded gap.

    def _file(self, name, header=None):
        if name not in self.handles:
            file = (self.folder / name).open('x', newline='', encoding='utf8')
            self.handles[name] = file
            if header:
                csv.writer(file).writerow(header.split())
        return self.handles[name]

    def _jsonl(self, name, obj):
        self._file(name).write(json.dumps(obj, ensure_ascii=False, allow_nan=False) + '\n')

    def _write(self, kind, stamp, data):
        if kind == 'frame':
            self._frame(*data)
        elif kind == 'vision':
            text, boxes, ms = data
            self._jsonl('vision.jsonl', dict(json.loads(text), mono=stamp, boxes=boxes, inference_ms=ms))
            self.stats['observations'] += 1
        elif kind == 'command':
            csv.writer(self._file('control.csv', 'mono pwm steer speed target xte phase')).writerow((stamp, *data))
            self.stats['commands'] += 1
        elif kind == 'status':
            state = json.loads(data)
            state['mono'] = stamp
            if self.options['motion']:
                columns = 'mono x y yaw speed score recoveries scan_age phase s camera_seq camera_age'
                csv.writer(self._file('trajectory.csv', columns)).writerow(state.get(k) for k in columns.split())
            if self.options['vision'] or self.options['motion']:
                if not self.options['motion']:
                    for key in ('x', 'y', 'yaw', 'speed', 'v_target', 'v', 'steer', 'score', 'scan_age'):
                        state.pop(key, None)
                if not self.options['vision']:
                    for key in ('light', 'walk', 'camera_seq', 'camera_age'):
                        state.pop(key, None)
                self._jsonl('status.jsonl', state)
            events = state.get('events', [])
            key = (state['phase'], state.get('reason'), state.get('next_event'), state.get('recoveries'), len(events))
            if key != self.last_event:
                self._jsonl('events.jsonl', dict(mono=stamp, phase=key[0], reason=key[1], next_event=key[2],
                                                 recoveries=key[3], events=events[self.log_count:]))
                self.last_event, self.log_count = key, len(events)
            self.stats['states'] += 1
        elif kind in ('scan', 'imu'):
            # Serialize in this thread. No additional DDS readers or publishers.
            from rclpy.serialization import serialize_message
            import base64
            (self.folder / 'raw').mkdir(exist_ok=True)
            payload = base64.b64encode(serialize_message(data)).decode('ascii')
            self._jsonl('raw/' + kind + '.jsonl', dict(mono=stamp, cdr=payload))
            self.stats[kind] += 1

    def _frame(self, seq, captured, wall, image):
        import cv2
        if self.video is not None and captured - self.segment_start >= SEGMENT:
            self._seal_video()
        if self.video is None:
            self.segment_start = captured
            self.index = 0
            self.path = self.folder / ('camera_%08d.avi' % seq)
            self.temp = self.path.with_suffix('.part.avi')
            self.size = image.shape[1::-1]
            self.video = cv2.VideoWriter(str(self.temp), cv2.VideoWriter_fourcc(*'MJPG'), FPS, self.size)
            if not self.video.isOpened():
                self.video = None
                raise OSError('无法打开 MJPEG 录像编码器')
        if image.shape[1::-1] != self.size:
            raise ValueError('摄像头分辨率发生变化')
        self.video.write(image)
        csv.writer(self._file('frames.csv', 'sequence captured wall segment index')).writerow(
            (seq, captured, wall, self.path.name, self.index))
        self.index += 1
        self.stats['frames'] += 1

    def _seal_video(self):
        if self.video is None:
            return
        import cv2
        video, self.video = self.video, None
        video.release()
        probe = cv2.VideoCapture(str(self.temp))
        try:
            if not probe.isOpened() or probe.get(cv2.CAP_PROP_FRAME_COUNT) != self.index or not probe.read()[0]:
                raise OSError('录像段校验失败：' + self.temp.name)
        finally:
            probe.release()
        self.temp.replace(self.path)


def connect(role):
    try:
        config = json.loads(os.environ['TASK1_RECORD'])
        return Recorder(Path(config['folder']), role, config['options'])
    except Exception as exc:
        print('场测记录未启动:', exc, flush=True)
        return None
