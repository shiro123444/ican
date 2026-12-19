"""Supervised camera process. Only the supervisor thread waits on IPC."""
import faulthandler
import sys
import json
import multiprocessing as mp
import os
import socket
import struct
import threading
import time
import traceback

from vision import CameraStream, NearField, RoadPerception


def _read(sock, size):
    data = bytearray()
    while len(data) < size:
        part = sock.recv(size - len(data))
        if not part:
            raise EOFError('vision peer closed')
        data.extend(part)
    return bytes(data)


def _send(sock, meta, raw=b'', overlay=b''):
    header = json.dumps(meta, separators=(',', ':'), allow_nan=False).encode()
    sock.sendall(struct.pack('!III', len(header), len(raw), len(overlay)) + header)
    if raw:
        sock.sendall(raw)
    if overlay:
        sock.sendall(overlay)


def _receive(sock):
    header, raw, overlay = struct.unpack('!III', _read(sock, 12))
    if header > 65536 or max(raw, overlay) > 8 * 1024 * 1024:
        raise ValueError('oversized vision packet')
    return json.loads(_read(sock, header)), _read(sock, raw), _read(sock, overlay)


def _worker(sock, device, width, height, scale, quality, fps):
    if sys.stderr is not None:
        faulthandler.enable()
    sock.settimeout(10)
    camera = CameraStream(device, width, height)
    try:
        near = NearField()
        road = RoadPerception(camera)
        previous = reset = 0
        next_image = next_road = 0.0
        while True:
            request, _, _ = _receive(sock)
            if camera.enabled and (not camera.thread.is_alive() or
                                   time.monotonic() - camera.progress > 5):
                raise RuntimeError('camera capture stalled')
            if request['busy'] != camera.has_clients():
                if request['busy']:
                    camera.acquire()
                else:
                    camera.release()
            if reset != request['reset']:
                road.reset_latch()
                reset = request['reset']
            road.params = request['params']
            road.locked = request['locked']
            with camera.lock:
                seq, frame, stamp = camera.sequence, camera.frame, camera.captured
            reply = {'enabled': camera.enabled, 'online': camera.available, 'stamp': stamp}
            raw = overlay = b''
            if camera.available and seq != previous and frame is not None:
                previous = seq
                reply['sample'] = near.band_img(frame, camera.cv2)
                if request['stream'] and stamp >= next_image:
                    raw = camera.jpeg(frame, scale, quality) or b''
                    next_image = stamp + 1 / fps - .003
                if request['active'] and stamp >= next_road:
                    next_road = stamp + 1 / max(1, road.params['rate']) - .003
                    try:
                        road.process(frame)
                        if request['overlay']:
                            overlay = road.jpeg(quality) or b''
                        reply.update(road=road.road, metrics=road.metrics)
                    except Exception as exc:
                        reply['error'] = str(exc)
            else:
                time.sleep(.01 if request['busy'] else .08)
            _send(sock, reply, raw, overlay)
    except (EOFError, BrokenPipeError, ConnectionResetError):
        pass
    finally:
        sock.close()
        if not camera.stop():
            # Never tear down OpenCV under a native read still in progress.
            os._exit(2)


class PerceptionView(RoadPerception):
    """Web-side settings and latest result; no native dependencies."""
    def __init__(self):
        super().__init__()
        self.generation = 0

    def reset_latch(self):
        with self.lock:
            self.generation += 1
            self.locked = False
            self.metrics['locked'] = False
        return True

    def set_publish(self, on):
        with self.lock:
            self.publish_on = bool(on)
            return self.publish_on

    def watch(self, delta):
        with self.lock:
            self.watchers = max(0, self.watchers + delta)

    def jpeg(self):
        with self.lock:
            return self.annot if time.time() - self.annot_time < 1.5 else None


class VisionClient:
    def __init__(self, device, width, height, scale, quality, fps, near, bridge,
                 *, worker=_worker, timeout=3.0, idle_seconds=30):
        self.device = device
        self.args = (device, width, height, scale, quality, fps)
        self.near = near
        self.bridge = bridge
        self.perception = PerceptionView()
        self.worker = worker
        self.timeout = timeout
        self.idle_seconds = max(0, idle_seconds)
        self._last_use = 0
        self.enabled = True
        self.paused = False
        self._online = False
        self._stamp = 0.0
        self._clients = self._seq = self.restarts = 0
        self._jpeg = None
        self._state = threading.Condition()
        self._closing = False
        self._idle = True
        self.process = None
        self.thread = threading.Thread(target=self._supervise, name='vision-supervisor', daemon=True)
        self.thread.start()

    @property
    def idle(self):
        return self._idle and not self.paused and not self._needed()

    def _needed(self):
        return bool(self._clients or self.perception.active or self.near.enable or self.near.learn_left)

    @property
    def available(self):
        return self._online and not self.paused and time.monotonic() - self._stamp < 1.5

    def acquire(self):
        with self._state:
            self._clients += 1
            self._state.notify_all()

    def release(self):
        with self._state:
            self._clients = max(0, self._clients - 1)

    def latest(self):
        with self._state:
            return self._seq, self._jpeg if self.available else None

    def jpeg(self):
        return self.latest()[1]

    def pause(self):
        # Acknowledgement means the old OS process has exited, even during open().
        with self._state:
            self.paused = True
            self.near.invalidate()
            self._state.notify_all()
            self._state.wait_for(lambda: self._idle or not self.paused, self.timeout + 2.5)
            return self.paused and self._idle

    def resume(self):
        with self._state:
            self.paused = False
            self._state.notify_all()

    def stop(self):
        with self._state:
            self._closing = True
            self._state.notify_all()
        self.thread.join(self.timeout + 3)
        return not self.thread.is_alive()

    def _request(self):
        p = self.perception
        with p.lock:
            return dict(params=dict(p.params), active=p.active, overlay=bool(p.watchers),
                        busy=bool(self._clients or p.active or self.near.learn_left), stream=bool(self._clients),
                        locked=p.locked, reset=p.generation, publish=p.publish_on)

    def _accept(self, request, reply, raw, overlay):
        p = self.perception
        stamp = reply['stamp']
        with self._state:
            if self.paused or self._closing:
                return
            self.enabled = reply['enabled']
            self._stamp = stamp
            self._online = reply['online']
            if not self.available:
                self._jpeg = None
                self.near.invalidate()
                p.annot = None
            elif 'sample' in reply:
                self.near.update(reply['sample'], stamp)
                if raw:
                    self._jpeg = raw
                self._seq += 1
        with p.lock:
            p.enabled = self.enabled
            if 'error' in reply:
                p.last_error = reply['error']
            if not self.available or 'road' not in reply or request['reset'] != p.generation:
                return
            p.last_error = None
            p.road, p.metrics = reply['road'], reply['metrics']
            p.locked = p.metrics['locked']
            p.annot, p.annot_time = overlay or None, time.time()
            publish = p.publish_on and request['publish']
        if publish:
            try:
                self.bridge.publish_road(json.dumps(p.road))
            except Exception as exc:
                p.last_error = f'ROS publish: {exc}'

    def _session(self):
        # Spawn avoids inheriting ROS threads, DDS sockets and native library locks.
        parent, child = socket.socketpair()
        proc = mp.get_context('spawn').Process(target=self.worker, name='racecar-vision',
                                                args=(child, *self.args), daemon=True)
        try:
            with child:
                proc.start()
            self.process = proc
            parent.settimeout(self.timeout)
            while not self.paused and not self._closing:
                if self._needed():
                    self._last_use = time.monotonic()
                elif time.monotonic() - self._last_use >= self.idle_seconds:
                    return True
                request = self._request()
                _send(parent, request)
                self._accept(request, *_receive(parent))
            return True
        finally:
            parent.close()
            self._online = False
            self._jpeg = None
            self.near.invalidate()
            self.perception.enabled = False
            self.perception.annot = None
            if proc.pid is not None:
                proc.join(1.3)
                if proc.is_alive():
                    proc.kill()
                    proc.join()
                print(f'[vision] pid={proc.pid} exit={proc.exitcode}', flush=True)
            self.process = None
            proc.close()

    def _supervise(self):
        delay = .25
        while True:
            with self._state:
                while not self._closing and (self.paused or not self._needed()):
                    self._state.wait(.25)
                if self._closing:
                    return
                self._idle = False
            start = self._last_use = time.monotonic()
            clean = False
            try:
                clean = self._session()
            except (EOFError, OSError) as exc:
                self.perception.last_error = str(exc)
                print(f'[vision] IPC interrupted: {exc}', flush=True)
            except Exception as exc:
                self.perception.last_error = str(exc)
                traceback.print_exc()
            with self._state:
                self._idle = True
                self._state.notify_all()
                if not clean and not self.paused and not self._closing:
                    if time.monotonic() - start > 30:
                        delay = .25
                    self.restarts += 1
                    self._state.wait_for(lambda: self.paused or self._closing, delay)
                    delay = min(15, delay * 2)
