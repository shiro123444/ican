"""Car-side supervisor. The PC is never responsible for keeping a race alive."""
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time
import uuid

from run_store import RunStore, options


class Task1Manager:
    def __init__(self, vehicle, camera, bridge):
        self.vehicle = vehicle
        self.camera = camera
        self.bridge = bridge
        self.worker = None
        self.processes = {}
        self.cancel = threading.Event()
        self.run_id = self.speed = self.owner = ''
        self.started = self.elapsed = 0
        self.latest = {}
        self.received = 0
        self.runs = RunStore(vehicle.store.root)
        self.record_options = {}

    def alive(self):
        return bool(self.worker and self.worker.is_alive())

    def status(self):
        return dict(run_id=self.run_id, speed=self.speed, task=self.latest,
                    status_age=round(time.monotonic() - self.received, 2) if self.received else None,
                    elapsed=round(time.monotonic() - self.started if self.started else self.elapsed, 1),
                    cleaning=self.alive() and self.cancel.is_set())

    def prepare(self, owner, folder, field, speed, query=None):
        # Called under the vehicle lock. All waits happen on the worker.
        self.owner, self.speed = owner, speed
        self.run_id = uuid.uuid4().hex
        self.record_options = options(query or {})
        self.latest, self.received, self.elapsed = {}, 0, 0
        self.cancel.clear()
        self.worker = threading.Thread(target=self._run, args=(folder, field), daemon=True)
        self.worker.start()

    def start(self, owner, run_id):
        if self.owner != owner or not run_id or self.run_id != run_id:
            raise ValueError('请在原准备页面确认本次发车')
        if (self.cancel.is_set() or time.monotonic() - self.received > .5
                or not self.latest.get('ready') or not self.alive()
                or any(proc.poll() is not None for proc in self.processes.values())):
            raise ValueError('发车条件已变化，请重新检查')
        try:
            if self.processes['task'].stdin.write(b'G') != 1:
                raise OSError('写入失败')
        except (OSError, ValueError) as exc:
            self.cancel.set()
            self.disconnect()
            raise RuntimeError('比赛节点未接收发车请求') from exc
        self.started = time.monotonic()
        self.vehicle.mode = 'starting'
        self.vehicle.message = '等待比赛节点确认'

    def disconnect(self):
        # Deliver EOF immediately, even if other cleanup routines block.
        proc = self.processes.get('task')
        if proc and proc.stdin:
            try:
                proc.stdin.close()
            except OSError:
                pass

    def _spawn(self, name, args, log):
        if self.cancel.is_set():
            raise RuntimeError('已取消准备')
        env = os.environ.copy()
        env.pop('TASK1_RECORD', None)
        run = self.runs.active
        if run and run.env and (name == 'task' or (name == 'camera' and (run.opts['video'] or run.opts['vision']))):
            env['TASK1_RECORD'] = run.env
        self.processes[name] = subprocess.Popen(
            args, cwd=self.vehicle.ws, start_new_session=True, bufsize=0,
            env=env,
            stdin=subprocess.PIPE if name == 'task' else subprocess.DEVNULL,
            stdout=log, stderr=subprocess.STDOUT)

    def _monitor(self):
        vehicle = self.vehicle
        deadline = time.monotonic() + 40
        while not self.cancel.wait(.05):
            now = time.monotonic()
            stamp, data = getattr(self.bridge, 'competition_status', (0, {}))
            with vehicle.lock:
                if self.cancel.is_set():
                    return False
                if data.get('run_id') == self.run_id and stamp > self.received:
                    self.received, self.latest = stamp, data
                    if not self.started:
                        vehicle.mode = 'ready' if data.get('ready') else 'preparing'
                        vehicle.message = data.get('reason') or '已就绪，等待确认发车'
                    elif data.get('phase') != 'PREPARE':
                        vehicle.mode = 'running'
                        vehicle.message = '正式比赛中'
                if self.started and self.latest.get('phase') == 'DONE':
                    return True
            for name, proc in self.processes.items():
                if proc.poll() is not None:
                    raise RuntimeError(f'{name} 已退出 ({proc.returncode})，请查看 competition/task1.log')
            if not self.started and self.received and now - self.received > 1:
                raise RuntimeError('准备期间比赛节点失去响应')
            if not self.started and now > deadline:
                raise RuntimeError('准备超时：' + vehicle.message)
            if self.started and (now - self.received > 1 or
                                 (vehicle.mode == 'starting' and now - self.started > 1)):
                raise RuntimeError('比赛节点失去响应')
            if self.camera and not self.camera.paused:
                raise RuntimeError('网页摄像头被重新开启')
        return False

    @staticmethod
    def _terminate(proc):
        # Each child owns its own session. Include ros2 launch descendants.
        for sig, timeout in ((signal.SIGINT, 3), (signal.SIGTERM, 1), (signal.SIGKILL, 1)):
            try:
                os.killpg(proc.pid, sig)
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    proc.poll()  # reap the leader even if descendants are still exiting
                    os.killpg(proc.pid, 0)
                    time.sleep(.05)
            except ProcessLookupError:
                break
        proc.wait(timeout=1)
        try:
            os.killpg(proc.pid, 0)
        except ProcessLookupError:
            return
        raise RuntimeError('进程组仍在运行')

    def _run(self, folder, field):
        v = self.vehicle
        restore_camera = bool(self.camera and not self.camera.paused)
        finished = False
        error = ''
        try:
            self.bridge.quiet()
            self.runs.begin(self.run_id, folder, field, self.speed, self.record_options)
            if self.camera and not self.camera.pause():
                raise RuntimeError('摄像头未释放')
            device = self.camera.device if self.camera else 20
            if not isinstance(device, int):
                # The web stream normally uses a stable /dev/v4l/by-id symlink.
                match = re.fullmatch(r'/dev/video(\d+)', os.path.realpath(device))
                if not match:
                    raise RuntimeError(f'无法确认比赛摄像头设备：{device}')
                device = int(match[1])
            with (v.store.root / 'task1.log').open('ab') as log:
                log.write(f'\n{self.run_id} {folder.name} {self.speed}\n'.encode())
                log.flush()
                self._spawn('base', ['ros2', 'launch', str(Path(__file__).with_name('competition.launch.py').resolve())], log)
                self._spawn('camera', [sys.executable, '-u', str(folder / 'yolo_traffic_light_node.py'),
                                       '--ros-args', '-p', 'light_backend:=horizontal',
                                       '-p', f'camera_index:={device}'], log)
                self._spawn('task', [sys.executable, '-u', str(folder / 'task1_ros.py'),
                                     str(folder / f'plan_{self.speed}.json'), '--field',
                                     str(folder / (field + '.yaml')), '--managed', self.run_id], log)
                finished = self._monitor()
        except Exception as exc:
            error = str(exc)
        finally:
            with v.lock:
                interrupted = v.mode == 'stopped'
                result = ('stopped' if self.started else 'cancelled') if interrupted else (
                    'finished' if finished else 'failed' if error else 'cancelled')
                reason = v.message if interrupted else ('已完赛' if finished else error or '已取消准备')
                self.cancel.set()
                self.disconnect()
                if self.started:
                    self.elapsed, self.started = time.monotonic() - self.started, 0
                if v.mode != 'stopped':
                    v.mode = 'finished' if finished else 'stopped'
                    v.message = ('已完赛' if finished else error or '已取消') + '；请确认实车停车后复位'
            # The stop publisher stays available until the isolated driver is down.
            v.zero()
            for name in ('task', 'camera', 'base'):
                proc = self.processes.get(name)
                if proc:
                    try:
                        self._terminate(proc)
                        del self.processes[name]
                    except Exception as exc:
                        with v.lock:
                            v.mode, v.message = 'stopped', f'{name} 停止未确认：{exc}'
                            result, reason = 'failed', reason + '；' + v.message
                    v.zero()
            try:
                if restore_camera and 'camera' not in self.processes:
                    self.camera.resume()
            finally:
                self.runs.end(result, reason, self.latest)
