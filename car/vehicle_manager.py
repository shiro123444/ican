"""One authority for all HTTP clients, including the local planning console."""
from contextlib import contextmanager
from pathlib import Path
import threading
import time
import uuid

from competition_store import CompetitionStore
from task1_manager import Task1Manager


AUTO = ('nav', 'nav_one', 'go', 'go_one', 'line_follow', 'explorer', 'explorer_save')
STARTS = ('/api/race/start', '/api/replay/start', '/api/replay/resume',
          '/api/nav/goal', '/api/follow/start', '/api/presets/restart') + tuple('/api/start/' + key for key in AUTO)
MAPPING = ('gmapping', 'gmapping_rviz', 'cartographer', 'cartographer_rviz')


class VehicleManager:
    def __init__(self, web, camera, bridge):
        self.web, self.bridge = web, bridge
        self.ws = Path(web.CONFIG['workspace'])
        self.store = CompetitionStore(self.ws)
        self.latch = self.ws / '.vehicle_locked'
        self.lock = threading.RLock()
        self.instance = uuid.uuid4().hex
        self.mode, self.message = 'idle', ''
        self.owner, self.until = '', 0
        self.preview = False
        self.sequences = {}
        self.pending = 0
        self.transition = False
        self.stopping = False
        self.power_token = ''
        self.power_until = 0
        self.power_committed = False
        self.power_error = ''
        self.hold_until = 0
        self.hold = ''
        self.mapping_session = uuid.uuid4().hex
        self.map_phase = ''
        self.guided_map = None
        self.task = Task1Manager(self, camera, bridge)
        if not web.proc_running('task1_ros.py') and not web.proc_running('yolo_traffic_light_node.py'):
            self.task.runs.recover()
        self.require_stop_reset = bool(web.CONFIG.get('require_stop_reset', False))
        if self.require_stop_reset and self.latch.exists():
            self.mode, self.message = 'stopped', '检测到上次停车或任务记录，请确认实车已停后复位'
        elif not self.require_stop_reset:
            self.latch.unlink(missing_ok=True)

    def _release_completed_stop(self):
        # Called under self.lock. Never release while the stop worker or task
        # is still shutting down, or when a power transition is pending.
        if (self.mode == 'stopped' and not self.require_stop_reset and not self.stopping
                and not self.power_token and not self.task.alive() and not self.task.processes):
            self.latch.unlink(missing_ok=True)
            self.mode, self.message = 'idle', ''

    def _expire(self):
        now = time.monotonic()
        if self.power_token and now >= self.power_until:
            self.power_token = ''
        if now >= self.until:
            self.owner = ''  # RosBridge independently enforces the shorter command timeout.
            self.preview = False
        if self.mode == 'saving' and now > self.hold_until and not self.pending:
            self.mode, self.message = 'idle', '存图操作超时，请核对地图和建图进程'

    def mapping(self):
        # Both buttons launch the same shell script. external_running() can see
        # the other button's process even when there is just one SLAM stack.
        keys = []
        for engine in ('gmapping', 'cartographer'):
            pair = (engine, engine + '_rviz')
            owned = [k for k in pair if k in self.web.PROCESSES and self.web.PROCESSES[k].running()]
            if owned:
                keys.extend(owned)
            elif any(self.web.action_live(k) for k in pair):
                keys.append(engine)
        return keys

    def _goal(self):
        return bool(hasattr(self.bridge, 'nav_state') and self.bridge.nav_state().get('active'))

    def _auto(self):
        w = self.web
        return (self._goal() or w.RACE['running'] or (w.FOLLOW and w._busy(w.FOLLOW)) or
                any(w.action_live(k) for k in AUTO) or w.proc_running('task1_ros.py'))

    def snapshot(self):
        self.web.proc_snapshot()  # refresh slow /proc cache outside the control lock
        with self.lock:
            self._expire()
            mapping = self.mapping()
            mode = self.mode
            if mode == 'idle':
                if self._auto():
                    mode = 'external'
                elif mapping:
                    mode = 'mapping'
                elif self.owner:
                    mode = 'manual'
                elif self.web.REPLAY and self.web.REPLAY.running():
                    mode = 'replay'
            try:
                versions = self.store.versions()
            except (OSError, ValueError):
                versions = dict(current='', previous='')
            return dict(ok=True, instance=self.instance, mode=mode, msg=self.message,
                        power_locked=bool(self.power_token),
                        setup=self.mapping_status(mapping),
                        owner=self.owner, mapping=mapping, versions=versions,
                        legacy_lock=self.web.RACE['mode'], stopping=self.stopping,
                        **self.task.status())

    def mapping_status(self, mapping):
        """A launched shell alone is not evidence that the car can map."""
        b, w = self.bridge, self.web
        ros = bool(b and b.available)
        replay = w.REPLAY
        online = not (replay and getattr(replay, 'is_daemon', False) and not replay.online)
        managed = self.guided_map
        live = bool(managed and managed.running())
        started = getattr(managed, 'started_at', 0) if live else 0
        now = time.time()
        def sensor(topic, attr, max_age):
            count = b.pub_count(topic) if ros and mapping and hasattr(b, 'pub_count') else -1
            stamp = getattr(b, attr, 0) or 0
            return dict(count=count, ok=bool(count == 1 and stamp and stamp >= started
                                             and 0 <= time.time() - stamp <= max_age))
        scan = sensor('/scan', '_scan_time', 1.0)
        imu = sensor('/IMU_data', '_imu_t', 1.0)
        # GMapping can hold the last map while the car is stationary.
        field = sensor('/map', '_map_time', float('inf'))
        driver = bool(mapping and ros and hasattr(b, 'subscribers') and b.subscribers() == 1)
        ready = bool(len(mapping) == 1 and not self.map_phase and not self.transition
                     and self.mode == 'idle' and not w.RACE['mode'] and not self._auto()
                     and online and not (replay and replay.running()) and driver
                     and scan['ok'] and imu['ok'] and field['ok'] and (not managed or live))
        car = w.PROCESSES.get('car')
        return dict(phase=self.map_phase, ros=ros, online=online, driver=driver,
                    own_car=bool(car and car.running()), ready=ready, scan=scan, imu=imu,
                    field=field, exited=bool(managed and not live),
                    elapsed=int(max(0, now-started)) if started else 0)

    def start_map(self, process, guided):
        with self.lock:
            ok, msg = self.launch(process.start)
            if ok:
                self.guided_map = process if guided else None
            return ok, msg

    def _sequence(self, owner, seq):
        if not seq:
            return
        seq = int(seq)
        if seq <= self.sequences.get(owner, 0):
            raise ValueError('已忽略过期的遥控请求')
        if len(self.sequences) >= 512 and owner not in self.sequences:
            self.sequences.pop(next(iter(self.sequences)))
        self.sequences[owner] = seq

    def command(self, owner, seq, seconds, apply, preview=False):
        with self.lock:
            self._expire()
            if self.power_token:
                raise ValueError('正在准备关机或重启，遥控已锁定')
            self._sequence(owner, seq)
            self._release_completed_stop()
            if self.mode in ('stopped', 'finished'):
                raise ValueError('请先确认实车已停并复位')
            if self.stopping:
                raise ValueError('正在执行急停')
            replay = self.web.REPLAY
            if not replay or not getattr(replay, 'running', lambda: False)():
                return self._drive(owner, seconds, apply, preview)
            if preview:
                raise ValueError('请先停止回放')
            self.transition = True
        # Do not block emergency stop or key-up on a daemon round trip.
        try:
            taken = replay.abort('手动接管', takeover=True)
            with self.lock:
                if taken is False:
                    return self._drive(owner, seconds, apply, preview)
                return self._drive(owner, seconds, apply, preview)
        finally:
            with self.lock:
                self.transition = False

    def _drive(self, owner, seconds, apply, preview):
        # A concurrent stop can win while aborting a replay outside the lock.
        if self.mode != 'idle' or self.stopping:
            raise ValueError('车辆忙碌或已停车，请检查状态')
        if self.power_token:
            raise ValueError('正在准备关机或重启，遥控已锁定')
        result = apply()  # a failed validation must never acquire a lease
        self.owner, self.preview = owner, preview
        timeout = max(seconds, .9, self.web.CONFIG.get('cmd_timeout', .6),
                      self.web.CONFIG.get('remote_cmd_timeout', .85))
        self.until = max(time.monotonic() + timeout, getattr(self.bridge, '_jog_until', 0)) + .35
        return result

    def end_preview(self, owner):
        with self.lock:
            if self.preview and self.owner == owner:
                self.owner = ''
                self.preview = False
            if hasattr(self.bridge, 'stop_steer_preview'):
                self.bridge.stop_steer_preview()

    def release(self, owner, seq):
        with self.lock:
            self._sequence(owner, seq)
            if self.mode != 'idle':
                return
            if seq and owner != self.owner and (self.owner or self.transition or self._auto() or
                                                (self.web.REPLAY and self.web.REPLAY.running())):
                return False  # delayed key-up from a previous controller
            self.owner = ''
            if self.bridge:
                self.bridge.stop_command()
            return True

    def launch(self, fn, *args, **kwargs):
        """Recheck after slow preflight and serialize local starts with stop()."""
        with self.lock:
            if self.mode != 'idle':
                raise ValueError('已取消启动，车辆已锁定')
            return fn(*args, **kwargs)

    def replay_launch(self, fn, *args, **kwargs):
        if not getattr(self.web.REPLAY, 'is_daemon', False):
            return self.launch(fn, *args, **kwargs)
        # replayd checks the persistent latch before start/resume and every publish.
        with self.lock:
            if self.mode != 'idle':
                raise ValueError('已取消回放，车辆已锁定')
            self._check_replay_online()
        return fn(*args, **kwargs)

    def _check_replay_online(self):
        return

    @contextmanager
    def request(self, path, q):
        # Never hold the mode lock across map_saver, network calls or child waits.
        mapping_change = path == '/api/map/slam' or (path.startswith(('/api/start/', '/api/stop/'))
                                                     and path.rsplit('/', 1)[1] in MAPPING)
        switching = mapping_change or path in STARTS or path.startswith('/api/start/') or path in (
            '/api/fix_sensor', '/api/cleanup', '/api/map/activate')
        check_chassis = False
        guided = path == '/api/map/slam' and q.get('guided') == '1'
        with self.lock:
            self._expire()
            if 'instance' in q and q['instance'] != self.instance:
                raise ValueError('车端已切换或重启，请刷新状态')
            saving = self.mode == 'saving' and q.get('hold') == self.hold and not self.pending and (
                path == '/api/map/save' or (path == '/api/map/slam' and q.get('on') == '0'))
            save_record = (path == '/api/record/stop' and self.power_token and
                           q.get('token') == self.power_token and not self.power_committed and
                           not self.stopping and not self.pending)
            if self.power_token and not save_record:
                raise ValueError('正在准备关机或重启，操作已锁定')
            self._release_completed_stop()
            if self.mode != 'idle' and not saving and not save_record:
                raise ValueError('车辆忙碌中：' + (self.message or self.mode))
            if switching:
                if self.transition or self.owner:
                    raise ValueError('请先松开遥控并等待当前切换结束')
                if path in STARTS and self.mapping():
                    raise ValueError('手动建图期间不能启动自动任务')
                if path in STARTS:
                    self._check_replay_online()
                    if self._goal() or self.web.RACE['running'] or self.web._busy(self.web.FOLLOW):
                        raise ValueError('请先停止当前自动任务')
                    if path != '/api/replay/resume' and self.web.REPLAY and self.web.REPLAY.running():
                        raise ValueError('请先停止回放')
                    if any(self.web.action_live(k) for k in AUTO[2:]) or self.web.proc_running('task1_ros.py'):
                        raise ValueError('已有运动程序在运行')
                if (path == '/api/map/slam' and q.get('on', '1') not in ('0','off','false') or
                        path in tuple('/api/start/' + k for k in MAPPING)):
                    self._check_replay_online()
                    if self._auto() or self.web.RACE['mode'] or (self.web.REPLAY and self.web.REPLAY.running()):
                        raise ValueError('请先停止自动任务和回放')
                    check_chassis = not self.mapping()
                    if guided:
                        if q.get('instance') != self.instance:
                            raise ValueError('请重新连接当前车辆')
                        if q.get('engine') not in MAPPING or q['engine'] not in self.web.PROCESSES:
                            raise ValueError('当前车辆缺少所选建图程序')
                        if not self.bridge or not self.bridge.available:
                            raise ValueError('车端 ROS 未连接，请检查网页服务')
                        if not check_chassis:
                            raise ValueError('已有建图任务，请查看当前进度')
                        if self.web.REC and self.web.REC.running:
                            raise ValueError('请先结束录制')
                        for key in ('loc', 'mapstatic'):
                            p = self.web.PROCESSES.get(key)
                            if p and p.external_running():
                                raise ValueError('请在原启动处停止外部定位或静态地图')
                        self.map_phase = 'handoff'
                if path.startswith('/api/start/'):
                    why = self.web.action_conflict(path.rsplit('/', 1)[1])
                    if why:
                        raise ValueError(why)
                self.transition = True
            self.pending += 1
        try:
            if check_chassis:
                self._mapping_preflight(guided)
            yield
        finally:
            with self.lock:
                self.pending -= 1
                if switching:
                    self.transition = False
                    if mapping_change:
                        self.map_phase = ''
                        if path.startswith('/api/stop/') or q.get('on') in ('0','off','false'):
                            if not self.mapping():
                                self.guided_map = None
                        elif path.startswith('/api/start/') and self.mapping():
                            self.guided_map = None
                        self.mapping_session = uuid.uuid4().hex
                    if self.mode == 'stopped':
                        self.stop(self.message)  # catch a daemon start already in flight

    def _mapping_preflight(self, guided=False):
        # Reserve the transition, but leave the lock free for emergency stop.
        w = self.web
        car = w.PROCESSES.get('car')
        handoff = guided and car and car.running()
        if handoff:
            with self.lock:
                if self.mode != 'idle':
                    raise ValueError('已取消建图')
                self.bridge.quiet()
            # Only stop this server's own car.sh. Never sweep external processes.
            car.stop()
            if car.running():
                raise ValueError('普通底盘未退出，请在「程序与日志」检查底盘')
        deadline = time.monotonic() + 2.5
        signalled = False
        while True:
            snap = w.proc_snapshot(ttl=0)
            with self.lock:
                if self.mode != 'idle':
                    raise ValueError('车辆已锁定，已取消建图')
                try:
                    self._check_drivers(snap)
                except ValueError:
                    if not handoff or time.monotonic() >= deadline:
                        raise
                    # A launcher can exit slightly before its children.
                    pass
                else:
                    handoff = False
                if not signalled:
                    signalled = w.release_standalone_imu()
                proc = w.SENSOR_PROCS.get('imu')
                active = proc is not None and proc.poll() is None
                pids = [pid for pid, cmd in snap if 'publisher_imu_node' in cmd]
                if not active and not pids and not handoff:
                    self._check_replay_online()
                    if self._auto() or w.RACE['mode'] or (w.REPLAY and w.REPLAY.running()):
                        raise ValueError('请先停止自动任务和回放')
                    if guided:
                        self.map_phase = 'launch'
                    return
                if time.monotonic() >= deadline:
                    raise ValueError(self._imu_busy(pids or [proc.pid]))
            time.sleep(.2)

    @staticmethod
    def _imu_busy(pids):
        ids = '、'.join(str(pid) for pid in pids[:5])
        return (f'IMU 仍被占用（PID {ids}）。请在「程序与日志」停止单独启动的底盘，'
                '或在原终端停止 IMU。若无任务，请到「设置 · 状态 → 进程」核对残留进程。')

    def _check_drivers(self, snap):
        w = self.web
        for name in ('racecar_driver_node', 'lslidar_driver_node', 'Run_car.launch.py'):
            if w.proc_running(name, snap):
                raise ValueError('请在「程序与日志」先停止普通底盘，建图和比赛自带底盘：' + name)

    def _check_chassis(self, snap):
        self._check_drivers(snap)
        if self.web.release_standalone_imu():
            raise ValueError('正在释放控制台单独启动的 IMU，请稍后重试')
        pids = [pid for pid, cmd in snap if 'publisher_imu_node' in cmd]
        if pids:
            raise ValueError(self._imu_busy(pids))

    def _check_clear(self, preparing=False):
        w = self.web
        snap = w.proc_snapshot(ttl=0)
        if self.task.alive() or self.stopping or self.pending or self.task.processes:
            raise ValueError('还有操作或进程未结束，请稍后重试')
        self._check_replay_online()
        if self._auto() or (w.REPLAY and w.REPLAY.running()) or w.proc_running('competition.launch.py', snap):
            raise ValueError('请先停止其他自动任务、回放或残留比赛进程')
        if preparing:
            if not self.bridge or not self.bridge.available:
                raise ValueError('ROS 不可用')
            if w.REC and w.REC.running:
                raise ValueError('请先结束录制')
            if w.RACE['mode'] or w.slam_running_keys() or any(w.action_live(k) for k in ('car', 'traffic', 'crosswalk', 'loc', 'viz_rosbridge')):
                raise ValueError('请先停止建图、普通底盘、定位和视觉程序')
            self._check_chassis(snap)
            if w.proc_running('yolo_traffic_light_node.py', snap):
                raise ValueError('请先停止其他比赛视觉节点')
            if any(self.bridge.pub_count(t) != 0 for t in ('/scan', '/IMU_data', '/task1/light_frame')):
                raise ValueError('传感器仍在发布或 ROS 状态未知，请稍后重试')

    def _power(self, name, q):
        # The Web service only manages the stop lock. Only the SSH process can
        # ask systemd to power off, after checking this same instance locally.
        if name == 'power_hold':
            if self.power_token or self.pending or self.transition:
                raise ValueError('已有操作正在执行，请稍后重试')
            if self.mode == 'saving' or self.mapping():
                raise ValueError('请先完成存图并结束建图')
            self.power_token = uuid.uuid4().hex
            self.power_until = time.monotonic() + 120
            self.power_committed = False
            self.power_error = ''
            self.stop('准备关机或重启，已请求停车，请现场确认')
            return {'token': self.power_token, 'recording': bool(self.web.REC and self.web.REC.running)}
        if not self.power_token or q.get('token') != self.power_token or self.power_committed:
            raise ValueError('停车锁已失效或已提交')
        if name == 'power_cancel':
            self.power_token = ''
            return
        if name not in ('power_ready', 'power_commit') or self.mode != 'stopped':
            raise ValueError('未处于停车状态')
        self._check_clear()
        w = self.web
        if self.power_error:
            raise ValueError(self.power_error)
        if self.mapping() or w.RUNNER.running() or self.transition or not self.latch.is_file():
            raise ValueError('建图、命令或切换未结束，或停车锁写入失败')
        if not self.bridge or not self.bridge.available or self.bridge.stop_cmd(times=2) != 2:
            raise ValueError('无法确认 ROS 零速指令已发出，请检查底盘和硬件急停')
        if w.REC and (w.REC.running or w.REC.need_autosave()):
            raise ValueError('录制尚未保存，请先结束录制')
        if time.monotonic() >= self.power_until:
            raise ValueError('停车锁已过期')
        if name == 'power_commit':
            self.power_committed = True
            self.power_until = time.monotonic() + 120
        return {'power_ready': True, 'committed': self.power_committed}

    def action(self, name, q, owner):
        if name == 'stop':
            self.stop('已请求停车，实际停车未确认；请检查车辆并在必要时使用硬件急停')
            return
        with self.lock:
            self._expire()
            if q.get('instance') != self.instance:
                raise ValueError('车端已切换或重启，请刷新状态')
            if name.startswith('power_'):
                return self._power(name, q)
            if self.power_token:
                raise ValueError('正在准备关机或重启，操作已锁定')
            if name == 'pin_run':
                if self.task.alive() or q.get('keep') not in ('0', '1'):
                    raise ValueError('请在任务结束后设置记录保护')
                self.task.runs.pin(q.get('name'), q['keep'] == '1')
                return
            if name == 'reset':
                if self.mode not in ('stopped', 'finished') or q.get('stationary') != '1':
                    raise ValueError('请先确认实车已停')
                self._check_clear()
                self.latch.unlink(missing_ok=True)
                self.mode, self.message = 'idle', ''
                self.task.latest = {}
                self.task.run_id = self.task.speed = ''
                return
            if name == 'start':
                if self.mode != 'ready' or q.get('confirm') != '1':
                    raise ValueError('未就绪或已发车')
                self.task.start(owner, q.get('run_id'))
                return
            if name == 'release_map' and self.mode == 'saving':
                if self.pending or q.get('hold') != self.hold:
                    raise ValueError('仍在存图')
                self.mode, self.message = 'idle', ''
                return
            if self.mode != 'idle' or self.owner or self.pending:
                raise ValueError('请先停车并结束当前操作')
            if name == 'hold_map':
                self._check_replay_online()
                if q.get('session') and q['session'] != self.mapping_session:
                    raise ValueError('建图已重新启动，请在标注页单独拉取旧图')
                if len(self.mapping()) != 1 or self._auto() or not self.bridge or not self.bridge.available:
                    raise ValueError('需有且仅有一个手动建图程序运行')
                if self.web.REPLAY and self.web.REPLAY.running():
                    raise ValueError('请先停止回放')
                self.bridge.quiet()
                self.mode, self.message = 'saving', '保存地图中，遥控已锁定'
                self.hold_until = time.monotonic() + 180
                self.hold = uuid.uuid4().hex
                return {'hold': self.hold, 'session': self.mapping_session}
            self._check_clear(preparing=name == 'prepare')
            versions = self.store.versions()
            if name in ('activate', 'rollback'):
                if self.mapping():
                    raise ValueError('请先结束建图')
                if name == 'activate' and q.get('current', versions['current']) != versions['current']:
                    raise ValueError('上传期间方案已变化，请重新核对后部署')
                if name == 'rollback' and q.get('version', versions['previous']) != versions['previous']:
                    raise ValueError('上一版已变化，请重新核对')
                self.store.activate(versions['previous'] if name == 'rollback' else q.get('version', ''))
            elif name == 'prepare':
                speed = q.get('speed')
                if speed not in ('safe', 'fast') or q.get('version') != versions['current']:
                    raise ValueError('方案发生变化，请重新选择')
                folder, field = self.store.verify(versions['current'])
                self.latch.write_text('prepare', encoding='ascii')
                self.mode, self.message = 'preparing', '等待独立底盘、IMU、雷达、视觉及起点定位'
                self.task.prepare(owner, folder, field, speed, q)
            else:
                raise ValueError('未知操作')

    def zero(self):
        b = self.bridge
        if b and b.available:
            for send in (lambda: b.competition_stop.publish(b.Twist()), lambda: b.quiet(), lambda: b.stop_cmd(times=1)):
                try:
                    send()
                except Exception as exc:
                    print('[vehicle] 停车输出未确认:', exc, flush=True)

    def stop(self, reason):
        with self.lock:
            self.mode, self.message, self.owner = 'stopped', reason, ''
            self.task.cancel.set()
            self.task.disconnect()
            self.web.RACE['stop'] = True
            try:
                self.latch.write_text('stop', encoding='ascii')
            except OSError as exc:
                self.message += f'；锁定状态写入失败：{exc}'
                if self.power_token:
                    self.power_error = '停车锁写入失败'
            if not self.stopping:
                self.stopping = True
                threading.Thread(target=self._stop_sources, daemon=True).start()

    def _stop_sources(self):
        w = self.web
        def attempt(fn):
            try:
                fn()
            except Exception as exc:
                with self.lock:
                    self.message += '；停止未确认：' + str(exc)
                    if self.power_token:
                        self.power_error = '停止未确认：' + str(exc)
        try:
            self.zero()
            if self.bridge and hasattr(self.bridge, 'cancel_nav_goal'):
                attempt(self.bridge.cancel_nav_goal)
            if w.REPLAY:
                attempt(lambda: w.REPLAY.stop('统一停车'))
            if w.FOLLOW and w._busy(w.FOLLOW):
                attempt(w.FOLLOW.stop if w.FOLLOW.running() else w.FOLLOW.stop_external)
            for key in AUTO:
                if w.action_live(key):
                    attempt(lambda: w.stop_action(key))
            for _ in range(5):
                self.zero()
        finally:
            with self.lock:
                self.stopping = False
