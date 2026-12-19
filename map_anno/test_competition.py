"""Offline two-console tests. No vehicle, shell commands or ROS required."""
import io
import json
import os
from http.server import ThreadingHTTPServer
from pathlib import Path
import shlex
import shutil
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import urllib.error
import urllib.request
import zipfile
from urllib.parse import urlsplit

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'car'))
import racecar_web as web
import car_ssh
import task1_live as live
from competition_client import CarClient, checksums
from task1_ros import competition_graph_error, sensor_error, start_pose_ok, start_requested
from test_web_maps_api import FakeProc, write_map
from test_web_api import FakeBridge


def request(url, data=None, client='pc', seq=None):
    headers = {'X-Drive-Client': client, 'Content-Type': 'application/json'}
    if seq is not None:
        headers['X-Drive-Seq'] = str(seq)
    if isinstance(data, dict):
        data = json.dumps(data).encode()
    try:
        with urllib.request.urlopen(urllib.request.Request(url, data, headers), timeout=30) as resp:
            return json.load(resp)
    except urllib.error.HTTPError as exc:
        with exc:
            return json.load(exc)


def server(test, handler):
    http = ThreadingHTTPServer(('127.0.0.1', 0), handler)
    test.addCleanup(http.server_close)
    test.addCleanup(http.shutdown)
    threading.Thread(target=http.serve_forever, daemon=True).start()
    return 'http://127.0.0.1:%s' % http.server_port


class CompetitionTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.ws = Path(temp.name)
        self.maps = self.ws / 'src/racecar/map'
        self.maps.mkdir(parents=True)
        self.pc = self.ws / 'pc'
        self.pc.mkdir()
        self.slam = FakeProc('gmapping')
        self.bridge = FakeBridge()
        self.bridge._map_time = time.time()
        self.bridge.pub_count = lambda t: int(t == '/map' and self.slam.running())
        self.bridge.quiet = self.bridge.stop_command
        self.bridge.competition_stop, self.bridge.Twist, self.bridge.stop_cmd = Mock(), Mock(), Mock()
        self.cam = Mock(paused=False, device=23)
        self.cam.pause.side_effect = lambda: setattr(self.cam, 'paused', True) or True
        self.cam.resume.side_effect = lambda: setattr(self.cam, 'paused', False)
        self.addCleanup(patch.stopall)
        config = patch.dict(web.CONFIG, workspace=str(self.ws), ui_file=str(HERE.parent/'car/racecar_ui.html'),
                            started_at=time.time(), http_port=8088, ssh_port=22)
        config.start()
        self.addCleanup(config.stop)
        patch.object(web, 'PROCESSES', {'gmapping': self.slam}).start()
        patch.object(web, 'RACE', dict(web.RACE, mode=False, running=False)).start()
        patch.object(web, 'proc_snapshot', return_value=()).start()
        patch.object(web, 'remote_allowed', return_value=True).start()
        handler = web.make_handler(self.cam, self.bridge)
        self.vm = handler.manager
        self.car = server(self, handler)
        self.id = self.vm.instance
        self.log = []

        def fake_exec(cfg, cmd, timeout):
            if cmd.startswith('mkdir '):
                Path(shlex.split(cmd)[-1]).mkdir(parents=True)
                return 0, ''
            parts = shlex.split(cmd)
            self.assertEqual(parts[0], 'curl')
            parsed = urlsplit(parts[-1])
            self.log.append(parsed.path)
            res = request(self.car + parsed.path + '?' + parsed.query, b'' if 'POST' in parts else None)
            return 0, json.dumps(res)

        def upload(cfg, files, dest, timeout):
            for path in files:
                shutil.copy(path, dest)
            return 0, ''

        def save(name):
            write_map(str(self.maps), name)
            return {'ok': True, 'map': web.read_map_info(name)}

        self.save = patch.object(web, 'save_map_as', side_effect=save).start()
        patch.object(car_ssh, 'load_car_cfg', return_value=({'remote_ws': str(self.ws)}, None)).start()
        patch.object(car_ssh, 'car_exec', side_effect=fake_exec).start()
        patch.object(car_ssh, 'car_upload', side_effect=upload).start()
        patch.object(car_ssh, 'car_download', side_effect=lambda cfg, src, dest, timeout: (0, shutil.copy(src, dest))).start()

    def post(self, path, client='pc', seq=None):
        return request(self.car + '/api/' + path, b'', client, seq)

    def action(self, action, client='pc', **args):
        return self.post('vehicle/' + action + '?instance=' + self.id + ''.join('&%s=%s'%kv for kv in args.items()), client)

    def test_two_drivers_and_reordered_requests(self):
        self.assertTrue(self.post('map/slam?on=1')['ok'])
        move = 'teleop?lin=1553&ang=90'
        self.assertTrue(self.post(move, 'phone', 1)['ok'])
        self.assertFalse(self.post(move, 'pc', 1)['ok'])
        self.assertFalse(self.action('hold_map')['ok'])
        self.assertTrue(self.post('teleop/stop', 'phone', 3)['ok'])
        self.assertFalse(self.post(move, 'phone', 2)['ok'])
        self.assertTrue(self.post(move, 'pc', 2)['ok'])
        self.post('teleop/stop', 'phone', 4)
        self.assertEqual(self.bridge._lin, 1553)
        self.vm.until = 0
        self.assertEqual(self.vm.snapshot()['mode'], 'mapping')
        self.assertFalse(self.post('replay/start')['ok'])
        self.assertFalse(self.post('race/start')['ok'])
        self.assertFalse(self.post('nav/goal')['ok'])

    def test_save_retry_keeps_slam_and_uses_exact_files(self):
        self.slam.start()
        write_map(str(self.ws), 'lap', w=20)
        with self.assertRaises(ValueError):
            CarClient('wrong-car')
        car = CarClient(self.id)
        with patch.object(car_ssh, 'car_download', return_value=(1, 'offline')):
            res = car.finish_map('lap', self.pc)
        self.assertFalse(res['ok'])
        self.assertTrue(self.slam.running())
        self.assertEqual(self.vm.snapshot()['mode'], 'mapping')
        second = car.finish_map('lap', self.pc, res['retry'])
        self.assertTrue(second['ok'], second)
        self.assertEqual(self.log.count('/api/map/save'), 1)
        self.assertEqual(self.log[-2:], ['/api/map/slam', '/api/vehicle/release_map'])
        self.assertFalse(self.slam.running())
        self.assertEqual(Path(second['field_yaml']).with_suffix('.pgm').read_bytes(), (self.maps/'lap.pgm').read_bytes())

    def test_save_lock_prevents_motion_and_discard(self):
        self.slam.start()
        token = self.action('hold_map')['hold']
        for path in ['map/slam?on=0', 'start/car', 'teleop?lin=1553', 'jog', 'replay/start']:
            self.assertFalse(self.post(path)['ok'], path)
        self.assertTrue(self.action('release_map', hold=token)['ok'])
        self.assertTrue(self.slam.running())

    def test_slam_alias_and_stale_retry(self):
        alias = FakeProc('gmapping_rviz')
        alias.external_running = self.slam.running
        web.PROCESSES['gmapping_rviz'] = alias
        self.assertFalse(self.post('map/slam?on=1&instance=previous')['ok'])
        self.slam.start()
        self.assertEqual(self.vm.snapshot()['mapping'], ['gmapping'])
        car = CarClient(self.id)
        with patch.object(car_ssh, 'car_download', return_value=(1, 'offline')):
            retry = car.finish_map('lap', self.pc)['retry']
        self.assertTrue(self.post('map/slam?on=0')['ok'])
        self.assertTrue(self.post('map/slam?on=1')['ok'])
        with self.assertRaisesRegex(ValueError, '重新启动'):
            car.finish_map('lap', self.pc, retry)
        self.assertTrue(self.slam.running())
        self.assertEqual(alias.stopped, 0)

    def test_release_error_preserves_download_result(self):
        self.slam.start()
        car = CarClient(self.id)
        original = car.request
        def no_ack(path, **params):
            response = original(path, **params)
            if path.endswith('/release_map'):
                raise RuntimeError('lost response')
            return response
        car.request = no_ack
        with patch.object(car_ssh, 'car_download', return_value=(1, 'offline')):
            failed = car.finish_map('lap', self.pc)
        self.assertIn('重试下载', failed['error'])
        self.assertIn('lost response', failed['error'])
        result = car.finish_map('lap', self.pc, failed['retry'])
        self.assertFalse(result['ok'])
        self.assertTrue(Path(result['field_yaml']).is_file())
        self.assertIn('未确认释放', result['error'])
        self.assertFalse(self.slam.running())

    def test_stop_during_slow_preflight(self):
        entered, resume = threading.Event(), threading.Event()
        def check(key):
            entered.set()
            resume.wait(3)
        result = {}
        with patch.object(web, 'action_conflict', side_effect=check):
            thread = threading.Thread(target=lambda: result.update(self.post('map/slam?on=1')))
            thread.start()
            self.assertTrue(entered.wait(2))
            self.assertTrue(self.action('stop')['ok'])
            self.assertFalse(self.action('reset', stationary=1)['ok'])
            resume.set()
            thread.join(3)
        self.assertFalse(result['ok'])
        self.assertEqual(self.slam.started, 0)
        self.assertEqual(self.vm.mode, 'stopped')

    def test_replay_unavailable_and_stale_release(self):
        replay = Mock(is_daemon=True, online=False)
        replay.running.return_value = False
        with patch.object(web, 'REPLAY', replay):
            for path in ('map/slam?on=1', 'teleop?lin=1553', 'nav/goal'):
                self.assertFalse(self.post(path)['ok'])
            self.assertIn('replayd', self.action('prepare')['msg'])
            replay.online = True
            replay.running.return_value = True
            self.assertTrue(self.post('teleop/stop', 'phone', 7)['ignored'])
            self.assertFalse(self.post('teleop?lin=1553', 'phone', 6)['ok'])
            replay.abort.assert_not_called()
            replay.abort.return_value = False
            self.assertFalse(self.post('teleop?lin=1553', 'phone', 8)['ok'])
            self.assertEqual(self.bridge._lin, 1500)

    def guided(self):
        return self.post('map/slam?on=1&guided=1&engine=gmapping&instance=' + self.id)

    def test_guided_handoff_and_sensor_gate(self):
        car = FakeProc('car')
        car.start()
        with patch.dict(web.PROCESSES, car=car):
            self.assertTrue(self.guided()['ok'])
            self.assertEqual(car.stopped, 1)
            self.assertFalse(self.guided()['ok'])
            self.assertEqual(self.slam.started, 1)
            self.assertFalse(self.post('teleop?lin=1553', 'phone', 1)['ok'])
            self.bridge._scan_time = self.bridge._imu_t = time.time()
            self.bridge.pub_count = lambda t: 2 if t == '/scan' else 1
            self.assertFalse(self.vm.snapshot()['setup']['ready'])
            self.bridge.pub_count = lambda t: 1
            self.assertTrue(self.vm.snapshot()['setup']['ready'])
            self.assertTrue(self.post('teleop?lin=1553', 'phone', 2)['ok'])
            self.bridge._imu_t -= 2
            self.assertFalse(self.post('teleop?lin=1553', 'phone', 3)['ok'])
            self.assertTrue(self.post('teleop/stop', 'phone', 4)['ok'])
            self.assertTrue(self.post('map/slam?on=0')['ok'])
            self.assertIsNone(self.vm.guided_map)

    def test_stop_during_chassis_handoff(self):
        car = FakeProc('car')
        car.start()
        stop = car.stop
        def interrupt():
            self.action('stop')
            return stop()
        with patch.dict(web.PROCESSES, car=car), patch.object(car, 'stop', side_effect=interrupt):
            self.assertFalse(self.guided()['ok'])
            self.assertFalse(self.slam.running())
            self.assertFalse(self.vm.map_phase)

    def test_single_click_waits_for_imu_and_its_child(self):
        imu = Mock(pid=123)
        imu.poll.return_value = None
        child = ((124, '/opt/imu_get/publisher_imu_node'),)
        snapshots = iter([child, child, ()])
        def scan(ttl=1.5):
            return next(snapshots, ()) if ttl == 0 else ()
        with patch.dict(web.SENSOR_PROCS, imu=imu), patch.object(web, 'proc_snapshot', side_effect=scan), \
                patch.object(os, 'killpg', create=True) as signal_group:
            signal_group.side_effect = lambda *_: setattr(imu.poll, 'return_value', 0)
            self.assertTrue(self.post('map/slam?on=1')['ok'])
            signal_group.assert_called_once()
            self.assertTrue(self.slam.running())
            self.assertIsNone(next(snapshots, None))

    def test_external_imu_is_identified_and_never_signalled(self):
        with patch.object(web, 'proc_snapshot', return_value=((456, '/opt/imu_get/publisher_imu_node'),)), \
                patch.object(os, 'killpg', create=True) as signal_group:
            result = self.post('map/slam?on=1')
            self.assertFalse(result['ok'])
            self.assertIn('456', result['msg'])
            self.assertFalse(self.slam.running())
            signal_group.assert_not_called()

    def test_stop_cancels_imu_wait(self):
        imu = Mock(pid=123)
        imu.poll.return_value = None
        sent = threading.Event()
        with patch.dict(web.SENSOR_PROCS, imu=imu), patch.object(os, 'killpg', create=True, side_effect=lambda *_: sent.set()):
            result = {}
            thread = threading.Thread(target=lambda: result.update(self.post('map/slam?on=1')))
            thread.start()
            self.assertTrue(sent.wait(2))
            self.assertTrue(self.action('stop')['ok'])
            imu.poll.return_value = 0
            thread.join(3)
            self.assertFalse(result['ok'])
            self.assertFalse(self.slam.running())
            self.assertFalse(self.vm.transition)

    def test_old_imu_must_exit_before_start(self):
        imu = Mock(pid=123)
        imu.poll.return_value = None
        with patch.dict(web.SENSOR_PROCS, imu=imu), patch.object(os, 'killpg', create=True) as signal_group:
            self.assertFalse(self.post('map/slam?on=1')['ok'])
            signal_group.assert_called_once()
            self.assertFalse(self.slam.running())
            imu.poll.return_value = 0
            self.assertTrue(self.post('map/slam?on=1')['ok'])

    def deploy(self):
        write_map(str(self.pc), 'field')
        field = self.pc / 'field.yaml'
        import hashlib
        digests = {ext + '_sha256': hashlib.sha256(field.with_suffix('.'+ext).read_bytes()).hexdigest()
                   for ext in ('pgm','yaml')}
        for speed in ('safe','fast'):
            (self.pc / f'plan_{speed}.json').write_text(json.dumps(digests))
        return CarClient(self.id).deploy(field, self.pc, checksums(field, self.pc))['version']

    def test_version_rollback_and_tamper(self):
        one = self.deploy()
        with patch.object(car_ssh, 'car_upload', return_value=(1, 'interrupted')):
            with self.assertRaises(RuntimeError):
                self.deploy()
        self.assertEqual(self.vm.store.versions()['current'], one)
        two = self.deploy()
        self.assertFalse(self.action('rollback', version=two)['ok'])
        self.assertFalse(self.action('activate', version=one, current=one)['ok'])
        self.assertEqual(self.vm.store.versions()['current'], two)
        self.assertEqual(self.action('rollback')['versions'], dict(current=one, previous=two))
        folder, _ = self.vm.store.verify(two)
        (folder/'field.yaml').write_text('changed')
        self.assertFalse(self.action('rollback')['ok'])
        (folder/'manifest.json').write_text('[]')
        self.assertFalse(self.action('rollback')['ok'])
        self.assertEqual(self.vm.store.versions()['current'], one)

    def test_real_supervisor_fake_children(self):
        version = self.deploy()
        task = self.vm.task
        launched = threading.Event()
        ready = threading.Event()
        stream = io.BytesIO()
        def spawn(name, argv, log):
            task.processes[name] = Mock(stdin=stream, poll=lambda: None)
            if name == 'camera':
                self.assertIn('camera_index:=23', argv)
            if name == 'task':
                self.assertIn('--managed', argv)
                self.bridge.competition_status = time.monotonic(), dict(run_id=task.run_id, phase='PREPARE', ready=True)
                launched.set()
        with patch.object(task, '_spawn', side_effect=spawn), patch.object(task, '_terminate'), \
             patch.object(self.cam, 'paused', False):
            self.assertTrue(self.action('prepare', speed='safe', version=version)['ok'])
            self.assertTrue(launched.wait(2))
            self.assertTrue(self.cam.paused)
            self.assertFalse(self.action('prepare', speed='safe', version=version)['ok'])
            deadline = time.monotonic()+2
            while time.monotonic() < deadline and self.vm.snapshot()['mode'] != 'ready':
                ready.wait(.01)
            self.assertEqual(self.vm.mode, 'ready')
            self.assertFalse(self.action('start', client='phone', run_id=task.run_id, confirm=1)['ok'])
            self.assertFalse(self.action('start', run_id='previous', confirm=1)['ok'])
            self.assertEqual(stream.getvalue(), b'')
            self.assertTrue(self.action('start', run_id=task.run_id, confirm=1)['ok'])
            self.assertFalse(self.action('start', run_id=task.run_id, confirm=1)['ok'])
            self.assertEqual(stream.getvalue(), b'G')
            for path in ('teleop?lin=1553', 'map/slam', 'camera?on=1', 'race/mode?on=0', 'start/car', 'jog', 'follow/start'):
                self.assertFalse(self.post(path)['ok'], path)
            self.assertTrue(self.action('stop', client='phone')['ok'])
            task.worker.join(2)
            self.assertFalse(task.alive())
            item, = request(self.car + '/api/vehicle/runs')['items']
            self.assertEqual(item['result'], 'stopped')
            self.assertTrue(item['partial'])  # no actual child writers
            self.assertTrue(self.action('pin_run', name=item['name'], keep=1)['ok'])
            with urllib.request.urlopen(self.car + '/api/vehicle/run.zip?name=' + item['name']) as resp:
                with zipfile.ZipFile(io.BytesIO(resp.read())) as archive:
                    self.assertIsNone(archive.testzip())
                    self.assertIn('config/plan_safe.json', archive.namelist())
                    self.assertEqual(json.loads(archive.read('manifest.json'))['run_id'], task.run_id)
                    self.assertIn(task.run_id.encode(), archive.read('task1.log'))
            self.assertFalse(request(self.car + '/api/vehicle/run.zip?name=../')['ok'])
            self.assertTrue(stream.closed)
            task.disconnect()
            self.assertFalse(self.cam.paused)
            self.assertTrue(self.bridge.competition_stop.publish.called)
            self.assertTrue(self.vm.latch.exists())
            self.assertEqual(web.make_handler(None, self.bridge).manager.mode, 'stopped')
            self.assertFalse(self.post('teleop?lin=1553')['ok'])
            self.assertFalse(self.action('reset')['ok'])
            self.assertTrue(self.action('reset', stationary=1)['ok'])
            self.assertFalse(self.vm.latch.exists())

    def test_pause_waits_for_camera_open(self):
        opened, proceed = threading.Event(), threading.Event()
        cap = Mock()
        def delayed_open():
            opened.set()
            proceed.wait(3)
            return cap
        with patch.object(web.CameraStream, '_open', side_effect=delayed_open), patch.dict(sys.modules, cv2=Mock()):
            stream = web.CameraStream(23, 640, 480)
            try:
                self.assertTrue(opened.wait(1))
                self.assertFalse(stream.pause())
                proceed.set()
                self.assertTrue(stream.pause())
                cap.release.assert_called_once()
                cap.read.assert_not_called()
            finally:
                proceed.set()
                stream.stop()

    def test_cancel_and_complete_records(self):
        version = self.deploy()
        task = self.vm.task
        def monitor():
            self.vm.stop('取消准备')
            return False
        with patch.object(task, '_spawn'), patch.object(task, '_monitor', side_effect=monitor):
            self.assertTrue(self.action('prepare', speed='safe', version=version)['ok'])
            task.worker.join(2)
        self.assertEqual(task.runs.listing()['items'][0]['result'], 'cancelled')
        self.assertTrue(self.action('reset', stationary=1)['ok'])
        with patch.object(task, '_spawn'), patch.object(task, '_monitor', return_value=True):
            self.assertTrue(self.action('prepare', speed='fast', version=version)['ok'])
            task.worker.join(2)
        self.assertEqual({i['result'] for i in task.runs.listing()['items']}, {'cancelled', 'finished'})

    def test_child_exit_latches_and_releases_camera(self):
        self.vm.require_stop_reset = True
        version = self.deploy()
        task = self.vm.task
        def spawn(name, argv, log):
            proc = Mock(stdin=io.BytesIO(), returncode=3)
            proc.poll.return_value = 3 if name == 'camera' else None
            task.processes[name] = proc
        with patch.object(task, '_spawn', side_effect=spawn), patch.object(task, '_terminate') as terminate:
            self.assertTrue(self.action('prepare', speed='safe', version=version)['ok'])
            task.worker.join(2)
            self.assertEqual(terminate.call_count, 3)
        self.assertEqual(self.vm.mode, 'stopped')
        self.assertIn('camera', self.vm.message)
        self.assertEqual(task.runs.listing()['items'][0]['result'], 'failed')
        self.assertFalse(self.cam.paused)
        self.assertTrue(self.vm.latch.exists())
        self.assertFalse(self.post('jog')['ok'])

    def test_stale_sensors_and_supervisor_eof(self):
        loc = SimpleNamespace(imu_hist=[(1, 9.95, 0)], initialized=True, last_scan_mono_t=9.9)
        self.assertFalse(sensor_error(loc, 10, 9.9, False))
        self.assertIn('画面', sensor_error(loc, 10, 9.5, False))
        self.assertFalse(sensor_error(loc, 10, 9.5, True))
        self.assertIn('画面', sensor_error(loc, 10, 9.2, True))
        loc.last_scan_mono_t = 9.4
        self.assertIn('雷达', sensor_error(loc, 10, 9.9, True))
        self.assertIn('IMU', sensor_error(loc, 11, 11, True))
        with patch('select.select', side_effect=[([], [], []), ([0], [], []), ([], [], []),
                                                ([0], [], []), ([0], [], []), ([0], [], [])]), \
                patch('os.read', side_effect=[b'G', b'', b'G']):
            self.assertFalse(start_requested(False))
            self.assertTrue(start_requested(False))
            with self.assertRaises(RuntimeError):
                start_requested(True)
            with self.assertRaises(RuntimeError):
                start_requested(False)  # queued G followed immediately by EOF

    def test_graph_and_pose_fail_closed(self):
        node = Mock()
        topics = {'/competition/drive': ['racecar_driver'], '/competition/disabled': ['racecar_driver']}
        node.get_subscriptions_info_by_topic.side_effect = lambda t: [SimpleNamespace(node_name=n) for n in topics.get(t, [])]
        node.get_publishers_info_by_topic.side_effect = lambda t: ([] if t.endswith('disabled') else
            [SimpleNamespace(node_name=n) for n in ['racecar_web', 'task1_race']])
        node.count_publishers.return_value = 1
        self.assertEqual(competition_graph_error(node), '')
        topics['/teleop_cmd_vel'] = ['racecar_driver']
        self.assertTrue(competition_graph_error(node))
        pose = SimpleNamespace(pose_x=.35, pose_y=1., pose_yaw=0., v_forward=0., _last_wz=.01, last_score=.02)
        self.assertTrue(start_pose_ok(pose, [.35, 1, 0]))
        self.assertFalse(start_pose_ok(pose, [.65, 1, 0]))

    def test_no_legacy_launch_route(self):
        pc = server(self, live.console_handler(live.training.FIELD.with_suffix('.yaml'), self.pc))
        self.assertIn('task1', request(pc + '/local/health')['capabilities'])
        self.assertFalse(request(pc + '/api/start_run', {'speed':'fast'})['ok'])
        self.assertFalse(request(pc + '/api/push_car', {})['ok'])
        self.assertTrue(request(pc + '/api/state')['map']['w'])
        self.assertIn('已在其他页面更新', request(pc + '/api/build', {'map_id': 'obsolete'})['error'])

    def test_browser_two_consoles(self):
        from test_task1_live import _make_synthetic_finals_map
        from test_web_joystick import sync_playwright
        if not sync_playwright:
            self.skipTest('需要 Playwright')
        pc = server(self, live.console_handler(self.pc/'missing.yaml', self.pc))
        import local_console
        cars = self.pc/'cars.json'
        cars.write_text(json.dumps([dict(id='offline', host='127.0.0.1', port=urlsplit(self.car).port)]))
        patch.object(local_console, 'CARS_FILE', str(cars)).start()
        def save(name):
            _make_synthetic_finals_map(self.maps/name)
            return {'ok': True, 'map': web.read_map_info(name)}
        self.save.side_effect = save
        task = self.vm.task
        stream = io.BytesIO()
        def spawn(name, argv, log):
            task.processes[name] = Mock(stdin=stream, poll=lambda: None)
        def heartbeat():
            if task.alive() and not task.cancel.is_set():
                data = dict(run_id=task.run_id, phase='PREPARE', ready=True)
                if stream.getvalue():
                    data.update(phase='TRACK', x=.35, y=1., yaw=0, speed=.31, v_target=.55,
                                s=1, total=32, next_event='2', light='GREEN', score=.021, scan_age=.1)
                self.bridge.competition_status = time.monotonic(), data
        def monitor():
            while not task.cancel.wait(.05):
                heartbeat()
        patch.object(task, '_spawn', side_effect=spawn).start()
        patch.object(task, '_terminate').start()
        threading.Thread(target=monitor, daemon=True).start()
        self.addCleanup(task.cancel.set)
        errors = []
        def route(r):
            url = r.request.url
            if not url.startswith((self.car+'/', pc+'/')):
                return r.abort()
            if url.startswith(self.car+'/api/') and not urlsplit(url).path.startswith(
                    ('/api/vehicle', '/api/teleop', '/api/map/slam', '/api/ping')):
                return r.fulfill(json={'ok':True, 'hostname':'offline', 'version':10, 'driver_ready':True},
                                 headers={'Access-Control-Allow-Origin':'*'})
            r.continue_()
        with sync_playwright() as pw:
            opts = {'channel':'msedge'} if sys.platform == 'win32' and not Path(pw.chromium.executable_path).exists() else {}
            browser = pw.chromium.launch(**opts)
            p = browser.new_page(viewport={'width':1366,'height':860})
            phone = browser.new_page(viewport={'width':375,'height':812},has_touch=True)
            for page, base in [(p,pc),(phone,self.car)]:
                page.route('**/*', route)
                page.on('pageerror', lambda e: errors.append(str(e)))
                page.on('dialog', lambda d: d.accept())
                page.set_default_timeout(6500)
                page.goto(base)
                page.wait_for_function('CONN.started')
            phone.evaluate("go('task1')")
            phone.wait_for_selector('#taskBegin:enabled')
            self.assertEqual(phone.locator('#taskCheck li').count(), 6)
            self.assertLess(phone.locator('#taskBegin').bounding_box()['y'], 812)
            p.click('#taskBegin')
            phone.wait_for_function("TASK.state?.mode==='mapping'")
            self.assertFalse(phone.locator('#taskDrive').is_visible())
            def streams(t):
                if self.slam.running():
                    self.bridge._scan_time = self.bridge._imu_t = self.bridge._map_time = time.time()
                    return int(t in ('/map', '/scan', '/IMU_data'))
                return 0
            self.bridge.pub_count = streams
            phone.wait_for_selector('#taskDrive:visible')
            self.assertIn('6/6', phone.locator('#taskProgress').inner_text())
            self.assertTrue(phone.evaluate('document.documentElement.scrollWidth<=innerWidth'))
            phone.emulate_media(reduced_motion='reduce')
            phone.evaluate("document.querySelector('#theme').click()")
            phone.set_viewport_size({'width':812, 'height':375})
            self.assertTrue(phone.evaluate('document.documentElement.scrollWidth<=innerWidth'))
            self.assertGreaterEqual(phone.locator('#taskDock .danger').bounding_box()['height'], 44)
            phone.set_viewport_size({'width':375, 'height':812})
            with phone.expect_response('**/api/teleop?*') as move, phone.expect_response('**/api/teleop/stop'):
                phone.locator('#taskPad [data-c=fwd]').tap()
            self.assertTrue(move.value.ok)
            self.assertIn('x-drive-client', move.value.request.headers)
            p.wait_for_function("TASK.state?.mode==='mapping'&&!TASK.state.owner")
            p.fill('#taskName','lap')
            self.bridge._map_time = time.time()
            with p.expect_response('**/api/map_action') as saved:
                p.click('#taskSaveBtn')
            self.assertTrue(saved.value.ok, saved.value.text())
            self.assertEqual(errors, [])
            planner = p.frame_locator('#taskPlanner')
            planner.locator('#startX').evaluate("el=>el.value")
            p.wait_for_function("document.querySelector('#taskPlanner').contentWindow.document.querySelector('#startX')?.value==='0.35'")
            p.evaluate("document.querySelector('#theme').click()")
            self.assertEqual(planner.locator('html').get_attribute('data-theme'), 'dark')
            planner.locator('#skipWalkBack').check()
            p.click('[data-stage="3"]')
            with p.expect_response('**/api/build', timeout=90000) as build:
                planner.locator('button[onclick="buildCourse()"]').click()
            result = build.value.json()
            self.assertTrue(result['ok'], str(result)[:800])
            p.click('[data-stage="4"]')
            planner.locator('#pushButton').click()
            p.wait_for_selector('#taskCourse:visible')
            p.wait_for_selector('#runSpace:visible')
            p.uncheck('[data-record="enabled"]')
            self.assertTrue(p.locator('[data-record="video"]').is_disabled())
            p.check('[data-record="enabled"]')
            p.click('#taskPrepare')
            p.wait_for_selector('#taskConfirmed:enabled')
            self.assertEqual(stream.getvalue(), b'')
            p.check('#taskConfirmed')
            p.click('#taskLaunch')
            p.wait_for_function("document.querySelector('#taskMetrics').innerText.includes('GREEN')")
            self.assertEqual(stream.getvalue(), b'G')
            p.close()
            phone.wait_for_function("TASK.state?.mode==='running'")
            phone.click('#taskDock .danger')
            phone.wait_for_selector('#taskReset:visible:enabled')
            phone.click('#taskReset')
            phone.wait_for_function("TASK.state.mode==='idle'")
            self.assertEqual(errors, [])
            browser.close()


if __name__ == '__main__':
    unittest.main()
