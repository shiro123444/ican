import argparse
import contextlib
import io
import unittest
from unittest import mock

from rcc.commands import race


INST = 'inst-car-1'
VER = '20261219_120000_abcdef123456'
RID = 'a' * 32


def snap(**kw):
    data = {
        'ok': True, 'instance': INST, 'mode': 'idle', 'msg': '',
        'versions': {'current': VER, 'previous': ''},
        'run_id': '', 'speed': '', 'task': {}, 'status_age': 0.1,
        'elapsed': 0.0, 'cleaning': False, 'stopping': False,
        'legacy_lock': False, 'owner': '192.0.2.1:rcc-test',
    }
    data.update(kw)
    return data


def ready_snap(**kw):
    base = dict(mode='ready', run_id=RID, speed='safe',
                msg='已就绪，等待确认发车',
                task={'phase': 'PREPARE', 'ready': True, 'reason': ''})
    base.update(kw)
    return snap(**base)


def ns(action=None, speed='safe'):
    return argparse.Namespace(action=action, speed=speed)


class ScriptedClient:
    def __init__(self, gets=(), posts=None, base='http://192.0.2.9:8088'):
        self.base = base
        self.get_queue = list(gets)
        self.post_queue = {k: list(v) for k, v in (posts or {}).items()}
        self.calls = []

    @staticmethod
    def _take(queue, label):
        if not queue:
            raise AssertionError('simulated client: unexpected ' + label)
        item = queue.pop(0)
        if isinstance(item, BaseException):
            raise item
        return item

    def get(self, path, **params):
        self.calls.append(('GET', path, dict(params)))
        if path != '/api/vehicle':
            raise AssertionError('simulated client: unexpected GET ' + path)
        return self._take(self.get_queue, 'GET ' + path)

    def post(self, path, **params):
        self.calls.append(('POST', path, dict(params)))
        action = path.rsplit('/', 1)[-1]
        if action not in self.post_queue:
            raise AssertionError('simulated client: unexpected POST ' + path)
        return self._take(self.post_queue[action], 'POST ' + path)

    def posts(self):
        return [(path, params) for method, path, params in self.calls if method == 'POST']

    def gets(self):
        return [(path, params) for method, path, params in self.calls if method == 'GET']


class FakeCtx:
    def __init__(self, client, confirm=True, dry_run=False):
        self.client = client
        self.dry_run = dry_run
        self.json = False
        self.verbose = False
        self.confirm_result = confirm
        self.emitted = []
        self.confirm_messages = []

    def emit(self, data):
        if not isinstance(data, dict):
            raise AssertionError('emit expects dict')
        self.emitted.append(data)

    def confirm(self, message):
        self.confirm_messages.append(message)
        if callable(self.confirm_result):
            return self.confirm_result(message)
        if isinstance(self.confirm_result, BaseException):
            raise self.confirm_result
        return self.confirm_result

    def events(self, name):
        return [e for e in self.emitted if e.get('event') == name]


class RegisterTests(unittest.TestCase):
    def test_register_and_parse(self):
        parser = argparse.ArgumentParser()
        sub = parser.add_subparsers(dest='cmd')
        race.register(sub)

        a = parser.parse_args(['race'])
        self.assertEqual(a.handler, race.run)
        self.assertIsNone(a.action)
        self.assertEqual(a.speed, 'safe')

        b = parser.parse_args(['race', 'status'])
        self.assertEqual(b.handler, race.run)
        self.assertEqual(b.action, 'status')

        c = parser.parse_args(['race', '--speed', 'fast'])
        self.assertEqual(c.speed, 'fast')

        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                parser.parse_args(['race', '--speed', 'turbo'])


class StatusTests(unittest.TestCase):
    def test_status_emits_snapshot(self):
        snapshot = snap(mode='running', run_id=RID, speed='fast', msg='正式比赛中')
        client = ScriptedClient(gets=[snapshot])
        ctx = FakeCtx(client)
        self.assertEqual(race.run(ctx, ns('status')), 0)
        self.assertEqual(ctx.emitted, [snapshot])
        self.assertEqual(client.gets(), [('/api/vehicle', {})])
        self.assertEqual(client.posts(), [])

    def test_status_failure_propagates(self):
        client = ScriptedClient(gets=[RuntimeError('车端离线')])
        with self.assertRaisesRegex(RuntimeError, '离线'):
            race.run(FakeCtx(client), ns('status'))


class RaceFlowTests(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(race, 'POLL_INTERVAL', 0)
        p.start()
        self.addCleanup(p.stop)

    def test_prepare_confirm_start_monitor_finished(self):
        gets = [
            snap(),
            snap(mode='preparing', run_id=RID, speed='safe', msg='正在锁定车辆',
                 task={'phase': 'PREPARE', 'ready': False, 'reason': '请保持静止 1 秒'}),
            snap(mode='preparing', run_id=RID, speed='safe', msg='正在启动独立底盘',
                 task={'phase': 'PREPARE', 'ready': False, 'reason': '请保持静止 1 秒'}),
            ready_snap(),
            ready_snap(status_age=0.12),
            snap(mode='running', run_id=RID, speed='safe', msg='正式比赛中',
                 task={'phase': 'TRACK', 's': 3.2, 'elapsed': 3.0}, elapsed=3.1),
            snap(mode='finished', run_id=RID, speed='safe',
                 msg='已完赛；请确认实车停车后复位',
                 task={'phase': 'DONE', 's': 31.7}, elapsed=18.4),
        ]
        posts = {
            'prepare': [snap(mode='preparing', run_id=RID, speed='safe', msg='准备中')],
            'start': [snap(mode='starting', run_id=RID, speed='safe',
                           msg='等待比赛节点确认',
                           task={'phase': 'PREPARE', 'ready': True})],
        }
        client = ScriptedClient(gets=gets, posts=posts)
        ctx = FakeCtx(client)
        rc = race.run(ctx, ns(None, 'safe'))

        self.assertEqual(rc, 0)
        self.assertEqual(len(ctx.confirm_messages), 1)
        question = ctx.confirm_messages[0]
        for value in (INST, VER, RID, 'safe'):
            self.assertIn(value, question)
        self.assertNotIn('fast', question)
        self.assertEqual(ctx.events('prepared')[0]['run_id'], RID)
        self.assertEqual(ctx.events('ready')[0]['run_id'], RID)
        self.assertEqual(ctx.events('started')[0]['run_id'], RID)
        self.assertEqual(ctx.events('finished')[0]['ok'], True)
        self.assertEqual(ctx.events('finished')[0]['phase'], 'DONE')
        self.assertGreaterEqual(len(ctx.events('progress')), 2)

        self.assertEqual(client.posts(), [
            ('/api/vehicle/prepare', {'instance': INST, 'version': VER, 'speed': 'safe'}),
            ('/api/vehicle/start', {'instance': INST, 'run_id': RID, 'confirm': 1}),
        ])
        self.assertEqual(len([p for p in client.posts() if p[0].endswith('/start')]), 1)
        self.assertEqual(client.post_queue['prepare'], [])
        self.assertEqual(client.post_queue['start'], [])

    def test_dry_run_reads_only_and_skips_confirmation(self):
        client = ScriptedClient(gets=[snap()])
        ctx = FakeCtx(client, dry_run=True)
        self.assertEqual(race.run(ctx, ns(None, 'fast')), 0)
        self.assertEqual(client.posts(), [])
        self.assertEqual(ctx.confirm_messages, [])
        plan = ctx.emitted[-1]
        self.assertEqual(plan['event'], 'dry_run')
        self.assertEqual(plan['speed'], 'fast')
        self.assertEqual(plan['instance'], INST)
        self.assertEqual(plan['version'], VER)

    def test_precheck_rejects_busy_or_undeployed_or_legacy_lock(self):
        for snapshot, text in (
            (snap(mode='running', run_id=RID, msg='正式比赛中'), 'running'),
            (snap(versions={'current': '', 'previous': ''}), '部署'),
            (snap(legacy_lock=True), '旧版比赛'),
        ):
            with self.subTest(text=text):
                client = ScriptedClient(gets=[snapshot])
                ctx = FakeCtx(client)
                with self.assertRaisesRegex(ValueError, text):
                    race.run(ctx, ns())
                self.assertEqual(client.posts(), [])
                self.assertEqual(ctx.confirm_messages, [])

    def test_fast_speed_end_to_end_and_recovered_start(self):
        gets = [
            snap(),
            ready_snap(speed='fast'),
            ready_snap(speed='fast'),
            snap(mode='running', run_id=RID, speed='fast', msg='正式比赛中',
                 task={'phase': 'TRACK'}, elapsed=1.0),
            snap(mode='finished', run_id=RID, speed='fast', msg='已完赛；请确认实车停车后复位',
                 task={'phase': 'DONE'}, elapsed=12.0),
        ]
        posts = {
            'prepare': [snap(mode='preparing', run_id=RID, speed='fast')],
            'start': [RuntimeError('timeout waiting for response')],
        }
        client = ScriptedClient(gets=gets, posts=posts)
        rc = race.run(FakeCtx(client), ns(None, 'fast'))
        self.assertEqual(rc, 0)
        self.assertEqual(client.posts(), [
            ('/api/vehicle/prepare', {'instance': INST, 'version': VER, 'speed': 'fast'}),
            ('/api/vehicle/start', {'instance': INST, 'run_id': RID, 'confirm': 1}),
        ])
        self.assertEqual(len([p for p in client.posts() if p[0].endswith('/start')]), 1)


class PrepareFailureTests(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(race, 'POLL_INTERVAL', 0)
        p.start()
        self.addCleanup(p.stop)

    def test_prepare_post_failure_is_not_retried_or_stopped(self):
        client = ScriptedClient(
            gets=[snap(), snap(mode='idle', msg='')],
            posts={'prepare': [RuntimeError('request timeout')]},
        )
        ctx = FakeCtx(client)
        with self.assertRaisesRegex(RuntimeError, '未重发'):
            race.run(ctx, ns())
        self.assertEqual(client.posts(), [
            ('/api/vehicle/prepare', {'instance': INST, 'version': VER, 'speed': 'safe'}),
        ])
        self.assertEqual(ctx.confirm_messages, [])
        self.assertEqual(ctx.events('failed')[0]['stage'], 'prepare')

    def test_prepare_response_without_run_id_rejected(self):
        client = ScriptedClient(
            gets=[snap()],
            posts={'prepare': [snap(mode='preparing', run_id='', speed='safe')]},
        )
        with self.assertRaisesRegex(RuntimeError, 'run_id'):
            race.run(FakeCtx(client), ns())
        self.assertEqual(len(client.posts()), 1)

    def test_prepare_poll_stopped_reports_failure_without_stop(self):
        client = ScriptedClient(
            gets=[
                snap(),
                snap(mode='preparing', run_id=RID, speed='safe'),
                snap(mode='stopped', run_id=RID, speed='safe',
                     msg='准备失败：摄像头未释放'),
            ],
            posts={'prepare': [snap(mode='preparing', run_id=RID, speed='safe')]},
        )
        ctx = FakeCtx(client)
        with self.assertRaisesRegex(RuntimeError, '摄像头未释放'):
            race.run(ctx, ns())
        self.assertEqual([p[0] for p in client.posts()], ['/api/vehicle/prepare'])
        self.assertEqual(ctx.events('failed')[0]['stage'], 'prepare')

    def test_prepare_timeout_stops_once_without_resend(self):
        client = ScriptedClient(
            gets=[snap()],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'stop': [snap(mode='stopped', run_id=RID, speed='safe', msg='stop')],
            },
        )
        ctx = FakeCtx(client)
        with mock.patch.object(race, 'PREPARE_TIMEOUT', 0.0):
            with self.assertRaisesRegex(RuntimeError, '超时.*未重发'):
                race.run(ctx, ns())
        self.assertEqual([p[0] for p in client.posts()], [
            '/api/vehicle/prepare', '/api/vehicle/stop',
        ])
        self.assertEqual(ctx.events('timeout')[0]['stop_requested'], True)
        self.assertEqual(ctx.confirm_messages, [])

    def test_prepare_status_failures_mark_unknown_and_stop(self):
        client = ScriptedClient(
            gets=[snap(), RuntimeError('down')],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'stop': [snap(mode='stopped', run_id=RID, speed='safe')],
            },
        )
        # Monitor's three attempts share the single failure response; supply more.
        client.get_queue = [snap(), RuntimeError('down'), RuntimeError('down'),
                            RuntimeError('down')]
        ctx = FakeCtx(client)
        with self.assertRaisesRegex(RuntimeError, '未知.*未重发'):
            race.run(ctx, ns())
        self.assertEqual([p[0] for p in client.posts()], [
            '/api/vehicle/prepare', '/api/vehicle/stop',
        ])
        self.assertTrue(ctx.events('unknown'))
        self.assertEqual(ctx.events('unknown')[0]['stop_requested'], True)

    def test_prepare_version_or_run_id_change_during_wait(self):
        client = ScriptedClient(
            gets=[snap(), snap(mode='preparing', run_id=RID, speed='safe',
                               versions={'current': 'v-new', 'previous': VER})],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'stop': [snap(mode='stopped', run_id=RID, speed='safe')],
            },
        )
        with self.assertRaisesRegex(RuntimeError, '版本'):
            race.run(FakeCtx(client), ns())
        self.assertEqual([p[0] for p in client.posts()], [
            '/api/vehicle/prepare', '/api/vehicle/stop',
        ])

        client2 = ScriptedClient(
            gets=[snap(), snap(mode='ready', run_id='other-run', speed='safe')],
            posts={'prepare': [snap(mode='preparing', run_id=RID, speed='safe')]},
        )
        with self.assertRaisesRegex(RuntimeError, 'run_id'):
            race.run(FakeCtx(client2), ns())
        self.assertEqual([p[0] for p in client2.posts()], ['/api/vehicle/prepare'])


class ConfirmAndStartGuardTests(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(race, 'POLL_INTERVAL', 0)
        p.start()
        self.addCleanup(p.stop)

    def test_confirm_cancel_stops_prepare_and_never_starts(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap()],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'stop': [snap(mode='stopped', run_id=RID, speed='safe')],
            },
        )
        ctx = FakeCtx(client, confirm=RuntimeError('已取消'))
        with self.assertRaisesRegex(RuntimeError, '取消发车'):
            race.run(ctx, ns())
        self.assertEqual([p[0] for p in client.posts()], [
            '/api/vehicle/prepare', '/api/vehicle/stop',
        ])
        self.assertEqual(ctx.events('cancelled')[0]['stop_requested'], True)

    def test_confirm_cancel_with_stop_failure_warns_hardware_estop(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap()],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'stop': [RuntimeError('network down')],
            },
        )
        ctx = FakeCtx(client, confirm=RuntimeError('已取消'))
        with self.assertRaisesRegex(RuntimeError, '硬件急停'):
            race.run(ctx, ns())
        self.assertEqual(ctx.events('cancelled')[0]['stop_requested'], False)

    def test_prestart_recheck_changed_instance_or_run_id_never_starts_or_stops(self):
        for changed, text in (
            (snap(instance='other-instance', mode='ready', run_id=RID, speed='safe'), '实例'),
            (snap(mode='ready', run_id='other-run', speed='safe'), 'run_id'),
        ):
            with self.subTest(text=text):
                client = ScriptedClient(
                    gets=[snap(), ready_snap(), changed],
                    posts={'prepare': [snap(mode='preparing', run_id=RID, speed='safe')]},
                )
                with self.assertRaisesRegex(RuntimeError, text):
                    race.run(FakeCtx(client), ns())
                self.assertEqual([p[0] for p in client.posts()],
                                 ['/api/vehicle/prepare'])

    def test_prestart_recheck_version_or_stale_ready_cancels_with_stop(self):
        cases = [
            snap(mode='ready', run_id=RID, speed='safe',
                 versions={'current': 'v-new', 'previous': VER}),
            ready_snap(status_age=0.51),
            ready_snap(status_age=None),
            ready_snap(status_age=2.0),
            ready_snap(mode='preparing'),
        ]
        for changed in cases:
            with self.subTest(mode=changed.get('mode'), age=changed.get('status_age')):
                client = ScriptedClient(
                    gets=[snap(), ready_snap(), changed],
                    posts={
                        'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                        'stop': [snap(mode='stopped', run_id=RID, speed='safe')],
                    },
                )
                with self.assertRaises(RuntimeError):
                    race.run(FakeCtx(client), ns())
                self.assertEqual([p[0] for p in client.posts()], [
                    '/api/vehicle/prepare', '/api/vehicle/stop',
                ])

    def test_prestart_recheck_stopped_does_not_start(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap(),
                  snap(mode='stopped', run_id=RID, speed='safe', msg='传感器超时')],
            posts={'prepare': [snap(mode='preparing', run_id=RID, speed='safe')]},
        )
        with self.assertRaisesRegex(RuntimeError, '传感器超时'):
            race.run(FakeCtx(client), ns())
        self.assertEqual([p[0] for p in client.posts()], ['/api/vehicle/prepare'])


class StartFailureTests(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(race, 'POLL_INTERVAL', 0)
        p.start()
        self.addCleanup(p.stop)

    def _base_posts(self, start):
        return {
            'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
            'start': [start],
        }

    def test_start_timeout_status_ready_stops_and_never_resends(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap(), ready_snap(),
                  snap(mode='ready', run_id=RID, speed='safe')],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'start': [RuntimeError('timeout')],
                'stop': [snap(mode='stopped', run_id=RID, speed='safe')],
            },
        )
        ctx = FakeCtx(client)
        with self.assertRaisesRegex(RuntimeError, '未重发'):
            race.run(ctx, ns())
        paths = [p[0] for p in client.posts()]
        self.assertEqual(paths, ['/api/vehicle/prepare', '/api/vehicle/start',
                                 '/api/vehicle/stop'])
        self.assertEqual(paths.count('/api/vehicle/start'), 1)
        self.assertEqual(ctx.events('failed')[0]['stage'], 'start')

    def test_start_timeout_status_unreadable_is_unknown_and_stops(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap(), ready_snap(), RuntimeError('offline')],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'start': [RuntimeError('timeout')],
                'stop': [RuntimeError('offline')],
            },
        )
        ctx = FakeCtx(client)
        with self.assertRaisesRegex(RuntimeError, '未知.*未重发.*硬件急停'):
            race.run(ctx, ns())
        paths = [p[0] for p in client.posts()]
        self.assertEqual(paths.count('/api/vehicle/start'), 1)
        self.assertEqual(paths[-1], '/api/vehicle/stop')
        unknown = ctx.events('unknown')[0]
        self.assertEqual(unknown['stage'], 'start')
        self.assertEqual(unknown['stop_requested'], False)

    def test_start_rejected_with_status_stopped_reports_failure(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap(), ready_snap(),
                  snap(mode='stopped', run_id=RID, speed='safe', msg='发车条件失效')],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'start': [RuntimeError('409 发车条件已变化')],
            },
        )
        with self.assertRaisesRegex(RuntimeError, '发车失败.*发车条件失效'):
            race.run(FakeCtx(client), ns())
        self.assertEqual([p[0] for p in client.posts()], [
            '/api/vehicle/prepare', '/api/vehicle/start',
        ])


class MonitorTests(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(race, 'POLL_INTERVAL', 0)
        p.start()
        self.addCleanup(p.stop)

    def _posts(self, start=None):
        return {
            'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
            'start': [start or snap(mode='starting', run_id=RID, speed='safe',
                                    task={'phase': 'PREPARE', 'ready': True})],
        }

    def test_monitor_stopped_returns_nonzero_and_emits_stopped(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap(), ready_snap(),
                  snap(mode='running', run_id=RID, speed='safe', msg='正式比赛中',
                       task={'phase': 'TRACK'}, elapsed=1.0),
                  snap(mode='stopped', run_id=RID, speed='safe',
                       msg='比赛节点失去响应；请确认实车停车后复位',
                       task={'phase': 'TRACK'}, elapsed=2.0)],
            posts=self._posts(),
        )
        ctx = FakeCtx(client)
        self.assertEqual(race.run(ctx, ns()), 1)
        stopped = ctx.events('stopped')[0]
        self.assertEqual(stopped['ok'], False)
        self.assertIn('失去响应', stopped['msg'])
        self.assertEqual([p[0] for p in client.posts()], [
            '/api/vehicle/prepare', '/api/vehicle/start',
        ])

    def test_monitor_status_failures_stop_and_report_unknown(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap(), ready_snap(),
                  RuntimeError('down'), RuntimeError('down'), RuntimeError('down')],
            posts=self._posts(),
        )
        client.post_queue['stop'] = [snap(mode='stopped', run_id=RID, speed='safe')]
        ctx = FakeCtx(client)
        with self.assertRaisesRegex(RuntimeError, '运行状态未知.*未重发'):
            race.run(ctx, ns())
        self.assertEqual([p[0] for p in client.posts()], [
            '/api/vehicle/prepare', '/api/vehicle/start', '/api/vehicle/stop',
        ])
        unknown = ctx.events('unknown')[0]
        self.assertEqual(unknown['stage'], 'monitor')
        self.assertEqual(unknown['stop_requested'], True)

    def test_monitor_run_id_or_instance_change_is_unknown(self):
        for changed, stop_expected, text in (
            (snap(mode='running', run_id='other', speed='safe'), False, 'run_id'),
            (snap(instance='other-instance', mode='running', run_id=RID, speed='safe'),
             False, '实例'),
        ):
            with self.subTest(text=text):
                client = ScriptedClient(
                    gets=[snap(), ready_snap(), ready_snap(), changed],
                    posts=self._posts(),
                )
                ctx = FakeCtx(client)
                with self.assertRaisesRegex(RuntimeError, text):
                    race.run(ctx, ns())
                self.assertTrue(ctx.events('unknown'))
                self.assertEqual(ctx.events('unknown')[0]['stop_requested'], stop_expected)
                self.assertEqual(len(client.posts()),
                                 3 if stop_expected else 2)


class InterruptTests(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(race, 'POLL_INTERVAL', 0)
        p.start()
        self.addCleanup(p.stop)

    def test_ctrl_c_before_prepare_does_not_post_stop(self):
        client = ScriptedClient(gets=[KeyboardInterrupt()])
        ctx = FakeCtx(client)
        self.assertEqual(race.run(ctx, ns()), 130)
        self.assertEqual(client.posts(), [])
        ev = ctx.events('interrupted')[0]
        self.assertEqual(ev['stage'], 'init')
        self.assertEqual(ev['stop_requested'], False)

    def test_ctrl_c_during_prepare_stops_and_does_not_start(self):
        client = ScriptedClient(
            gets=[snap(), KeyboardInterrupt()],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'stop': [snap(mode='stopped', run_id=RID, speed='safe')],
            },
        )
        ctx = FakeCtx(client)
        self.assertEqual(race.run(ctx, ns()), 130)
        self.assertEqual([p[0] for p in client.posts()], [
            '/api/vehicle/prepare', '/api/vehicle/stop',
        ])
        self.assertEqual(ctx.events('interrupted')[0]['stage'], 'prepare')
        self.assertEqual(ctx.events('interrupted')[0]['stop_requested'], True)

    def test_ctrl_c_during_confirm_stops_prepare(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap()],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'stop': [snap(mode='stopped', run_id=RID, speed='safe')],
            },
        )
        ctx = FakeCtx(client, confirm=KeyboardInterrupt())
        self.assertEqual(race.run(ctx, ns()), 130)
        self.assertEqual([p[0] for p in client.posts()], [
            '/api/vehicle/prepare', '/api/vehicle/stop',
        ])
        self.assertEqual(ctx.events('interrupted')[0]['stage'], 'confirm')

    def test_ctrl_c_during_start_reports_unknown_and_stops(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap(), ready_snap()],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'start': [KeyboardInterrupt()],
                'stop': [snap(mode='stopped', run_id=RID, speed='safe')],
            },
        )
        ctx = FakeCtx(client)
        self.assertEqual(race.run(ctx, ns()), 130)
        paths = [p[0] for p in client.posts()]
        self.assertEqual(paths.count('/api/vehicle/start'), 1)
        self.assertEqual(paths, ['/api/vehicle/prepare', '/api/vehicle/start',
                                 '/api/vehicle/stop'])
        ev = ctx.events('interrupted')[0]
        self.assertEqual(ev['stage'], 'start')
        self.assertIn('未知', ev['msg'])

    def test_ctrl_c_during_monitor_stops(self):
        client = ScriptedClient(
            gets=[snap(), ready_snap(), ready_snap(), KeyboardInterrupt()],
            posts={
                'prepare': [snap(mode='preparing', run_id=RID, speed='safe')],
                'start': [snap(mode='starting', run_id=RID, speed='safe')],
                'stop': [snap(mode='stopped', run_id=RID, speed='safe')],
            },
        )
        ctx = FakeCtx(client)
        self.assertEqual(race.run(ctx, ns()), 130)
        self.assertEqual([p[0] for p in client.posts()], [
            '/api/vehicle/prepare', '/api/vehicle/start', '/api/vehicle/stop',
        ])
        ev = ctx.events('interrupted')[0]
        self.assertEqual(ev['stage'], 'monitor')
        self.assertIn('停车', ev['msg'])


if __name__ == '__main__':
    unittest.main()
