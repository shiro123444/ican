import contextlib
import io
import json
import shlex
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from car import power_control
from rcc.__main__ import main
from rcc.client import Client
from rcc.commands import power

with patch.object(sys, 'path', [str(Path(__file__).resolve().parents[1] / 'car'), *sys.path]):
    from vehicle_manager import VehicleManager


INSTANCE = 'a' * 32
TOKEN = 'b' * 32
STOPPED = dict(ok=True, instance=INSTANCE, power_locked=True, mode='stopped',
               stopping=False, cleaning=False)


class PowerCLI(unittest.TestCase):
    def setUp(self):
        stack = contextlib.ExitStack()
        self.addCleanup(stack.close)
        self.http = stack.enter_context(patch.object(Client, '_request'))
        self.ssh = stack.enter_context(patch.object(power.car_ssh, 'car_exec',
                                                   return_value=(0, 'RCC_POWER_ACCEPTED\n')))
        stack.enter_context(patch.object(power.car_ssh, 'load_car_cfg', return_value=(
            dict(host='car.invalid', user='test', remote_ws='/home/test/my car'), '')))
        self.tty = stack.enter_context(patch('sys.stdin.isatty', return_value=True))
        self.confirm = stack.enter_context(patch('rcc.context.Context.confirm', return_value=True))
        stack.enter_context(patch.object(power.time, 'sleep'))
        self.start = dict(ok=True, instance=INSTANCE, power_locked=False)
        self.held = dict(STOPPED, token=TOKEN)
        self.ready = dict(STOPPED, power_ready=True)

    def invoke(self, command='shutdown', *flags, host='car.invalid'):
        with contextlib.redirect_stdout(io.StringIO()) as stream:
            code = main([command, '--car', host, '--json', *flags])
        return code, json.loads(stream.getvalue())

    def test_preview_and_unattended_never_connect(self):
        self.tty.return_value = False
        for command in ('shutdown', 'reboot'):
            self.assertEqual(self.invoke(command, '--dry-run')[0], 0)
            self.assertEqual(self.invoke(command)[0], 1)
        self.http.assert_not_called()
        self.ssh.assert_not_called()

    def test_host_mismatch_rejected_before_stop(self):
        self.assertEqual(self.invoke(host='other.invalid')[0], 1)
        self.http.assert_not_called()
        self.ssh.assert_not_called()

    def test_wait_save_confirm_and_submit_once(self):
        self.http.side_effect = [self.start, dict(self.held, stopping=True, recording=True),
                                 dict(STOPPED, cleaning=True), STOPPED, {'ok': True}, self.ready]
        code, result = self.invoke('reboot')
        self.assertEqual(code, 0, result)
        self.assertTrue(result['accepted'])
        self.assertEqual(self.confirm.call_count, 2)
        self.assertEqual([c.args[1] for c in self.http.call_args_list][-2:],
                         ['/api/record/stop', '/api/vehicle/power_ready'])
        self.ssh.assert_called_once()
        self.assertEqual(shlex.split(self.ssh.call_args.args[1]),
                         ['python3', '/home/test/my car/power_control.py', 'reboot', INSTANCE, TOKEN])

    def test_cancel_releases_hold_without_ssh(self):
        self.http.side_effect = [self.start, self.held, self.ready, STOPPED]
        self.confirm.side_effect = [True, RuntimeError('已取消')]
        self.assertEqual(self.invoke()[0], 1)
        self.assertEqual(self.http.call_args.args[1], '/api/vehicle/power_cancel')
        self.ssh.assert_not_called()

    def test_instance_change_or_failed_save_blocks_power(self):
        for response in (dict(STOPPED, instance='c' * 32), dict(STOPPED, power_locked=False)):
            self.http.side_effect = [self.start, dict(self.held, cleaning=True), response, STOPPED]
            self.assertEqual(self.invoke()[0], 1)
        self.http.side_effect = [self.start, dict(self.held, recording=True), RuntimeError('disk'), STOPPED]
        self.assertEqual(self.invoke()[0], 1)
        self.ssh.assert_not_called()

    def test_ssh_disconnect_never_retries_or_unlocks(self):
        self.http.side_effect = [self.start, self.held, self.ready]
        self.ssh.return_value = (255, 'disconnected')
        code, out = self.invoke()
        self.assertEqual(code, 1)
        self.assertIn('未重发', out['error'])
        self.ssh.assert_called_once()
        self.assertEqual(self.http.call_count, 3)


class PowerLock(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        web = Mock(CONFIG={'workspace': folder.name}, PROCESSES={}, RACE={'running': False},
                   REC=None, REPLAY=None, FOLLOW=None)
        web.RUNNER.running.return_value = False
        web.action_live.return_value = web.proc_running.return_value = False
        bridge = Mock(available=True)
        bridge.nav_state.return_value = {}
        bridge.stop_cmd.side_effect = lambda times: times
        self.vm = VehicleManager(web, None, bridge)
        self.q = {'instance': self.vm.instance}

    def hold(self):
        with patch('vehicle_manager.threading.Thread') as worker:
            worker.return_value.start.side_effect = self.vm._stop_sources
            self.q.update(self.vm.action('power_hold', self.q, 'cli'))

    def test_exclusive_until_cancel_or_expiry(self):
        self.hold()
        with self.assertRaises(ValueError):
            self.vm.command('web', 1, 1, lambda: None)
        with self.assertRaises(ValueError), self.vm.request('/api/runner/run', {}):
            self.fail('runner started')
        with self.assertRaises(ValueError):
            self.vm.action('reset', dict(self.q, stationary='1'), 'web')
        with self.vm.request('/api/record/stop', self.q):
            self.assertEqual(self.vm.mode, 'stopped')
        self.vm.power_until = 0
        with self.assertRaises(ValueError):
            self.vm.action('power_commit', self.q, 'cli')

    def test_mapping_and_failed_zero_block_submission(self):
        self.vm.mode = 'saving'
        self.vm.hold_until = float('inf')
        with self.assertRaisesRegex(ValueError, '存图'):
            self.hold()
        self.vm.mode = 'idle'
        with patch.object(self.vm, 'mapping', return_value=['gmapping']), self.assertRaisesRegex(ValueError, '建图'):
            self.hold()
        self.hold()
        self.vm.bridge.stop_cmd.side_effect = lambda times: 0
        with self.assertRaisesRegex(ValueError, '零速'):
            self.vm.action('power_commit', self.q, 'cli')

    def test_commit_is_single_use_and_cannot_be_cancelled(self):
        self.hold()
        self.assertTrue(self.vm.action('power_commit', self.q, 'cli')['committed'])
        for action in ('power_cancel', 'power_commit'):
            with self.assertRaises(ValueError):
                self.vm.action(action, self.q, 'cli')


class LocalSubmit(unittest.TestCase):
    def test_local_instance_and_stop_required_before_systemctl(self):
        with patch.object(power_control.os, 'sync', create=True) as sync, \
                patch.object(power_control.os, 'geteuid', return_value=1000, create=True), \
                patch.object(power_control.http.client, 'HTTPConnection') as conn, \
                patch.object(power_control.subprocess, 'run') as run, contextlib.redirect_stdout(io.StringIO()):
            response = conn.return_value.getresponse.return_value
            response.status = 200
            for change in ({'instance': 'other'}, {'cleaning': True}, {'power_locked': False}):
                response.read.return_value = json.dumps(dict(STOPPED, committed=True, **change))
                with self.assertRaises(RuntimeError):
                    power_control.submit('shutdown', INSTANCE, TOKEN)
            run.assert_not_called()
            response.read.return_value = json.dumps(dict(STOPPED, committed=True))
            power_control.submit('shutdown', INSTANCE, TOKEN)
            sync.assert_called()
            run.assert_called_once_with(['sudo', '-n', 'systemctl', '--no-block', 'poweroff'], check=True)
