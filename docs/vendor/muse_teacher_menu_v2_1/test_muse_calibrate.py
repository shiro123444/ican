"""Offline tests. Fake transport and temporary projects only; no real devices."""
import argparse
import ast
import contextlib
import io
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
import muse_calibrate as m


class FakePort:
    def __init__(self):
        self.rows = []
        self.closed = False

    def send(self, *values):
        self.rows.append(values)

    def close(self):
        self.closed = True


class Tests(unittest.TestCase):
    def setUp(self):
        self.capture = contextlib.redirect_stdout(io.StringIO())
        self.capture.__enter__()

    def tearDown(self):
        self.capture.__exit__(None, None, None)

    def data(self):
        return {'schema': 1, 'values': {'motor_stop': 1500, 'servo_center': 1530,
                'forward_start': 1540, 'reverse_start': None, 'deadband_low': None,
                'deadband_high': None}, 'verified': {'motor_stop': True, 'servo_center': True},
                'observations': []}

    def test_protocol_matches_inspected_cpp(self):
        self.assertEqual(m.packet(1500, 1530), bytes.fromhex('aa dc 05 fa 05 e0 55'))

    def test_guards_and_steps(self):
        self.assertEqual(m.adjusted('+5', 1500, m.MOTOR_BOUNDS), 1505)
        self.assertEqual(m.adjusted('-10', 1500, m.MOTOR_BOUNDS), 1490)
        for command in ('+11', '2000', '1439'):
            with self.assertRaises(RuntimeError):
                m.adjusted(command, 1500, m.MOTOR_BOUNDS)

    def test_missing_live_never_opens_serial(self):
        with patch.object(m, 'Serial') as serial:
            with self.assertRaises(RuntimeError):
                m.live_start(argparse.Namespace(live=False), 1500, 1530)
            serial.assert_not_called()

    def test_bad_bounds_never_opens_serial(self):
        with patch.object(m, 'Serial') as serial:
            with self.assertRaises(RuntimeError):
                m.live_start(argparse.Namespace(live=True), 2000, 1530)
            serial.assert_not_called()

    def test_calibration_input_timeout_cleans_up_without_committing(self):
        with tempfile.TemporaryDirectory() as tmp:
            class FakeOut:
                closed = False
                def check(self): pass
                def preview(self, *args): pass
                def close(self): self.closed = True
            out = FakeOut()
            cfg = Path(tmp) / 'calibration/c.json'
            args = argparse.Namespace(initial_stop=1500, initial_servo=1530, device='/fake', config=cfg)
            with patch.object(m, 'live_start', return_value=out), patch.object(m, 'ask', side_effect=['repeat', TimeoutError('idle')]):
                with self.assertRaises(TimeoutError):
                    m.calibrate(args)
            self.assertTrue(out.closed)
            self.assertFalse(cfg.exists())
            self.assertEqual(len(list(cfg.parent.glob('session_*.json'))), 1)

    def test_observation_bad_pulse_and_empty_reprompt_without_motion(self):
        with patch.object(m, 'ask', side_effect=['1430', '', '01', '0']) as ask:
            self.assertEqual(m.observe('observe > ', '01234'), '0')
            self.assertEqual(ask.call_count, 4)

    def test_calibration_bad_inputs_preserve_session_and_never_send_bad_values(self):
        with tempfile.TemporaryDirectory() as tmp:
            class FakeOut:
                closed = False
                def __init__(self): self.outputs = []
                def check(self): pass
                def preview(self, *args): self.outputs.append(args)
                def set_neutral(self, *args): pass
                def close(self): self.closed = True
            out = FakeOut()
            cfg = Path(tmp) / 'calibration/c.json'
            args = argparse.Namespace(initial_stop=1500, initial_servo=1530, device='/fake', config=cfg)
            commands = ['next', 'stop', '1400', 'repeat', '1430', '0',
                        'repeat', '0', 'stop', 'next', 'not-a-command',
                        'center', 'repeat', '0', 'center', 'save']
            with patch.object(m, 'live_start', return_value=out), patch.object(m, 'ask', side_effect=commands), patch.object(m, 'confirm'):
                m.calibrate(args)
            self.assertTrue(out.closed)
            self.assertEqual(out.outputs, [(1500, 1530), (1500, 1530), (1500, 1530)])
            self.assertTrue(all(m.read_config(cfg)['verified'].values()))

    def test_lease_returns_without_input_and_cleanup(self):
        port = FakePort()
        out = m.Output(port, 1500, 1530)
        out.start()
        with out.lock:
            out.request = (1510, 1540)
            out.until = time.monotonic() + 0.10
        time.sleep(0.25)
        out.close()
        self.assertIn((1510, 1540), port.rows)
        self.assertEqual(port.rows[0], (1500, 1530))
        self.assertEqual(port.rows[-1], (1500, 1530))
        self.assertTrue(port.closed)

    def test_transport_failure_propagates(self):
        port = FakePort()
        out = m.Output(port, 1500, 1530)
        port.send = lambda *args: (_ for _ in ()).throw(OSError('disconnected'))
        out.worker()
        with self.assertRaises(RuntimeError):
            out.check()

    def test_saves_backup_and_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'calibration/c.json'
            data = self.data()
            m.save_config(path, data)
            data['values']['servo_center'] = 1535
            m.save_config(path, data)
            self.assertEqual(m.read_config(path), data)
            backups = list(path.parent.glob('*.bak.*'))
            self.assertEqual(len(backups), 1)
            self.assertEqual(json.loads(backups[0].read_text())['values']['servo_center'], 1530)

    def test_unicode_launch_append_order_idempotence(self):
        source = '\"\"\"中文说明\"\"\"\nfrom launch_ros.actions import Node\ndef f():\n    return Node(package="racecar_driver", parameters=[{"neutral_servo_pwm":1530}])\n'
        cfg = Path('/vehicle/calibration/c.json')
        result = m.patch_launch(source, cfg)
        ast.parse(result)
        self.assertIn('_MUSE_CAL["servo_center"]', result)
        self.assertEqual(result, m.patch_launch(result, cfg))
        # Execute with a FAKE Node and no ROS import, to check override ordering.
        body = result[result.index('def f():'):]
        ns = {'Node': lambda **kw: kw, '_MUSE_CAL': {'motor_stop': 1507, 'servo_center': 1541}}
        exec(body, ns)
        self.assertEqual(ns['f']()['parameters'][-1]['neutral_servo_pwm'], 1541)

    def test_launch_missing_parameters_and_non_driver(self):
        src = 'def f():\n return Node(package="racecar_driver", executable="x")\n'
        result = m.patch_launch(src, Path('/x/c.json'))
        ast.parse(result)
        self.assertIn('parameters=', result)
        other = 'Node(package="camera")\n'
        self.assertEqual(m.patch_launch(other, Path('/x/c.json')), other)

    def test_teleop_conversion_and_literal_stop(self):
        source = 'class T:\n def __init__(self):\n  self.speed_mid=1500\n  self.turn_mid=87\n  self.control_speed=1500\n'
        result = m.patch_teleop(source, Path('/x/c.json'))
        body = result[result.index('class T:'):]
        ns = {'_MUSE_CAL': {'motor_stop': 1507, 'servo_center': 1530}}
        exec(body, ns)
        obj = ns['T']()
        self.assertAlmostEqual(2500 - obj.turn_mid * 2000 / 180, 1530)
        self.assertEqual(obj.control_speed, 1507)
        self.assertEqual(m.patch_teleop(result, Path('/x/c.json')), result)

    def test_unknown_teleop_refuses(self):
        with self.assertRaises(RuntimeError):
            m.patch_teleop('class T: pass\n', Path('/x/c.json'))

    def test_inspected_vehicle_source_when_available(self):
        snapshot = Path(__file__).with_name('muse_source_snapshot.json')
        if not snapshot.exists():
            self.skipTest('optional local read-only vehicle snapshot not supplied')
        files = json.loads(snapshot.read_text(encoding='utf-8'))
        patched_count = 0
        for name, source in files.items():
            config = Path('/home/bianbu/racecar/calibration/muse_calibration.json')
            result = m.patch_teleop(source, config) if name.endswith('racecar_teleop.py') else m.patch_launch(source, config)
            ast.parse(result)
            compile(result, name, 'exec')
            patched_count += (result != source)
        self.assertGreaterEqual(patched_count, 3)

    def test_apply_preview_apply_restore_and_edit_guard(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            launch = root / 'src/racecar/launch/test.launch.py'
            teleop = root / 'src/racecar/scripts/racecar_teleop.py'
            launch.parent.mkdir(parents=True)
            teleop.parent.mkdir(parents=True)
            launch.write_text('Node(package="racecar_driver")\n')
            teleop.write_text('class T:\n def __init__(self):\n  self.speed_mid=1500\n  self.turn_mid=87\n')
            originals = {p: p.read_bytes() for p in (launch, teleop)}
            cfg = root / 'calibration/muse_calibration.json'
            m.save_config(cfg, self.data())
            args = argparse.Namespace(project=root, config=cfg, device='/fake', write=False)
            m.apply(args)
            self.assertEqual(launch.read_bytes(), originals[launch])
            args.write = True
            with patch.object(m, 'confirm'), patch.object(m, 'ensure_no_conflicts'):
                m.apply(args)
                manifests = list((root / 'calibration/backups').glob('*/manifest.json'))
                args.manifest = manifests[0]
                changed = teleop.read_bytes()
                teleop.write_bytes(changed + b'# later edit\n')
                with self.assertRaises(RuntimeError):
                    m.restore(args)
                teleop.write_bytes(changed)
                m.restore(args)
                for path, raw in originals.items():
                    self.assertEqual(path.read_bytes(), raw)

    def test_apply_failure_rolls_back_all_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            cfg = root / 'c.json'
            m.save_config(cfg, self.data())
            a, b = root / 'a.py', root / 'b.py'
            a.write_bytes(b'old-a')
            b.write_bytes(b'old-b')
            args = argparse.Namespace(project=root, config=cfg, device='/fake', write=True)
            changes = [(a, b'old-a', b'new-a'), (b, b'old-b', b'new-b')]
            real_write = m.atomic_bytes
            def flaky(path, raw):
                if path == b and raw == b'new-b':
                    raise OSError('simulated disk failure')
                return real_write(path, raw)
            with patch.object(m, 'plan_changes', return_value=changes), patch.object(m, 'confirm'), patch.object(m, 'ensure_no_conflicts'), patch.object(m, 'atomic_bytes', side_effect=flaky):
                with self.assertRaises(OSError):
                    m.apply(args)
            self.assertEqual(a.read_bytes(), b'old-a')
            self.assertEqual(b.read_bytes(), b'old-b')


if __name__ == '__main__':
    # Keep verification output concise; assertions still report normally.
    with contextlib.redirect_stdout(io.StringIO()):
        unittest.main()
