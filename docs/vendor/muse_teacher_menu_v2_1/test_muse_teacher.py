"""Offline tests only: state machine, menu, generated C++ changes."""
import argparse
import contextlib
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import muse_calibrate as core
import muse_teacher as menu
import muse_teleop_logic as logic
import install_muse_teacher as installer


class Tests(unittest.TestCase):
    def setUp(self):
        self.capture = contextlib.redirect_stdout(io.StringIO())
        self.capture.__enter__()
        self.bounds = (core.MOTOR_BOUNDS, core.SERVO_BOUNDS)

    def tearDown(self):
        core.MOTOR_BOUNDS, core.SERVO_BOUNDS = self.bounds
        self.capture.__exit__(None, None, None)

    def test_reverse_from_stop_and_deadman(self):
        state = logic.Motion(1500, 1530)
        state.key(',', 100)
        self.assertEqual(state.sample(100)[0], 1356)
        self.assertEqual(state.sample(100.5)[0], 1356)
        self.assertEqual(state.sample(100.81)[0], 1500)

    def test_one_reverse_key_changes_direction_after_neutral(self):
        state = logic.Motion(1500, 1530)
        state.key('i', 100)
        self.assertEqual(state.sample(100)[0], 1544)
        state.key(',', 100.1)
        self.assertEqual(state.sample(100.2)[0], 1500)
        self.assertEqual(state.sample(100.61)[0], 1356)
        self.assertEqual(state.sample(101.41)[0], 1500)

    def test_repeated_keys_do_not_reset_neutral_countdown(self):
        state = logic.Motion(1500, 1530)
        state.key('i', 100)
        state.sample(100)
        state.key(',', 100.1)
        for now in (100.2, 100.3, 100.4, 100.5):
            state.key(',', now)
            self.assertEqual(state.sample(now)[0], 1500)
        self.assertEqual(state.sample(100.61)[0], 1356)

    def test_stop_cancels_pending_reverse(self):
        state = logic.Motion(1500, 1530)
        state.key('i', 100)
        state.sample(100)
        state.key(',', 100.1)
        state.key('k', 100.2)
        self.assertEqual(state.sample(100.8)[0], 1500)

    def test_center_conversion_and_calibrated_stop(self):
        state = logic.Motion(1505, 1541)
        motor, angle = state.sample(100)
        self.assertEqual(motor, 1505)
        self.assertAlmostEqual(2500 - angle * 2000 / 180, 1541)
        state.key(',', 101)
        self.assertEqual(state.sample(101)[0], 1361)

    def test_throttle_bounds(self):
        state = logic.Motion(1500, 1530)
        for _ in range(30):
            state.key('w', 100)
        state.key(',', 101)
        self.assertEqual(state.sample(101)[0], 1330)

    def test_cpp_patch_both_centers_idempotent(self):
        path = Path(__file__).parent / 'reverse_audit_sources/src/racecar_driver/src/racecar_driver_node.cpp'
        text = path.read_text(encoding='utf-8') if path.exists() else 'declare_parameter<int>("neutral_motor_pwm", 1500);\ndeclare_parameter<int>("neutral_servo_pwm", 1500);\n'
        result = installer.cpp_patch(text)
        self.assertIn('muse_default("motor_stop", 1500)', result)
        self.assertIn('muse_default("servo_center", 1500)', result)
        self.assertEqual(installer.cpp_patch(result), result)

    def test_motor_menu_bad_inputs_and_two_observations(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = argparse.Namespace(config=Path(tmp) / 'calibration/c.json', device='/fake', live=True)
            core.save_config(args.config, installer.seed())
            app = menu.Teacher(args)
            class Output:
                closed = False
                def __init__(self): self.calls = []
                def check(self): pass
                def preview(self, *args): self.calls.append(args)
                def close(self): self.closed = True
            out = Output()
            values = ['g', '1200', 'wrong', 'r', '0', 'r', '1550', '0', 'q']
            with patch.object(core, 'live_start', return_value=out), patch.object(app, 'prompt', side_effect=values):
                app.test('motor')
            self.assertEqual(out.calls, [(1500, 1530), (1500, 1530)])
            self.assertTrue(out.closed)
            self.assertTrue(app.verified('motor', 1500))
            self.assertEqual(app.candidates['motor'], 1500)
            # Independent saving: servo can still be pending.
            with patch.object(core, 'ensure_no_conflicts'), patch.object(core, 'confirm'), patch.object(app, 'prompt', return_value=''):
                app.save('motor')
            data = core.read_config(args.config)
            self.assertTrue(data['verified']['motor_stop'])
            self.assertFalse(data['verified']['servo_center'])

    def test_save_untested_value_does_not_change_defaults(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = argparse.Namespace(config=Path(tmp) / 'c.json', device='/fake')
            core.save_config(args.config, installer.seed())
            app = menu.Teacher(args)
            old = args.config.read_bytes()
            with patch.object(core, 'ensure_no_conflicts'), patch.object(app, 'prompt', return_value='1520'):
                app.save('motor')
            self.assertEqual(args.config.read_bytes(), old)

    def test_servo_checks_unverified_stop_inline_then_allows_trials(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = argparse.Namespace(config=Path(tmp) / 'c.json', device='/fake', live=True)
            core.save_config(args.config, installer.seed())
            app = menu.Teacher(args)
            old = args.config.read_bytes()
            class Output:
                closed = False
                def __init__(self): self.calls = []
                def check(self): pass
                def preview(self, *args): self.calls.append(args)
                def close(self): self.closed = True
            out = Output()
            with patch.object(core, 'live_start', return_value=out), patch.object(app, 'prompt', side_effect=['0', '0', 'g', '1540', '0', 'r', '0', 'q']):
                app.test('servo')
            self.assertEqual(out.calls, [(1500, 1530), (1500, 1530), (1500, 1540), (1500, 1540)])
            self.assertTrue(out.closed)
            self.assertEqual(app.candidates, {'motor': 1500, 'servo': 1540})
            self.assertEqual(args.config.read_bytes(), old)

    def test_servo_rejects_stop_motion_before_any_steering_trial(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = argparse.Namespace(config=Path(tmp) / 'c.json', device='/fake', live=True)
            core.save_config(args.config, installer.seed())
            app = menu.Teacher(args)
            out = unittest.mock.Mock()
            with patch.object(core, 'live_start', return_value=out), patch.object(app, 'prompt', return_value='2'):
                app.test('servo')
            out.preview.assert_called_once_with(1500, 1530)
            out.close.assert_called_once()
            self.assertNotIn('servo', app.candidates)

    def test_session_stop_can_be_used_without_persisting(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = argparse.Namespace(config=Path(tmp) / 'c.json', device='/fake', live=True)
            core.save_config(args.config, installer.seed())
            app = menu.Teacher(args)
            app.samples['motor'][1490] = ['0', '0']
            app.candidates['motor'] = 1490
            out = unittest.mock.Mock()
            with patch.object(core, 'live_start', return_value=out) as start, patch.object(app, 'prompt', return_value='q'):
                app.test('servo')
            start.assert_called_once_with(args, 1490, 1530)
            out.preview.assert_not_called()
            self.assertFalse(core.read_config(args.config)['verified']['motor_stop'])

    def test_reentry_keeps_last_trial_and_observations(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = argparse.Namespace(config=Path(tmp) / 'c.json', device='/fake', live=True)
            core.save_config(args.config, installer.seed())
            app = menu.Teacher(args)
            out = unittest.mock.Mock()
            with patch.object(core, 'live_start', return_value=out), patch.object(app, 'prompt', side_effect=['g', '1515', '0', 'q', 'r', '0', 'q']):
                app.test('motor')
                app.test('motor')
            self.assertEqual(out.preview.call_args_list, [unittest.mock.call(1515, 1530), unittest.mock.call(1515, 1530)])
            self.assertEqual(app.targets['motor'], 1515)
            self.assertEqual(app.candidates['motor'], 1515)
            self.assertEqual(core.read_config(args.config)['values']['motor_stop'], 1500)


if __name__ == '__main__':
    unittest.main()
