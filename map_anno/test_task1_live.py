"""Unit tests for the 10-minute on-site finals calibration, rectification & runtime overrides."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from task1_live import (
    build_live_course,
    default_competition_landmarks,
    estimate_wall_angle_deg,
    make_signal_preset_1m,
    rectify_map,
    write_pgm_and_yaml,
)
from task1_ros import apply_runtime_overrides, validate_plan
from task1_sim import build, simulate


def _make_synthetic_finals_map(out_stem: Path, tilt_deg: float = 0.0, res: float = 0.05):
    """Create a 15.37 x 3.86 m straight-walled competition enclosure, optionally rotated by tilt_deg."""
    ox, oy = -2.2, -3.5
    w, h = 400, 170
    img = np.full((h, w), 205, dtype=np.uint8)
    cols = np.arange(w, dtype=float) * res + ox
    rows_y = (h - np.arange(h, dtype=float)) * res + oy
    wx, wy = np.meshgrid(cols, rows_y)
    rad = np.radians(tilt_deg)
    c, s = np.cos(-rad), np.sin(-rad)
    # Transform grid cell into enclosure-local frame
    lx = wx * c - wy * s
    ly = wx * s + wy * c
    inside = (lx > -0.50) & (lx < 14.87) & (ly > -1.25) & (ly < 2.61)
    img[inside] = 254
    wall = (((np.abs(lx - (-0.50)) <= 0.03) | (np.abs(lx - 14.87) <= 0.03)) &
            (ly >= -1.28) & (ly <= 2.64))
    wall |= (((np.abs(ly - (-1.25)) <= 0.03) | (np.abs(ly - 2.61) <= 0.03)) &
             (lx >= -0.53) & (lx <= 14.90))
    img[wall] = 0
    return write_pgm_and_yaml(out_stem, img, res, (ox, oy))


class LiveFinalsWorkflowTests(unittest.TestCase):
    def test_runtime_overrides_and_skip_walk_back(self):
        base_data = build(vmax=0.95)
        base_plan, walls, cell, car = base_data

        # 1. --skip-walk-back eliminates the 3.1s return crosswalk stop and saves >4.5 seconds
        rep_full, _, _ = simulate(base_data, red_s=5.0, esc=True)
        fast_skip = apply_runtime_overrides(base_plan, skip_walk_back=True, armed=True)
        rep_skip, ev_skip, _ = simulate((fast_skip, walls, cell, car), red_s=5.0, esc=True)
        self.assertTrue(rep_skip['ok'], rep_skip)
        self.assertEqual([e[0] for e in ev_skip],
                         ['walk_out', '2', 'signal', '3', '4', '5', 'walk_back', '6'])
        self.assertIsNone(rep_skip['walk_back'])
        self.assertLess(rep_skip['seconds'], rep_full['seconds'] - 4.0)

        # 2. Micro-offsets shift physical stop locations in the expected direction
        tuned = apply_runtime_overrides(
            base_plan,
            walk_out_offset=0.06,      # stop 6 cm closer to outbound crosswalk
            signal_stop_offset=0.05,   # stop 5 cm further east (+X)
            finish_stop_offset=0.05,   # stop 5 cm deeper west (-X)
            vmax_cap=0.55,
            armed=True,
        )
        validate_plan(tuned, armed=True)
        self.assertEqual(tuned['vmax'], 0.55)
        rep_tuned, _, _ = simulate((tuned, walls, cell, car), red_s=5.0, esc=True)
        self.assertTrue(rep_tuned['ok'], rep_tuned)
        self.assertLess(rep_tuned['walk_out'], rep_full['walk_out'] - 0.03)
        self.assertGreater(rep_tuned['signal_x'], rep_full['signal_x'] + 0.03)
        self.assertLess(rep_tuned['finish_x'], rep_full['finish_x'] - 0.03)

        # 3. Out-of-box offsets are rejected before arming the vehicle
        with self.assertRaises(ValueError):
            apply_runtime_overrides(base_plan, signal_stop_offset=0.38, armed=True)
        with self.assertRaises(ValueError):
            apply_runtime_overrides(base_plan, finish_stop_offset=0.35, armed=True)

    def test_rectify_tilted_slam_map_and_build_1m_finals_course(self):
        with tempfile.TemporaryDirectory() as td:
            td = Path(td)
            raw_meta = _make_synthetic_finals_map(td / 'raw_tilted', tilt_deg=11.5)
            est_deg = estimate_wall_angle_deg(Path(raw_meta['pgm_path']), Path(raw_meta['yaml_path']))
            self.assertAlmostEqual(est_deg, 11.5, delta=0.6)

            rect_meta = rectify_map(Path(raw_meta['yaml_path']), td / 'field_live',
                                    rotate_deg=est_deg, clean_interior_unknown=True)
            post_deg = estimate_wall_angle_deg(Path(rect_meta['pgm_path']), Path(rect_meta['yaml_path']))
            self.assertAlmostEqual(post_deg, 0.0, delta=0.5)

            # Shifted crosswalk + shifted cones + 1.0m competition traffic light trigger & yellow box
            lm = default_competition_landmarks()
            lm['crosswalk'] = {'near_edge_xy': [3.95, 0.30], 'normal_deg': -22.0, 'depth_m': 0.297}
            lm['cones_xy'] = [[10.05, 0.72], [13.10, 0.72]]
            preset = make_signal_preset_1m(13.10, lane_center_y=-0.55, trigger_dist_m=1.00)
            lm['trigger_x'] = preset['trigger_x']
            lm['signal'] = preset['signal']
            # Nose at stop_x is 13.10 - (stop_x + 0.31) >= 0.40 m from light (well inside camera FOV!)
            self.assertGreaterEqual(13.10 - (lm['signal']['stop_x'] + 0.31), 0.38)
            self.assertAlmostEqual(13.10 - lm['trigger_x'], 1.00, places=3)

            res = build_live_course(Path(rect_meta['yaml_path']), lm, td / 'out',
                                    speeds=(0.55, 0.95), skip_walk_back=True)
            self.assertTrue(res['ok'], res)
            self.assertGreater(res['square_gap_m'], 0.15)
            self.assertTrue((td / 'out' / 'plan_safe.json').exists())
            self.assertTrue((td / 'out' / 'plan_fast.json').exists())
            self.assertLess(res['reports']['095']['net'], 60.0)

    @patch('car_ssh.car_exec')
    @patch('car_ssh.load_car_cfg')
    @patch('task1_live.car_console_request')
    @patch('task1_live.ensure_car_stack_on_car')
    def test_start_task1_selects_requested_plan_and_starts_base(self, ensure_stack, console, load_cfg, car_exec):
        from task1_live import start_task1_on_car
        load_cfg.return_value = ({'remote_ws': '/home/test/racecar'}, None)
        ensure_stack.return_value = {'ok': True}
        car_exec.return_value = (0, '已启动')

        result = start_task1_on_car('fast')

        self.assertTrue(result['ok'], result)
        ensure_stack.assert_called_once()
        console.assert_not_called()
        command = car_exec.call_args.args[1]
        self.assertIn('/home/test/racecar/plan_fast.json', command)
        self.assertIn('light_backend:=horizontal', command)
        self.assertIn('/home/test/racecar/field_live.yaml', command)

        result = start_task1_on_car('safe', 'field_20261031_1612')
        self.assertTrue(result['ok'], result)
        command = car_exec.call_args.args[1]
        self.assertIn('/home/test/racecar/field_20261031_1612.yaml', command)
        self.assertIn('/home/test/racecar/field_20261031_1612.pgm', command)
        self.assertIn('/home/test/racecar/yolo_traffic_light_node.py', command)
        self.assertNotIn('ros2 run racecar yolo_traffic_light_node.py', command)

    @patch('task1_live.car_console_request')
    @patch('car_ssh.load_car_cfg')
    @patch('car_ssh.car_exec')
    @patch('task1_live.ensure_car_stack_on_car')
    def test_start_task1_refuses_invalid_speed_and_base_failure(self, ensure_stack, car_exec, load_cfg, console):
        from task1_live import start_task1_on_car
        self.assertFalse(start_task1_on_car('unsafe')['ok'])
        self.assertFalse(start_task1_on_car('safe', '../field')['ok'])
        load_cfg.return_value = ({'remote_ws': '/home/test/racecar'}, None)
        car_exec.return_value = (0, '')
        ensure_stack.return_value = {'ok': False, 'error': '底盘冲突'}
        result = start_task1_on_car('safe')
        self.assertFalse(result['ok'])
        self.assertIn('底盘冲突', result['error'])

    @patch('car_ssh.car_exec')
    def test_ensure_car_stack_uses_ros_without_web_console(self, car_exec):
        from task1_live import ensure_car_stack_on_car
        car_exec.return_value = (0, '底盘、雷达和 IMU 已运行')
        result = ensure_car_stack_on_car({}, '/home/test/racecar')
        self.assertTrue(result['ok'], result)
        command = car_exec.call_args.args[1]
        self.assertIn('Run_car.launch.py', command)
        self.assertIn('[r]acecar_driver_node', command)
        self.assertNotIn('8088', command)

    @patch('car_ssh.car_upload')
    @patch('car_ssh.car_remote_ws', return_value='/home/test/racecar')
    @patch('car_ssh.load_car_cfg', return_value=({'host': 'test'}, None))
    def test_push_includes_task1_runtime_modules_and_camera_scripts(self, load_cfg, remote_ws, upload):
        from task1_live import push_live_to_car
        upload.return_value = (0, 'ok')
        with tempfile.TemporaryDirectory() as td:
            td = Path(td)
            (td / 'field.pgm').write_bytes(b'pgm')
            (td / 'field.yaml').write_text('map', encoding='utf-8')
            (td / 'plan_safe.json').write_text('{}', encoding='utf-8')
            (td / 'plan_fast.json').write_text('{}', encoding='utf-8')
            result = push_live_to_car(td / 'field.yaml', td)

        self.assertTrue(result['ok'], result)
        remote_names = {call.args[2].rsplit('/', 1)[-1] for call in upload.call_args_list}
        self.assertTrue({
            'ackermann.py', 'car_params.json', 'scan_match.py', 'task1_race.py', 'task1_ros.py',
            'yolo_traffic_light_node.py', 'task1_crosswalk.py', 'task1_signal.py',
        }.issubset(remote_names))


if __name__ == '__main__':
    unittest.main()
