import json
import math
from pathlib import Path
import shutil
import tempfile
import unittest

import numpy as np

import ackermann
import task1_training as plan
import task1_tracking as tracking


class TestOfflineLine(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg, cls.walls, cls.res = plan.field_data()
        cls.car = ackermann.load_params()
        cls.s, cls.xy, cls.h, cls.k = plan.course(cls.cfg["knots_txy"])

    def test_checkpoints_and_stops(self):
        report = plan.analyze()
        self.assertEqual(report["mode"], "offline_only")
        self.assertGreater(report["min_gap_m"], .08)
        self.assertGreater(report["min_radius_m"], 1.)
        self.assertLess(report["distance_m"], 34)
        gates = report["gates"]
        self.assertEqual(list(gates), ["walk_out", "2", "signal", "3", "4", "5", "walk_back", "6"])
        self.assertTrue(np.all(np.diff([row[0] for row in gates.values()]) > 0))
        for name in report["holds"]:
            self.assertEqual(gates[name][6], 0)
        self.assertIn("green", report["holds"]["signal"])

    def test_no_shortcut_or_missing_stop_zone(self):
        with self.assertRaisesRegex(ValueError, "gate"):
            plan.checkpoints(self.cfg, self.xy[:1000], self.h[:1000], self.car)
        bad = dict(self.cfg, finish={"box_x": [2, 3], "box_y": [-1, 1]})
        with self.assertRaisesRegex(ValueError, "box"):
            plan.checkpoints(bad, self.xy, self.h, self.car)

    def test_candidate_leaves_baseline_and_gates_unchanged(self):
        candidate = plan.analyze(candidate=True)
        baseline = plan.analyze()
        self.assertEqual(baseline['start_xy_m'], [.31, .976])
        self.assertEqual(candidate['start_xy_m'], [.435, 1.003])
        self.assertEqual(candidate['map_sha256'], baseline['map_sha256'])
        self.assertEqual(list(candidate['gates']), list(baseline['gates']))
        self.assertEqual(candidate['holds'], baseline['holds'])
        self.assertGreater(candidate['min_gap_m'], .08)
        self.assertEqual(plan.field_data()[0], self.cfg)

    def test_tracking_grid_and_one_regression_case(self):
        cases = list(tracking.scenarios())
        self.assertEqual(len(cases), 32)
        self.assertEqual(len({tuple(c.values()) for c in cases}), len(cases))
        grid = tracking.Grid(plan.FIELD)
        self.assertEqual(grid.clearance(-1e3, 0.), 0.)
        result, = tracking.evaluate(candidate=True, cases=cases[:1])
        self.assertEqual(result['line'], 'candidate')
        self.assertEqual(result['verdict'], 'OK')
        self.assertTrue(result['done'])

    def test_speed_limits_and_braking(self):
        _, stops = plan.checkpoints(self.cfg, self.xy, self.h, self.car)
        v = plan.speed_profile(self.s, self.k, stops, self.car, .5)
        self.assertTrue(np.all(v[stops] == 0))
        self.assertLessEqual(max(v), self.car["v_max"])
        a = np.diff(v**2)/(2*np.diff(self.s))
        self.assertGreaterEqual(min(a), -self.car["max_decel"]-1e-7)
        self.assertLessEqual(max(a), .5+1e-7)
        self.assertLessEqual(max(v**2 * abs(self.k)), self.car["max_lateral_accel"] + 1e-7)
        rate = np.abs(np.diff(self.k)/np.diff(self.s)) * np.maximum(v[1:], v[:-1])
        self.assertLessEqual(max(rate), self.car["steer_rate_max"]*self.car["curvature_per_cmd"]+1e-7)

    def test_short_leg_cannot_reach_cruise(self):
        s = np.linspace(0, .2, 21)
        v = plan.speed_profile(s, np.zeros_like(s), [0, 20], self.car, .5)
        self.assertAlmostEqual(max(v), math.sqrt(.1))
        with self.assertRaises(ValueError):
            plan.speed_profile(s, np.zeros_like(s), [0, 19, 20], self.car, .5)

    def test_corner_and_rear_hit(self):
        xy = np.array([[0., 0.], [.005, 0.]])
        for h, point in [([1., 0.], [.30, .18]), ([0., 1.], [.18, -.2])]:
            gaps = plan.footprint_clearance(xy, np.array([h, h]), np.array([point]), .05, self.car)
            self.assertLess(min(gaps), 0)

    def test_wrong_map_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "field.json"
            shutil.copy(plan.FIELD, path)
            path.with_suffix(".pgm").write_bytes(b"P5")
            with self.assertRaisesRegex(ValueError, "map"):
                plan.field_data(path)


if __name__ == '__main__':
    unittest.main()
