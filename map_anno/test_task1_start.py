"""Regression tests for the measured start on 18 December."""
import json
import unittest

import numpy as np

from task1_race import Race, Sample
from task1_ros import validate_plan
from task1_sim import build, simulate, DESIGN, START_SURVEY
from task1_start import attach, unpack_scan


class StartTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(DESIGN.read_text())
        cls.record = json.loads(START_SURVEY.read_text())
        cls.data = build(vmax=.55)
        cls.plan = cls.data[0]

    def test_start_check_and_old_anchor(self):
        self.assertEqual(self.plan['track'][0][1:3], self.record['pose'][:2])
        self.assertEqual(self.plan['launch']['source'],self.record['source'])
        for x,y,yaw in [row[:3] for row in self.record['checks']]:
            driver = Race(self.plan)
            driver.update(Sample(0,x,y,yaw,0.))
            self.assertEqual(driver.phase,'TRACK')
        x,y,h = self.record['pose']
        driver = Race(self.plan)
        driver.update(Sample(0,x+.071,y,h,0.))
        self.assertEqual(driver.phase,'TRACK')
        legacy = Race(build(vmax=.55,start_survey=None)[0])
        legacy.update(Sample(0,x,y,h,0.))
        self.assertEqual(legacy.phase,'TRACK')

    def test_no_free_space_without_evidence(self):
        points = np.array([[.1,.98],[.3,.98],[.55,.96],[2.,.98]])
        record = dict(self.record,ranges_mm=[0]*360)
        cfg,walls = attach(self.cfg,points,.05,record)
        self.assertEqual(cfg['launch']['updated_cells'],0)
        np.testing.assert_equal(points,walls[:len(points)])
        self.assertEqual(cfg['knots_txy'][1][1:],self.cfg['knots_txy'][0][1:])
        self.assertFalse(cfg['calibrated'])

    def test_wrong_field_direction_or_invalid_data(self):
        for change in (dict(pgm_sha256='wrong'),dict(pose=[.7,.98,0]),
                       dict(pose=[-.05,.98,.2]),dict(ranges_mm=[0]*359)):
            with self.assertRaises(ValueError):
                attach(self.cfg,self.data[1],.05,dict(self.record,**change))
        with self.assertRaises(ValueError):
            unpack_scan(b'wrong format')

    def test_measured_lap(self):
        validate_plan(self.plan)
        validate_plan(self.plan,True)
        result,events,trace = simulate(build(vmax=1.10))
        self.assertTrue(result['ok'])
        self.assertEqual([e[0] for e in events],['walk_out','2','signal','3','4','5','walk_back','6'])
        self.assertEqual(trace[-1][4],0.)
        self.assertGreater(result['s'],32.9)
