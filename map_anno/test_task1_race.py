import json
import math
import unittest
from types import SimpleNamespace

import numpy as np

from task1_lidar import scan_points, supported_cells
from task1_line import grid_clearance
from task1_race import Race, Sample, Command, stripe_gap, inside_box
from task1_ros import FastImuScanLocalizer, validate_plan, decode_scan, SpeedGovernor, light_evidence
from task1_training import FIELD
from task1_sim import build, simulate


class RaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = build()
        cls.plan = cls.data[0]

    def at(self,i=0,t=0.,**kwargs):
        _,x,y,h = self.plan['track'][i][:4]
        return Sample(t,x,y,h,0.,**kwargs)

    def test_plan_geometry_for_both_modes(self):
        for armed in (False, True):
            validate_plan(self.plan,armed)
            with self.assertRaises(ValueError):
                validate_plan(dict(self.plan,track=self.plan['track'][::10]),armed)
            with self.assertRaises(ValueError):
                validate_plan(dict(self.plan,imu_yaw_sign=0),armed)

    def test_projection_does_not_skip_a_cone_or_regress(self):
        d = Race(self.plan)
        d.s, d.index = 10.17, 1
        # Two v2 observations that previously produced 0.85 and 0.81 m jumps.
        for t,x,y in ((.05,9.846,.324),(.08,9.87,.35)):
            old = d.s
            cmd = d.update(Sample(t,x,y,.6,1.11))
            self.assertGreater(cmd.v,0)
            self.assertTrue(old <= d.s <= old+.13)
            self.assertEqual(d.index,1)
        old = d.s
        d.update(self.at(0,.13))
        self.assertEqual(d.s,old)

    def test_scan_geometry_gyro_direction_and_exposure_interpolation(self):
        loc = FastImuScanLocalizer(FIELD.with_suffix('.pgm'),FIELD.with_suffix('.yaml'),
                                   self.plan['track'][0][1:4],imu_yaw_sign=-1.)
        for i in range(30):
            loc.on_imu(i*.01,i*.01,.02)
        loc.on_imu(.30,.30,1.02)
        loc.on_imu(.31,.31,1.02)
        loc.on_imu(.30,.32,1.02)
        self.assertAlmostEqual(loc.imu_yaw,-.015)
        self.assertAlmostEqual(loc._imu_at_ros(.305),-.010)
        for n in (310,448,449,450,451,452,551):
            x,y = loc._extract_beams(0.,2*math.pi/n,[1.]*n,1,.1,1.)
            self.assertEqual(x.shape,(1,n))
            self.assertAlmostEqual(x[0,0],1.07*math.cos(.05),places=5)
            self.assertAlmostEqual(y[0,0],1.07*math.sin(.05),places=5)
        loc.mono_pose_hist.extend([(1.,0.,0.,math.pi-.05),(1.1,.05,0.,-math.pi+.05)])
        x,y,h = loc.pose_at_mono(1.05)
        self.assertAlmostEqual(x,.025)
        self.assertAlmostEqual(abs(h),math.pi)
        self.assertIsNone(loc.pose_at_mono(.99))

    def test_speed_governor_pulse_and_reset(self):
        gov = SpeedGovernor()
        for i in range(40):
            self.assertLessEqual(gov.step(.48,0.,i*.05),.46)
        self.assertEqual(gov.step(.43,1.35,2.),.25)
        self.assertEqual(gov.step(0.,.8,2.05),0.)
        self.assertEqual(gov.step(.42,0.,2.1),.45)

    def test_delayed_esc_and_box_geometry(self):
        for bias in (-1,0,1):
            report, events, trace = simulate(self.data,esc=True,pwm_bias=bias)
            self.assertTrue(report['ok'],report)
            self.assertEqual(len(events),8)
            self.assertLess(report['peak'],.65)
            self.assertEqual(trace[-1][4],0.)

    def wait_at(self,label):
        d = Race(self.plan)
        d.index = [e[0] for e in d.events].index(label)
        d.s = d.events[d.index][1]
        idx = min(range(len(d.ss)),key=lambda j:abs(d.ss[j]-d.s))
        d.phase,d.coast,d.last = 'COAST',0.,self.at(idx)
        return d,idx

    def test_early_release_recovers_in_each_direction(self):
        for name in ('signal', '6', 'walk_out', 'walk_back'):
            with self.subTest(name=name):
                driver, i = self.wait_at(name)
                # Monotone progress may already have reached the station.
                j = min(range(i), key=lambda k: abs(driver.ss[k]-driver.s+.35))
                driver.update(self.at(j, .05))
                cmd = driver.update(self.at(j, .20))
                self.assertEqual(driver.phase, 'CREEP')
                self.assertTrue(0 < cmd.v < .32)
                self.assertNotIn(name, driver.stops)
                self.assertIsNone(driver.still)
                self.assertFalse(driver.log)
                driver.update(self.at(i, 1.))
                driver.update(self.at(i, 1.1))
                self.assertEqual(driver.phase, 'HOLD')
                self.assertEqual(driver.stops[name]['held'], 0.)
                if not name.startswith('walk'):
                    self.assertTrue(driver.stops[name]['inside'])

    def test_signal_velocity_spike_and_time_before_creep_do_not_release(self):
        driver, i = self.wait_at('signal')
        driver.phase = 'TRACK'
        driver.s -= .7
        # Recorded tick intervals include several samples of the same scan.
        for t,speed in ((.302,.459),(.319,.459),(.405,.422),(.421,.422),
                        (.501,.804),(.521,.804),(.635,1.065),(.705,.63)):
            cmd = driver.update(Sample(t,11.972,-.375,-.49,speed))
            self.assertGreater(cmd.v, 0.)
        driver.phase, driver.coast = 'COAST', .75
        for t in (.8, .95):
            driver.update(Sample(t,11.972,-.375,-.49,0.))
        self.assertEqual(driver.phase,'CREEP')
        driver.update(self.at(i, 13.9))
        driver.update(self.at(i, 14.6))
        self.assertEqual(driver.phase,'HOLD')
        self.assertFalse(driver.log)

    def test_neutral_brakes_and_trim_bypasses_launch(self):
        gov = SpeedGovernor()
        for tick in range(20):
            self.assertEqual(gov.step(0., .15, .05*tick), 0.)
        self.assertEqual(gov.step(.445, .85, .95), .25)
        self.assertEqual(gov.step(.26,0.,1.), .47)
        self.assertTrue(.36 <= gov.step(.9, .94, 1.05) <= .50)
        for j in range(30):
            self.assertLessEqual(gov.step(.9,.5,1.1+.05*j), .50)

    def test_nominal_lap_single_stops_and_smooth_cruise(self):
        data = build(vmax=1.20)
        for esc in (False, True):
            report, events, trace = simulate(data, 5., esc=esc)
            self.assertTrue(report['ok'], report)
            self.assertEqual(len(events), 8)
            phases = [row[-1] for row in trace]
            self.assertNotIn('CREEP', phases)
            self.assertEqual(sum(a != b and b == 'COAST' for a,b in zip(phases,phases[1:])), 4)
            governor = SpeedGovernor()
            previous = None
            for i,row in enumerate(trace):
                t,_,_,_,_,_,_,target,steer,phase = row
                # Use exactly the sensor lag applied by simulate().
                measured = trace[max(0, i-(3 if esc else 0))][4]
                if measured < .06 or phase in ('HOLD','DONE'):
                    self.assertEqual(steer, 0., row)
                if esc:
                    pwm = round(100*governor.step(target, measured, t))
                    if phase == 'TRACK' and target > 0:
                        self.assertGreater(pwm, 25, row)
                        if previous is not None:
                            self.assertLess(abs(pwm-previous), 10, row)
                        previous = pwm
                    else:
                        previous = None
            for station in (5.,10.2,15.,26.6):
                self.assertLess(next(r[4] for r in trace if r[5]>=station), .48)

    def test_cruise_feedback_and_lateral_thresholds_are_continuous(self):
        gov = SpeedGovernor()
        for tick in range(40):
            self.assertTrue(.36 <= gov.step(.90, .90 + (.045 if tick%2 else -.015), .05*tick) <= .50)
        driver = Race(build(vmax=1.20)[0])
        i = min(range(len(driver.ss)), key=lambda j:abs(driver.ss[j]-7.9))
        station,x,y,h = driver.track[i][:4]
        driver.index,driver.s,driver.v_cmd = 1,station,1.20
        for error in (.055, .09):
            values = []
            for j in range(10):
                offset = error + (.002 if j%2 else -.002)
                p = Sample(.05*j+error*20, x-offset*math.sin(h), y+offset*math.cos(h), h, .85)
                values.append(driver.update(p).v)
            self.assertLess(max(values)-min(values), .05, values)

    def test_compliant_real_stops_are_latched_without_dry_steering(self):
        for label,x,y,deg in (('walk_out',2.74,.61,-23.9), ('walk_back',4.13,-.15,158.7),
                              ('signal',12.579,-.551,-14.3), ('6',.22,.01,178.7)):
            driver,_ = self.wait_at(label)
            for tick in range(7):
                # A scan correction can briefly put the rear back over the edge.
                jitter = .015 if label == '6' and tick%2 else 0.
                p = Sample(.05*tick,x+jitter,y,math.radians(deg),0.)
                self.assertEqual(driver.update(p), Command())
                self.assertEqual(driver.phase,'HOLD', label)
            self.assertAlmostEqual(driver.still,0.)

    def test_stalled_trim_is_bounded_even_with_lateral_jitter(self):
        driver,_ = self.wait_at('6')
        pulses = 0
        for tick in range(100):
            phase = driver.phase
            cmd = driver.update(Sample(.05*tick,.28,.01*(-1)**tick,math.pi,0.))
            self.assertEqual(cmd.steer, 0.)
            pulses += phase != 'CREEP' and driver.phase == 'CREEP'
        self.assertEqual(pulses, 2)
        self.assertTrue(driver.finished)
        self.assertFalse(driver.stops['6']['inside'])

    def test_fast_plan_esc_entries_and_stops(self):
        fast = build(vmax=.90)
        validate_plan(fast[0],True)
        report, events, trace = simulate(fast, red_s=5., esc=True)
        self.assertTrue(report['ok'],report)
        self.assertLess(report['peak'],.92)
        self.assertGreater(report['peak'],.8)
        self.assertLess(report['seconds'],70.)
        self.assertAlmostEqual(report['signal_x'],12.60,delta=.03)
        self.assertAlmostEqual(report['finish_x'],.20,delta=.025)
        # Cone 5 lies on the open return arc. Check its own speed limit.
        self.assertLess(next(row[4] for row in trace if row[5]>=22.76),.78)
        for station in (2.44,5.30,10.32,13.12,16.23,26.72,28.55,32.52):
            speed = next(row[4] for row in trace if row[5]>=station)
            self.assertTrue(.42 <= speed <= .46, (station,speed))

    def test_v5_real_course_neutral_and_entry_envelopes(self):
        data = build(vmax=1.20)
        plan = data[0]
        self.assertEqual(plan['stop_body'][:2], [.31,.27])
        self.assertEqual(plan['finish']['box_x'], [-.30,.50])
        for start,end in ((5.,6.30),(10.2,14.1),(15.,16.8),(26.6,28.8)):
            self.assertLessEqual(max(r[5] for r in plan['track'] if start <= r[0] <= end), .445)
        for lag,coast,bias,pose in ((.10,0.,0.,0.),(.16,.10,1.,-.015),(.16,-.085,-1.,.015)):
            r,events,trace = simulate(data,5.,esc=True,lag=lag,coast_bias=coast,
                                      pwm_bias=bias,pose_bias=pose)
            self.assertTrue(r['ok'] and r['boxes'] and r['gap']>0.,r)
            self.assertEqual(len(events),8)
            self.assertEqual(r['under_60'], r['seconds'] < 60.)
            for name in ('walk_out','walk_back'):
                self.assertTrue(.15 < r[name] <= .32,r)
            gov = SpeedGovernor()
            for t,_,_,_,v,_,_,target,_,phase in trace:
                out = gov.step(target,v,t)
                self.assertTrue(0 <= out <= .55)
                if phase in ('COAST','HOLD','DONE'):
                    self.assertEqual(out,0.)
                if phase == 'CREEP':
                    self.assertEqual(out,.47)

    def test_visible_red_has_priority_over_timeout_and_two_green_frames_release(self):
        d,i = self.wait_at('signal')
        for j in range(1,231):
            d.update(self.at(i,j*.05,light='RED',frame=j))
        d.update(self.at(i,11.55,light='UNKNOWN',frame=231))
        self.assertEqual(d.phase,'HOLD')
        d.update(self.at(i,11.60,light='GREEN',frame=232))
        d.update(self.at(i,11.65,light='GREEN',frame=232))
        self.assertEqual(d.phase,'HOLD')
        d.update(self.at(i,11.70,light='GREEN',frame=233))
        self.assertEqual(d.stops['signal']['release'],'green')

    def test_v4_turn_speed_spike_does_not_start_coast(self):
        d = Race(build(vmax=1.20)[0])
        d.index, d.s = 2, 12.72
        for t,x,y,h,v in ((.302,11.275,.181,-1.103,.894),(.344,11.291,.151,-1.089,.894),
                          (.403,11.318,.110,-1.080,.944),(.441,11.335,.078,-1.065,.944),
                          (.504,11.368,-.051,-1.064,1.068),(.541,11.386,-.083,-1.051,1.068),
                          (.611,11.428,-.155,-1.046,1.196),(.645,11.447,-.186,-1.036,1.196)):
            self.assertEqual(d.update(Sample(t,x,y,h,v)).v,.445)
        self.assertEqual(d.phase,'TRACK')

    def test_trim_times_out_even_if_speed_feedback_is_late(self):
        d,i = self.wait_at('6')
        p = Sample(0.,.34,.09,math.pi,0.)
        d.update(p)
        d.update(Sample(.15,p.x,p.y,p.yaw,0.))
        self.assertEqual(d.phase,'CREEP')
        self.assertEqual(d.update(Sample(.50,p.x,p.y,p.yaw,0.)).v,0.)
        self.assertEqual(d.phase,'COAST')
        self.assertIsNone(d.still)

    def test_unknown_light_is_not_a_valid_simulated_lap(self):
        result, events, _ = simulate(self.data, light_visible=False)
        self.assertEqual(len(events), 8)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "unverified_light")
        self.assertEqual(result["wait"], 0.)

    def test_signal_timeout_resumes_once(self):
        driver,i = self.wait_at('signal')
        for j in range(1,212):
            cmd = driver.update(self.at(i,.05*j,light='UNKNOWN',frame=j))
            self.assertEqual(cmd,Command())
        self.assertEqual(driver.stops['signal']['release'],'timeout')
        self.assertEqual(driver.phase,'TRACK')
        self.assertGreater(driver.update(self.at(i,10.60)).v,0.)
        self.assertEqual(len(driver.log),1)

    def test_green_needs_distinct_frames_and_waits_if_red_missed(self):
        d,i = self.wait_at('signal')
        for j in range(1,65):
            self.assertEqual(d.update(self.at(i,j*.05,light='GREEN',frame=j)),Command())
        self.assertEqual(d.phase,'HOLD')
        d,i = self.wait_at('signal')
        d.update(self.at(i,.05,light='RED',frame=1))
        for j in range(2,21):
            d.update(self.at(i,j*.05,light='GREEN',frame=2))
        self.assertEqual(d.phase,'HOLD')
        for j in range(21,28):
            d.update(self.at(i,j*.05,light='UNKNOWN' if j==21 else 'GREEN',frame=j))
        self.assertEqual(d.log[0][0],'signal')

    def test_camera_stale_duplicate_and_future(self):
        for captured,seq in ((.1,10),(1.,9),(1.1,11)):
            with self.assertRaises(ValueError):
                light_evidence(json.dumps(dict(captured=captured,sequence=seq,light='GREEN')),1.,9)

    def test_walk_resets_after_motion(self):
        d,i = self.wait_at('walk_back')
        for j in range(1,103):
            p = self.at(i,j*.05)
            if j==50:
                p = Sample(p.t,p.x,p.y,p.yaw,.04)
            d.update(p)
        self.assertFalse(d.log)
        self.assertAlmostEqual(stripe_gap(p,self.plan['crosswalk'],self.plan['body'],False),.3,delta=.04)
        for j in range(103,118):
            d.update(self.at(i,j*.05))
        self.assertEqual(d.log[0][0],'walk_back')

    def test_ground_lines_and_footprint(self):
        p = Sample(0,.32,.10,math.pi,0.)
        self.assertFalse(inside_box(p,self.plan['finish'],self.plan['body']))
        self.assertTrue(inside_box(self.at(-1),self.plan['finish'],self.plan['body']))
        for heading in (0,math.pi/4):
            h = np.array([[math.cos(heading),math.sin(heading)]])
            walls = np.array([h[0]*.41])
            gap = grid_clearance(np.zeros((1,2)),h,walls,.05,self.data[3])
            self.assertAlmostEqual(gap[0],.1-.025*np.abs(h).sum(),places=5)

    def test_measured_beam_geometry_and_dropouts(self):
        frames = [[0.,2*math.pi/n,'laser_link',[1000]*(n+2)] for n in (448,449,450,451,451,450,448)]
        frames[0][-1][1] = 7000
        data = scan_points(frames)
        self.assertAlmostEqual(data[0,0],1.07)
        self.assertAlmostEqual(np.linalg.norm(data[1]-[.07,0]),1.)
        for row in frames[:4]:
            row[-1][0]=0
        self.assertEqual(len(scan_points(frames)),len(data)-1)
        frames[2][2]='wrong_frame'
        with self.assertRaises(ValueError):
            scan_points(frames)
        r=dict(accepted=True,signed_m=.5)
        self.assertEqual(len(supported_cells([r,r],[data,data])),0)

    def test_scan_geometry(self):
        msg=SimpleNamespace(header=SimpleNamespace(frame_id='laser_link'),range_min=.05,
                            range_max=8.,ranges=[2.]*360,angle_min=0.,angle_increment=math.pi/180)
        self.assertEqual(len(decode_scan(msg)),360)
        msg.ranges[:60]=[float('inf')]*60
        with self.assertRaises(ValueError):
            decode_scan(msg)

    def test_legacy_complete_lap_and_long_red(self):
        fast = build(vmax=1.10, start_survey=None)
        short,events,trace = simulate(fast)
        long = simulate(fast,red_s=10.)[0]
        self.assertEqual([e[0] for e in events],['walk_out','2','signal','3','4','5','walk_back','6'])
        self.assertTrue(short['ok'] and long['ok'])
        self.assertGreaterEqual(short['peak'],.75)
        self.assertLessEqual(short['peak'],fast[0]['vmax'])
        self.assertGreater(long['seconds']-short['seconds'],4.4)
        self.assertTrue(all(r[7]>=0 for r in trace))
        self.assertTrue(any(r[9]=='COAST' and r[7]==0 and abs(r[8])>.1 for r in trace))
        self.assertEqual(trace[-1][4],0.)


if __name__=='__main__':
    unittest.main()
