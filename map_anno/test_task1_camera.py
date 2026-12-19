"""No ROS or camera access. Synthetic projection and recorded-path controller tests."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'car'))
import task1_crosswalk as vision
from task1_signal import signal
from task1_race import Race, Sample, WalkFrame, stripe_gap, walk_shift
from task1_ros import camera_evidence, walk_in_map
from task1_sim import build, simulate


def scene(distance=1., paper_count=3, scale=1., paper=(.297,.105,.105)):
    w,h = int(640*scale),int(480*scale)
    image = np.full((h,w,3), (98,151,185), dtype=np.uint8)
    # A fixed camera looking slightly upward, with the lens behind the nose.
    def project(x,y):
        return (round(w*(.5-.66*y/(x+.08))), round(h*(.26+.19/(x+.08))))
    length,breadth,gap=paper
    b=breadth/2
    for j in range(paper_count):
        y=(j-(paper_count-1)*.5)*(breadth+gap)
        corners = [project(distance+x,y+v) for x,v in
                   ((0,b),(length,b),(length,-b),(0,-b))]
        cv2.fillConvexPoly(image,np.array(corners), (240,240,240))
    return image


class CameraTest(unittest.TestCase):
    def test_horizontal_lamps_need_saturated_halo_and_intact_fixture(self):
        def fixture(red=False,green=False):
            frame = np.full((288,384,3),65,np.uint8)
            for x,bgr,on in ((96,(25,27,155),red),(156,(32,105,170),False),
                             (216,(52,118,25),green)):
                if on:
                    bgr=(28,28,248) if x==96 else (154,246,37)
                cv2.circle(frame,(x,66),14,bgr,-1)
                if on:
                    cv2.circle(frame,(x,66),8,(245,245,245),-1)
            return frame
        self.assertEqual(signal(fixture(red=True)), 'RED')
        self.assertEqual(signal(fixture(green=True)), 'GREEN')
        self.assertEqual(signal(fixture(True,True)), 'UNKNOWN')
        self.assertEqual(signal(fixture()), 'UNKNOWN')
        for clip in (94, 99, 103):
            self.assertEqual(signal(fixture(green=True)[:,clip:]), 'GREEN')
            self.assertEqual(signal(fixture(red=True)[:,clip:]), 'RED')
            self.assertEqual(signal(fixture(True,True)[:,clip:]), 'UNKNOWN')
            missing = fixture(green=True)
            missing[:,:120] = 50
            self.assertEqual(signal(missing[:,clip:]), 'UNKNOWN')
        self.assertEqual(signal(fixture(green=True)[:,115:]), 'UNKNOWN')
        self.assertEqual(signal(scene()), 'UNKNOWN')

    def test_red_bloom_dark_housing_and_dim_inactive_lens(self):
        im = np.full((288,384,3),40,np.uint8)
        cv2.circle(im,(160,65),15,(25,92,162),-1)
        cv2.circle(im,(224,65),15,(35,48,12),-1)
        cv2.circle(im,(96,65),15,(30,30,242),-1)
        cv2.circle(im,(96,65),10,(255,255,255),-1)
        cv2.circle(im,(127,65),12,(73,76,227),-1)
        self.assertEqual(signal(im),'RED')
        im[:,200:] = 0
        self.assertEqual(signal(im),'UNKNOWN')

    def test_top_clipped_lamps_resolve_red_and_green_without_false_release(self):
        def top_fixture(red=False, green=False, cut_px=15):
            full = np.full((288, 384, 3), 42, np.uint8)
            for x, bgr, on in ((92, (24, 26, 138), red),
                               (156, (25, 110, 185), False),
                               (220, (42, 118, 28), green)):
                if on:
                    bgr = (24, 24, 248) if x == 92 else (130, 248, 35)
                cv2.circle(full, (x, 22), 16, bgr, -1)
                if on:
                    cv2.circle(full, (x, 22), 10, (248, 248, 248), -1)
            out = np.full_like(full, 42)
            out[:-cut_px] = full[cut_px:]
            return out
        for cut in (12, 16, 20):
            self.assertEqual(signal(top_fixture(red=True, cut_px=cut)), 'RED')
            self.assertEqual(signal(top_fixture(green=True, cut_px=cut)), 'GREEN')
            self.assertEqual(signal(top_fixture(red=True, green=True, cut_px=cut)), 'UNKNOWN')
            self.assertEqual(signal(top_fixture(cut_px=cut)), 'UNKNOWN')

    def test_bounded_diagnostics_wait_for_light_approach(self):
        modules={'rclpy':SimpleNamespace(), 'rclpy.node':SimpleNamespace(Node=object),
                 'std_msgs':SimpleNamespace(), 'std_msgs.msg':SimpleNamespace(String=SimpleNamespace)}
        with patch.dict(sys.modules, modules):
            from yolo_traffic_light_node import SignalDiagnostics
        with tempfile.TemporaryDirectory() as td:
            diag = SignalDiagnostics(td,SimpleNamespace(warn=self.fail))
            diag.offer(scene(),1,1.,'UNKNOWN')
            self.assertIsNone(diag.pending)
            diag.status(SimpleNamespace(data=json.dumps(dict(next_event='signal',x=12.))))
            for j in range(12):
                diag.offer(scene(),j,2.*j,'UNKNOWN')
                diag.pending.result(timeout=2.)
            diag.worker.shutdown()
            self.assertEqual(len(list(Path(td).glob('*.jpg'))),8)

    def test_bright_floor_does_not_join_white_strips(self):
        image=scene()
        image[image[:,:,0]<200]=(205,220,218)
        self.assertEqual(vision.detect(image)['count'],3)

    def test_central_row_and_empty_scene(self):
        frame=scene()
        d=vision.detect(frame)
        self.assertEqual(d['count'],3)
        self.assertTrue(all(y<.55 for x,y in d['near_uv']))
        self.assertEqual(d['points'],[])
        for frame in (scene(paper_count=2),scene(paper_count=0),np.full_like(frame,255)):
            self.assertEqual(vision.detect(frame)['count'],0)

    def test_metric_calibration_and_resize(self):
        config=vision.calibrate(scene(),scene(.8))
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'ground.json'
            path.write_text(json.dumps(config))
            config=vision.load_calibration(path)
        for scale in (1.,.6):
            d=vision.detect(scene(.94,scale=scale),config)
            np.testing.assert_allclose(d['points'],[[.94,.21],[.94,0],[.94,-.21]],atol=.025)
        with self.assertRaises(ValueError):
            vision.detect(cv2.resize(scene(),(640,360)),config)
        for bad in (scene(.80),scene(1.20),scene(1.0,2)):
            with self.assertRaises(ValueError):
                vision.calibrate(bad,scene(.80))

    def test_measured_training_papers_and_out_of_band_detection(self):
        paper=(.39,.108,.12)
        close=scene(.55,paper=paper)
        far=scene(1.,paper_count=5,paper=paper)
        config=vision.calibrate(far,close,distances=(1.,.55),depth=.39,pitch=.228)
        self.assertEqual(vision.detect(close,config)['points'],[])
        observed=vision.detect(scene(.93,paper=paper),config)['points']
        np.testing.assert_allclose(observed,[[.93,.228],[.93,0.],[.93,-.228]],atol=.025)

    def test_tape_edges_ignore_paper_length_and_never_fit_the_check_pose(self):
        far,near=scene(1.),scene(.55)
        check=scene(.85,paper=(.39,.105,.105))
        def fit(frames):
            return vision.calibrate_edges([far]*2,[near]*2,frames,(1.,.55),.85,.21)
        cfg=fit([check]*2)
        other=fit([scene(.86)])
        self.assertEqual(cfg['matrix'],other['matrix'])
        self.assertNotEqual(cfg['check_max_m'],other['check_max_m'])
        self.assertLess(cfg['check_max_m'],.02)
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'edges.json'
            p.write_text(json.dumps(cfg))
            saved=vision.load_calibration(p)
            self.assertEqual(vision.detect(scene(1.17),saved)['points'],[])
            np.testing.assert_allclose(vision.detect(check,saved)['points'],
                                       [[.85,.21],[.85,0.],[.85,-.21]],atol=.02)
            p.write_text(json.dumps(dict(cfg,fit_max_m=.06)))
            with self.assertRaises(ValueError):
                vision.load_calibration(p)
        # One moved frame cannot be hidden by good repeats.
        for bad in ([],[check,check,scene(.97)],[near],[scene(.85,scale=.6)]):
            with self.assertRaises(ValueError):
                fit(bad)

    def test_sync_and_projection(self):
        obs={'sequence':1,'captured':5.,'light':'GREEN','walk':{'count':3,
            'points':[[1.,.21],[1.,0.],[1.,-.21]]}}
        _,seq,ts,n,points=camera_evidence(json.dumps(obs),5.2)
        mapped=walk_in_map(seq,ts,n,points,(2.,3.,math.pi/2),.31)
        np.testing.assert_allclose(mapped.points,[[1.79,4.31],[2.,4.31],[2.21,4.31]])
        self.assertEqual(mapped.capture_pose,(2.,3.,math.pi/2))
        for bad in ([[float('nan'),.1]],[[1,999]],[[1,0]]*4):
            obs['walk']['points']=bad
            with self.assertRaises(ValueError):
                camera_evidence(json.dumps(obs),5.2)
        with self.assertRaises(ValueError):
            camera_evidence(json.dumps(obs),5.5)

    def test_single_reader_processes_each_frame_once_and_never_replays_green(self):
        modules={'rclpy':SimpleNamespace(), 'rclpy.node':SimpleNamespace(Node=object),
                 'std_msgs':SimpleNamespace(), 'std_msgs.msg':SimpleNamespace(String=SimpleNamespace)}
        with patch.dict(sys.modules,modules):
            import yolo_traffic_light_node as camera
        # Exercise the callback only. Construction would open the live device.
        n=object.__new__(camera.YoloTrafficLightNode)
        n._stopped=False
        n.reader=SimpleNamespace()
        n.get_logger=lambda:SimpleNamespace(info=lambda *a:None,debug=lambda *a:None)
        n.image_publisher=n.walk_calibration=n.publisher=None
        n.last_sequence=-1
        n.next_infer_time=n.heartbeat_period=0.
        n.infer_interval=.04
        n.current_state='UNKNOWN'
        n.last_published=n.candidate_state=None
        n.candidate_count=0
        n.confirm_frames={'RED':2,'GREEN':3,'UNKNOWN':5}
        frames=[]
        n.frame_pub=SimpleNamespace(publish=lambda m:frames.append(json.loads(m.data)))
        for seq,color in enumerate(['RED']*2+['GREEN']*3+['UNKNOWN']):
            now=2.+seq*.1
            n.reader.latest=lambda:(seq,scene(),now-.02)
            n.horizontal=lambda im:color
            with patch.object(camera.time,'monotonic',return_value=now):
                n.on_timer()
                n.on_timer()
        self.assertEqual([f['light'] for f in frames],
                         ['UNKNOWN','RED','UNKNOWN','UNKNOWN','GREEN','UNKNOWN'])
        self.assertEqual([f['raw_light'] for f in frames],['RED']*2+['GREEN']*3+['UNKNOWN'])
        self.assertTrue(all(f['walk']['count']==3 for f in frames))
        self.assertEqual([f['sequence'] for f in frames],list(range(6)))


class WalkTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data=build(vmax=1.10)
        cls.plan=cls.data[0]
        cls.trace=simulate(cls.data)[2]

    def points(self,shift,out):
        mark=self.plan['crosswalk']
        x,y=mark['near_edge_xy']
        a=math.radians(mark['normal_deg'])
        u=shift if out else mark['depth_m']-shift
        return tuple((x+u*math.cos(a)-v*math.sin(a),y+u*math.sin(a)+v*math.cos(a))
                     for v in (-.21,0,.21))

    def test_edge_direction_and_spurious_row(self):
        for out in (True,False):
            mark=self.plan['crosswalk']
            pts=self.points(.07,out)
            self.assertAlmostEqual(walk_shift(pts,mark,out),.07)
            self.assertIsNone(walk_shift(pts[:2],mark,out))
            self.assertIsNone(walk_shift((pts[0],)*3,mark,out))
            self.assertIsNone(walk_shift(pts[:2]+self.points(.2,out)[2:],mark,out))

    def test_approach_gate_uses_camera_pose_before_delivery_delay(self):
        mark = self.plan['crosswalk']
        x,y = mark['near_edge_xy']
        h = math.radians(mark['normal_deg'])
        def pose(gap):
            advance = gap + self.plan['body'][0]
            return x-advance*math.cos(h),y-advance*math.sin(h),h
        driver = Race(self.plan)
        for seq,gap in enumerate((.91,.865,.82)):
            t = 1.+seq*.1
            frame = WalkFrame(seq,t,3,self.points(.06,True),pose(gap))
            driver._observe_walk(Sample(t+.10,*pose(gap-.045),.45,walk=frame),'walk_out')
        self.assertAlmostEqual(driver.walk_status['walk_out']['shift_m'],.06)

    def test_only_fresh_consistent_frames_before_coasting(self):
        nominal_coast=next(r[0] for r in self.trace if r[-1]=='COAST')
        for kind in ('ok','repeated','jitter','outlier','stale','uncalibrated','late'):
            d=Race(self.plan)
            for i,(t,x,y,h,v,*rest) in enumerate(self.trace):
                if t>nominal_coast+.85:
                    break
                shift={'jitter':.07*(-1)**i,'outlier':.17}.get(kind,.055)
                pts=() if kind=='uncalibrated' else self.points(shift,True)
                frame=WalkFrame(1 if kind=='repeated' else i,t-(.4 if kind=='stale' else 0.),3,pts)
                if kind=='late' and t<=nominal_coast:
                    frame=None
                d.update(Sample(t,x,y,h,v,walk=frame))
            self.assertIn(d.phase,('COAST','HOLD'))
            if kind=='ok':
                self.assertAlmostEqual(d.walk_status['walk_out']['shift_m'],.055)
                self.assertGreater(d.coast,nominal_coast)
            else:
                self.assertEqual(d.walk_status['walk_out']['shift_m'],None)
                self.assertAlmostEqual(d.coast,nominal_coast)
            if kind=='uncalibrated':
                self.assertTrue(d.walk_status['walk_out']['seen'])

    def test_map_limits_positive_stripe_bias_in_both_directions(self):
        for name,station in self.plan['events']:
            if name.startswith('walk'):
                d = Race(self.plan)
                d.s = station
                _,x,y,h,*_ = min(d.track,key=lambda row:abs(row[0]-station))
                p = Sample(0,x,y,h,0.)
                base = d._remaining(p,name,station)
                d.walk_status[name] = dict(shift_m=.08)
                self.assertAlmostEqual(d._remaining(p,name,station)-base,.035)

    def test_camera_stop_geometry(self):
        hold=next(r for r in self.trace if r[-1]=='HOLD' and 12<r[1]<13)
        _,x,y,h=hold[:4]
        clearance = self.plan['cones_xy'][1][0]-x-self.plan['body'][0]
        self.assertTrue(.28 <= clearance <= .40, clearance)
        self.assertAlmostEqual(self.plan['trigger_x'],12.23)

    def test_two_approaches_keep_independent_fixes_after_loss_of_view(self):
        # Model the same crossing displaced 6 cm along the map normal.
        # It is further away on the outbound leg and closer on return.
        def camera(t,x,y,h):
            outbound = t<20
            gap = stripe_gap(Sample(t,x,y,h,0.),self.plan['crosswalk'],
                             self.plan['body'],outbound)
            if not .95<gap<1.28 or round(t*20)%2:
                return None
            delta = .06 if outbound else -.06
            return WalkFrame(round(t*20),t-.10,3,self.points(delta,outbound))
        result,_,trace=simulate(self.data,walk_camera=camera)
        self.assertTrue(result['ok'])
        for key,delta in (('walk_out',.06),('walk_back',-.06)):
            info=result['walk'][key]
            self.assertTrue(info['seen'])
            self.assertAlmostEqual(info['shift_m'],delta)
            self.assertTrue(.18 <= info['gap_m'] <= .32)
            self.assertGreater(result[key],.18)

    def test_signal_blocks_pre_trigger_unknown_timeout_and_allows_six_creeps(self):
        driver = Race(self.plan)
        driver._started_proj = True
        driver.index = 2  # signal
        driver.s = self.plan['events'][2][1] - .45
        driver.phase = 'COAST'
        # Simulate stopping short of trigger_x (12.194 < 12.23) with light == UNKNOWN
        # and verify up to 6 creeps are issued before HOLD, and 10.5 s does NOT release pre-trigger.
        t = 20.0
        x_cur = 12.19
        for k in range(6):
            for _ in range(4):
                t += .05
                cmd = driver.update(Sample(t, x_cur, -.60, 0., 0., 'UNKNOWN'))
            self.assertEqual(driver.phase, 'CREEP')
            self.assertEqual(driver.creeps, k + 1)
            self.assertGreater(cmd.v, 0.)
            # Step through CREEP -> trim_done -> COAST -> stationary check
            x_cur += .012
            while driver.phase == 'CREEP':
                t += .05
                driver.update(Sample(t, x_cur, -.60, 0., .05, 'UNKNOWN'))
            t = max(t, driver.creep_until + .46)
            driver.update(Sample(t, x_cur, -.60, 0., 0., 'UNKNOWN'))
        # After 6 creeps still outside box & pre-trigger: enters HOLD, must NOT release at 10.5 s!
        for _ in range(230):  # +11.5 s (held > 10.5 s)
            t += .05
            driver.update(Sample(t, 12.21, -.60, 0., 0., 'UNKNOWN'))
        self.assertEqual(driver.index, 2)
        self.assertEqual(driver.phase, 'HOLD')
        # Conversely, when stopped INSIDE box beyond trigger_x, GREEN releases promptly
        in_driver = Race(self.plan)
        in_driver._started_proj = True
        in_driver.index = 2
        in_driver.s = self.plan['events'][2][1]
        in_driver.phase = 'COAST'
        t2 = 30.0
        in_driver.update(Sample(t2, 12.62, -.62, 0., 0., 'RED', frame=10))
        self.assertTrue(in_driver.red)
        self.assertIsNotNone(in_driver.trigger_time)
        for f in range(11, 18):
            t2 += .10
            in_driver.update(Sample(t2, 12.62, -.62, 0., 0., 'GREEN', frame=f))
        self.assertEqual(in_driver.index, 3)
        self.assertEqual(in_driver.stops['signal']['release'], 'green')
        self.assertTrue(in_driver.stops['signal']['inside'])


if __name__=='__main__':
    unittest.main()
