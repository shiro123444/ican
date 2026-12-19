"""ROS-free race controller. Coordinates are map -> base_footprint, radians and metres."""
from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
import math
from statistics import median
from typing import Optional

from ackermann import clamp, wrap


@dataclass(frozen=True)
class WalkFrame:
    sequence: int
    captured: float
    count: int
    # Centres of near edges in map coordinates at exposure, not at inference.
    points: tuple = ()
    capture_pose: Optional[tuple] = None


@dataclass(frozen=True)
class Sample:
    t: float
    x: float
    y: float
    yaw: float
    speed: float
    light: str = 'UNKNOWN'
    frame: int = -1
    walk: Optional[WalkFrame] = None


@dataclass(frozen=True)
class Command:
    v: float = 0.
    steer: float = 0.


def inside_box(p, box, body):
    """Conservative: check all body corners, not only the wheel centres."""
    front, rear, left, right = body
    c, sn = math.cos(p.yaw), math.sin(p.yaw)
    for u in (-rear, front):
        for v in (-right, left):
            x = p.x + c*u - sn*v
            y = p.y + sn*u + c*v
            if not (box['box_x'][0] < x < box['box_x'][1] and
                    box['box_y'][0] < y < box['box_y'][1]):
                return False
    return True


def stripe_gap(p, mark, body, outbound):
    a = math.radians(mark['normal_deg'])
    x, y = mark['near_edge_xy']
    distance = (p.x-x)*math.cos(a)+(p.y-y)*math.sin(a)
    leading = body[0]*abs(math.cos(p.yaw-a)) + max(body[2:])*abs(math.sin(p.yaw-a))
    return (-distance if outbound else distance-mark['depth_m'])-leading


def stopping_distance(speed, plan):
    return speed*plan['coast_delay_s'] + speed**2/(2*plan['decel'])


def walk_shift(points, mark, outbound):
    """Signed shift of the physical edge along this approach's normal."""
    if len(points) < 3:
        return None
    a = math.radians(mark['normal_deg'])
    c, sn = math.cos(a), math.sin(a)
    x, y = mark['near_edge_xy']
    along = [(u-x)*c+(v-y)*sn for u, v in points]
    across = sorted((v-y)*c-(u-x)*sn for u, v in points)
    # One row of parallel A4 half sheets, at least three adjacent centres.
    steps = [b-a for a, b in zip(across, across[1:])]
    if (not all(map(math.isfinite, along+across)) or max(along)-min(along) > .075
            or not any(.14 <= a <= .28 and .14 <= b <= .28 for a, b in zip(steps, steps[1:]))):
        return None
    return median(along) if outbound else mark['depth_m']-median(along)


class Race:
    """Monotone local projection prevents shortcuts across the figure eight.
    No emergency-stop aborts: continuously tracks the full lap to DONE.
    """
    def __init__(self, plan):
        self.plan = plan
        self.track = plan['track']  # [s,x,y,tangent,kappa,v_limit,static_gap]
        self.ss = [r[0] for r in self.track]
        self.events = list(plan['events'])
        if [g[0] for g in self.events] != ['walk_out', '2', 'signal', '3', '4', '5', 'walk_back', '6']:
            raise ValueError('wrong course order')
        self.phase = 'TRACK'
        self.index = 0
        self.s = self.steer = self.xte = self.v_cmd = 0.
        self.last = self.still = self.coast = None
        self.red = False
        self.creep_until = self.creep_anchor = None
        self.stalled_creeps = self.creeps = 0
        self.trigger_time = self.last_red = None
        self.stop_body = plan.get('stop_body', plan['body'])
        self.green_frames = 0
        self.last_frame = -1
        self.walk_history = deque(maxlen=3)
        self.walk_status = {}
        self.first_green = None
        self.log = []
        self.stops = {}
        self._started_proj = False
        self.speeds = deque(maxlen=9)
        self.release_fix = None
        self.coast_errors = []

    @property
    def finished(self):
        return self.phase == 'DONE'

    def _project(self, p, dt=.05):
        # Constrain progress per observation; allow initial start-box alignment when s==0.
        if not self._started_proj:
            self._started_proj = True
            reach = .55 if (self.s == 0. and self.index == 0) else min(.55, .045 + 1.4*max(0., p.speed)*dt)
        else:
            reach = min(.55, .045 + 1.4*max(0., p.speed)*dt)
        lo = max(0, bisect_left(self.ss, self.s-.12)-1)
        hi = min(len(self.ss)-1, bisect_left(self.ss, self.s+reach))
        best = math.inf
        candidate = self.s
        for j in range(lo, hi):
            s, x, y, h = self.track[j][:4]
            end, u, v = self.track[j+1][:3]
            dx, dy = u-x, v-y
            f = clamp(((p.x-x)*dx+(p.y-y)*dy)/(dx*dx+dy*dy), 0., 1.)
            cost = (p.x-x-f*dx)**2+(p.y-y-f*dy)**2
            if cost < best:
                best, candidate = cost, s+f*(end-s)
        self.s = clamp(candidate, self.s, min(self.ss[-1], self.s+reach))
        i = min(len(self.ss)-1, bisect_left(self.ss, self.s))
        _, x, y, h = self.track[i][:4]
        self.xte = (p.y-y)*math.cos(h)-(p.x-x)*math.sin(h)
        return i

    def _passed(self, p, name):
        self.log.append((name, round(p.t, 3), round(self.s, 3), round(p.x, 3), round(p.y, 3)))
        self.index += 1
        self.phase = 'DONE' if name == '6' else 'TRACK'
        self.still = self.coast = self.creep_until = self.creep_anchor = None
        self.stalled_creeps = self.creeps = 0
        self.steer = self.v_cmd = 0.
        self.walk_history.clear()

    def _observe_walk(self, p, name):
        info = self.walk_status.setdefault(name, dict(seen=False, shift_m=None))
        frame = p.walk
        if frame is None or info['shift_m'] is not None:
            return
        mark = self.plan['crosswalk']
        outbound = name == 'walk_out'
        pose = p
        if frame.capture_pose is not None:
            x, y, yaw = frame.capture_pose
            pose = Sample(frame.captured, x, y, yaw, 0.)
        gap = stripe_gap(pose, mark, self.plan['body'], outbound)
        if not (.80 <= gap <= 1.40 and 0 <= p.t-frame.captured <= .35 and frame.sequence >= 0):
            return
        hist = self.walk_history
        if hist and (frame.sequence <= hist[-1][0] or frame.captured <= hist[-1][1]):
            return
        if frame.count < 3:
            hist.clear()
            return
        delta = walk_shift(frame.points, mark, outbound)
        hist.append((frame.sequence, frame.captured, delta))
        if len(hist) < 3 or not .08 <= hist[-1][1]-hist[0][1] <= .45:
            return
        info['seen'] = True
        values = [v for _, _, v in hist]
        if any(v is None for v in values) or max(values)-min(values) > .05:
            return
        offset = median(values)
        if abs(offset) <= .08:
            info['shift_m'] = offset
        else:
            info['rejected_m'] = offset

    def _walk_shift(self, name):
        return self.walk_status.get(name, {}).get('shift_m') or 0.

    def _walk_offset(self, name):
        return float(self.plan.get(name + '_offset_m', 0.))

    def _remaining(self, p, name, station):
        # Projection is monotone but a scan correction can move the physical
        # stop farther away. Use the measured geometry for the final metre.
        distance = station-self.s
        if name.startswith('walk'):
            offset = self._walk_offset(name)
            if distance < .9:
                distance = (stripe_gap(p, self.plan['crosswalk'], self.plan['body'],
                                       name == 'walk_out')
                            - self.plan.get('walk_gap', .30) + offset)
            else:
                distance += offset
            # Bound the correction even if the camera consistently reports
            # the far edge. Retain the full observation for diagnostics.
            return distance + clamp(self._walk_shift(name), -.05, .035)
        if name == 'signal':
            dx = self.plan['signal']['stop_x'] - p.x
            # Before completing the bend, x alone understates travel
            # along the path. Use measured x for the final approach.
            return max(dx, distance) if dx > .65 else dx
        return p.x - self.plan.get('finish_stop_x', self.track[-1][1])

    def _hold(self, p, name, i, dt):
        cfg = self.plan
        # Once stopped, never steer against stationary tyres. A trim and
        # its delayed response run straight, including the settling time.
        if self.creep_until is not None and p.t < self.creep_until+.45:
            return Command()
        if p.speed > .035:
            self.still = None
            self.green_frames = 0
            self.first_green = None
            if self.phase == 'COAST' and self.creep_until is None:
                self._steer(p, i, dt)
            return Command(0., self.steer)
        if self.still is None:
            self.still = p.t
            self.anchor = p.x, p.y
        elif math.hypot(p.x-self.anchor[0], p.y-self.anchor[1]) > .04:
            self.still, self.anchor, self.green_frames = p.t, (p.x, p.y), 0
        self.steer = 0.
        self.v_cmd = 0.
        held = p.t - self.still
        remaining = self._remaining(p, name, self.events[self.index][1])
        if self.release_fix is not None:
            x, y, predicted = self.release_fix
            error = math.hypot(p.x-x, p.y-y) - predicted
            if abs(error) <= .08:
                self.coast_errors.append(error)
            self.release_fix = None
        if self.creep_anchor is not None:
            progress = self.creep_anchor - remaining
            self.stalled_creeps = self.stalled_creeps + 1 if progress < .008 else 0
            self.creep_anchor = None
        if name.startswith('walk'):
            short = remaining + cfg.get('walk_gap', .30) - self._walk_offset(name) > .40
        else:
            box = cfg['signal' if name == 'signal' else 'finish']
            # Forward motion can only correct a rear corner short of the
            # entrance. Never chase a lateral miss through the far edge.
            c, sn = math.cos(p.yaw), math.sin(p.yaw)
            rear = p.x - self.stop_body[1]*c
            span = max(self.stop_body[2:])*abs(sn)
            behind = (rear-span <= box['box_x'][0] if name == 'signal'
                      else rear+span >= box['box_x'][1])
            short = remaining > 0 and behind and not inside_box(p, box, self.stop_body)
        # Accept a compliant stop once. No new pulses on pose jitter during
        # HOLD. Both bounds apply even when noisy scans fake forward motion.
        max_creeps = 6 if name == 'signal' else 4
        max_pulse = .40 if (name == 'signal' and remaining > .20) else .34
        if self.phase != 'HOLD' and short and self.stalled_creeps < 2 and self.creeps < max_creeps:
            # Recheck a stationary fix before issuing a bounded trim pulse.
            if held < .10:
                self.phase = 'COAST'
                return Command()
            self.creep_anchor = remaining
            self.creeps += 1
            self.phase = 'CREEP'
            boost = .06 * self.stalled_creeps
            self.creep_until = p.t + clamp(math.sqrt(remaining*.54) + boost, .08 + boost, max_pulse)
            self.still = self.coast = None
            self.green_frames, self.first_green = 0, None
            self.speeds.clear()
            return Command(.26)
        self.phase = 'HOLD'
        if name in ('signal','6'):
            box = cfg['signal' if name == 'signal' else 'finish']
            self.stops[name] = dict(inside=inside_box(p, box, self.stop_body),
                                    x=round(p.x,3), y=round(p.y,3), held=round(held,3))
        if name.startswith('walk'):
            gap = stripe_gap(p, cfg['crosswalk'], cfg['body'], name == 'walk_out')
            gap += self._walk_shift(name)
            self.walk_status.setdefault(name, dict(seen=False, shift_m=None))['gap_m'] = gap
            self.stops[name] = dict(gap=round(gap,3), held=round(held,3),
                                    map_gap=round(gap-self._walk_shift(name),3))
            if held >= 3.1:
                self._passed(p, name)
        elif name == '6':
            if held >= .35:
                self._passed(p, name)
        else:
            # The camera already confirms consecutive raw frames. Require
            # two distinct fresh publications and never time out a visible red.
            if p.light != 'GREEN' or (not self.red and held < 3.2):
                self.green_frames = 0
                self.first_green = None
            elif p.frame > self.last_frame:
                self.last_frame = p.frame
                if self.first_green is None or p.t-self.first_green > .35:
                    self.green_frames, self.first_green = 0, p.t
                self.green_frames += 1
                if self.green_frames >= 2 and held >= .25 and p.t-self.first_green >= .04:
                    self.stops[name]['release'] = 'green'
                    self._passed(p, name)
                    return Command()
            # Maximum legal red is 10 s. Start the 10.5 s UNKNOWN fallback only
            # once the car has actually crossed trigger_x AND entered the stop box,
            # so stopping short of the photoelectric beam cannot release into a fresh red.
            red_clear = self.last_red is None or p.t-self.last_red >= 1.
            in_box = self.stops[name]['inside']
            triggered_ready = (in_box and self.trigger_time is not None
                               and p.t - self.trigger_time >= 10.5)
            emergency_ready = (not in_box or self.trigger_time is None) and held >= 16.0 and (
                self.last_red is None or p.t - self.last_red >= 1.5)
            if p.light == 'UNKNOWN' and red_clear and held >= .35 and (triggered_ready or emergency_ready):
                self.stops[name]['release'] = 'timeout'
                self._passed(p, name)
        return Command()

    def update(self, p):
        if self.finished:
            return Command()
        if not all(math.isfinite(v) for v in (p.t, p.x, p.y, p.yaw, p.speed)):
            return Command()
        dt = .05 if self.last is None else clamp(p.t - self.last.t, .01, .25)
        self.last = p
        self.speeds.append((p.t, max(0., p.speed)))
        i = self._project(p, dt)
        name, station = self.events[self.index]
        if name == 'signal' and self.trigger_time is None and p.x >= self.plan['trigger_x']:
            self.trigger_time = p.t
        if name == 'signal' and (p.x+self.plan['body'][0] >= self.plan['trigger_x']-.50 or self.s >= station-2.5) and p.light == 'RED' and p.frame >= 0:
            self.red = True
            self.last_red = p.t
            self.last_frame = max(p.frame, self.last_frame)
        if self.phase in ('COAST', 'HOLD'):
            return self._hold(p, name, i, dt)
        def passthrough(ev_name):
            return ev_name in ('2', '3', '4', '5') or (
                ev_name == 'walk_back' and self.plan.get('skip_walk_back', False))

        while passthrough(name) and self.s >= station:
            self.log.append((name, round(p.t, 3), round(self.s, 3), round(p.x, 3), round(p.y, 3)))
            self.index += 1
            name, station = self.events[self.index]
        if not passthrough(name):
            if name.startswith('walk'):
                self._observe_walk(p, name)
            distance = self._remaining(p, name, station)
            # Estimate coast from recent fixes, not a single derivative of a
            # scan correction. Require sustained speed for a long release.
            recent = [(t,v) for t,v in self.speeds if p.t-t <= .30]
            # One scan may be used for several ticks, including during CPU
            # stalls. Also bound acceleration in elapsed time, independently
            # of the number of repeated values in the median.
            approach = min(median(v for _,v in recent),
                           min(v+.025+1.25*(p.t-t) for t,v in recent))
            # A trailing median overestimates speed while slowing. Bound
            # the correction to a sustained fall over several observations.
            if name in ('walk_out', 'walk_back', 'signal', '6') and len(recent) >= 5:
                tail = median(v for _, v in recent[-3:])
                approach -= clamp(2.5*(approach-tail), 0., .05)
            if self.phase == 'CREEP':
                approach = min(approach, .29)
            trim_done = self.phase == 'CREEP' and p.t >= self.creep_until
            # Learn the neutral stopping-distance residual on the previous
            # stops. Use displacement (constant pose bias cancels), reject
            # jumps and cap compensation on the final approach.
            braking = stopping_distance(approach, self.plan)
            reserve = 0.
            if self.phase == 'TRACK':
                if name == '6':
                    error = median(self.coast_errors) if len(self.coast_errors) >= 2 else 0.
                    reserve = -.012 + clamp(error, -.04, .045)
                elif name == 'signal':
                    reserve = -.015
            if trim_done or distance <= max(0., braking + .5*approach*dt + reserve):
                if self.phase == 'TRACK':
                    self.release_fix = (p.x, p.y, braking)
                    self._steer(p, i, dt)
                self.coast, self.phase, self.v_cmd = p.t, 'COAST', 0.
                return Command(0., self.steer)
        cfg = self.plan
        if self.phase == 'CREEP':
            return Command(.26)
        self._steer(p, i, dt)
        # Include the next curvature peak before the steering servo moves.
        preview_m = clamp(.15 + .23*p.speed, .32, .53) if 'bend' in cfg else .32
        end = bisect_left(self.ss, self.s + preview_m)
        peak = max(abs(row[4]) for row in self.track[i:max(i+1, end)])
        k = max(peak, abs(self.steer*cfg['gain']))
        limit = math.sqrt(cfg['lateral']/max(k, 1e-6))
        # Blend open and narrow clearances. Accelerate progressively,
        # but apply lower preview limits immediately.
        space = clamp((self.track[i][6]-.10)/.20, 0., 1.)
        lateral = clamp((abs(self.xte)-.05)/(.06+.06*space), 0., 1.)
        bend = clamp((k-.50)/.50, 0., 1.)
        bend_floor = float(cfg.get('bend', .45))
        xte_cap = cfg['vmax'] - (cfg['vmax']-.45-.20*space)*lateral
        bend_cap = cfg['vmax'] - (cfg['vmax']-bend_floor)*bend
        raw_v = min(self.track[i][5], xte_cap, bend_cap, limit)
        if 'bend' in cfg:
            self.v_cmd = min(raw_v, (self.v_cmd or .55) + 1.50*dt)
        else:
            self.v_cmd = min(raw_v, (self.v_cmd or .50) + 1.25*dt)
        return Command(self.v_cmd, self.steer)

    def _steer(self, p, i, dt):
        if p.speed < .06:
            self.steer = 0.
            return
        # Curvature feedforward with steering delay, plus lateral and heading error.
        cfg = self.plan
        _, _, _, h, k, _, _ = self.track[i]
        offset = cfg['rear_axle_offset_m']
        tau = clamp(.21 + .045*(p.speed-.75), .21, .25) if 'bend' in cfg else .21
        ahead = self.s + p.speed*tau - offset
        j = min(len(self.ss)-1, bisect_left(self.ss, ahead))
        yaw_error = wrap(p.yaw - h + math.atan(offset*k))
        target = (self.track[j][4] - 3.6*yaw_error - 5.4*self.xte)/cfg['gain']
        if self.phase == 'COAST':
            target *= clamp((p.speed-.06)/.14, 0., 1.)
        rate = cfg['steer_rate']*dt
        self.steer = clamp(clamp(target, self.steer-rate, self.steer+rate), -cfg['right'], cfg['left'])
