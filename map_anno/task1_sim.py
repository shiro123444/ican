"""Build a reviewed offline course, and test the same Race used by the ROS node."""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path

import numpy as np

import ackermann
import task1_line
import task1_training as training
from task1_race import Race, Sample, inside_box, stripe_gap
from task1_ros import SpeedGovernor, esc_speed

DESIGN = training.FIELD.parent / 'task1_dec18.json'
START_SURVEY = DESIGN.with_name('start_20261218.json')


def build(design=DESIGN, field=training.FIELD, vmax=None, start_survey='auto',
          skip_walk_back=False):
    # Bind the measured start only to this course. Custom courses require their own survey.
    if start_survey == 'auto':
        start_survey = START_SURVEY if Path(design).resolve() == DESIGN.resolve() else None
    cfg = json.loads(Path(design).read_text()) if not isinstance(design, dict) else dict(design)
    base, walls, cell = training.field_data(field, verify_knots=False)
    if (any(cfg[key]!=base[key] for key in ('pgm_sha256','yaml_sha256')) or abs(cell-.05) > 1e-6):
        raise ValueError('map mismatch')
    raw_obs = cfg.get('observed_cells_5cm')
    if raw_obs is None:
        raise ValueError('no observed field data')
    if len(raw_obs) == 0:
        if not cfg.get('allow_clean_map', False):
            raise ValueError('no observed field data')
    else:
        observed = np.asarray(raw_obs, float)
        if observed.ndim != 2 or observed.shape[1] != 2 or not np.isfinite(observed).all():
            raise ValueError('no observed field data')
        walls = np.vstack((walls, observed*cell))
    if start_survey is not None:
        from task1_start import attach
        cfg,walls = attach(cfg,walls,cell,json.loads(Path(start_survey).read_text()))
    car = ackermann.load_params()
    s,xy,tangent,k,gap,gates,stops = task1_line.audit(cfg,walls,cell,car)
    # Also retain the old circumscribed-cell lower bound for review.
    circle = training.footprint_clearance(xy,task1_line.body_heading(tangent,k,cfg['rear_axle_offset_m']),
                                           walls,cell,car)
    if gap.min() < .03 or circle.min() <= 0:
        raise ValueError('insufficient nominal body clearance')
    vmax = car['v_max'] if vmax is None else vmax
    if not math.isfinite(vmax) or not car['v_min']<=vmax<=1.25:
        raise ValueError('bad speed limit')
    plan = {key:cfg[key] for key in ('cones_xy','crosswalk','signal','finish','trigger_x',
                                     'pgm_sha256','yaml_sha256','rear_axle_offset_m',
                                     'release_delay_s')}
    limits = np.asarray(cfg['steer_limits_deg'])*2000/180/280
    pos,neg = ackermann.asymmetric_steer_limits(car['steer_cmd_max'])
    # Neutral only: v3 (.366, .1597) and v2 (.999, .9977) solve
    # d = delay*v + v²/(2*a). V4 used PWM 1525 and cannot fit this law.
    plan.update(square_gap=float(gap.min()),circle_gap=float(circle.min()),body=[car['body_'+x+'_m'] for x in ('front','rear','left','right')],
                gain=1.55,imu_yaw_sign=car['imu_yaw_sign'],left=min(pos,limits[0]),right=min(neg,limits[1]),
                steer_rate=car['steer_rate_max'],vmax=vmax,lateral=car['max_lateral_accel'],
                accel=cfg['longitudinal_accel'],decel=.563,coast_delay_s=cfg['coast_delay_s'],
                events=[[name,float(s[i])] for name,i in gates.items()])
    skip_wb = bool(skip_walk_back or cfg.get('skip_walk_back', False))
    plan.update(walk_gap=.250, stop_body=[plan['body'][0], max(.27,plan['body'][1]), *plan['body'][2:]])
    if skip_wb:
        plan['skip_walk_back'] = True
    if start_survey is not None:
        plan['launch'] = cfg['launch']
    floor = .445
    # Gate-relative intervals also apply to the shorter unsurveyed start.
    def zone(key, begin, end):
        delta = s-s[gates[key]]
        return (delta >= begin) & (delta <= end)
    # Continuous low speed from cone 2 through the signal approach
    # prevents a second acceleration while the next turn is already near.
    narrow = (zone('2', -6.01, -4.65) | zone('2', -.81, 2.2)
              | zone('3', -1.82, 1.82))
    if not skip_wb:
        narrow = narrow | zone('walk_back', -2.40, .08)
    v = np.minimum(vmax, np.sqrt(plan['lateral']/np.maximum(abs(k),1e-6)))
    v[(gap < .095) & (s > .65)] = floor
    cone = zone('5', -.30, .28)
    v[cone] = np.minimum(v[cone], .73)
    v[narrow] = floor
    for i in (gates['walk_out'], gates['6']):
        v[(s<=s[i]) & (s>=s[i]-.50)] = floor
    # Account for delayed throttle response ahead of every restriction.
    # The v4 rolling command shed speed more slowly than neutral.
    # Leave additional distance ahead of the narrow entries.
    rolling = (zone('2', -8.1, -6.) | zone('2', -4.6, -.80)
               | zone('6', -3., 0.)
               | zone('walk_out', -3., 0.) | zone('5', -3., -.29))
    if not skip_wb:
        rolling = rolling | zone('walk_back', -5.7, -2.39)
    for j in range(len(v)-2,-1,-1):
        drag = .35 if rolling[j] else .55
        v[j] = min(v[j], math.sqrt(v[j+1]**2 + 2*drag*(s[j+1]-s[j])))
    settle = zone('6', -3., 0.)
    preview = np.where(rolling, .41, .36)
    preview[zone('walk_out', -3., 0.)] = .48
    if not skip_wb:
        preview[zone('walk_back', -5.7, -2.39)] = .45
    preview[settle] = .80
    ahead = np.searchsorted(s, s+v*preview).clip(max=len(s)-1)
    v = np.array([np.min(v[j:end+1]) for j,end in enumerate(ahead)])
    yaw = np.arctan2(tangent[:,1],tangent[:,0])
    rows = np.column_stack([s,xy,yaw,k,v,gap])
    keep = np.unique(np.r_[np.arange(0,len(s),3),stops,list(gates.values()),gap.argmin()])
    plan['track'] = rows[keep].round(7).tolist()
    return plan, walls, cell, car


def simulate(data, red_s=5.43, dy=0., da=0., gain=1., lag=.10, coast_bias=0., dt=.05,
             walk_camera=None, esc=False, pwm_bias=0., light_visible=True,
             pose_bias=0., rolling_decel=.55, trigger_offset=0.):
    """Optional ESC sensitivity model, not a bench calibration.

    Use a bounded first-order fit to v2/v3 motion, plus a separate coast law.
    Exercise the actual governor with delayed feedback, PWM quantisation,
    automatic launch pulse and an adjustable operating point.
    """
    plan,walls,cell,car = data
    driver = Race(plan)
    governor = SpeedGovernor(decel_rate=plan.get('gov_decel_rate'))
    pwm_history = []
    pulse_until = -1.
    neutral_since = -1.
    trim_until_tick = -1
    motor_ticks = round((lag+.10)/dt)
    _,x,y,h = plan['track'][0][:4]
    h += math.radians(da)
    y += dy
    speed = steering = 0.
    trigger = launch = release = None
    controls, trace = [],[]
    for tick in range(round(135/dt)):
        t = tick*dt
        if trigger is None and driver.index==2 and x >= plan['trigger_x'] + trigger_offset:
            trigger = t
        state = 'UNKNOWN' if trigger is None or not light_visible else ('RED' if t-trigger<red_s else 'GREEN')
        walk = walk_camera(t,x,y,h) if walk_camera is not None else None
        measured = trace[max(0,tick-round(.15/dt))][4] if esc and trace else speed
        # Persistent longitudinal localization bias, independent of
        # starting position. Score stops against the true pose below.
        px, py = x+pose_bias*math.cos(h), y+pose_bias*math.sin(h)
        cmd = driver.update(Sample(t,px,py,h,measured,state,int(t*10),walk=walk))
        if driver.phase == 'CREEP':
            trim_until_tick = tick + motor_ticks
        if esc:
            pwm = round(100*governor.step(cmd.v,measured,t))
            if pwm <= 1:
                pulse_until = -1.
                if neutral_since is None:
                    neutral_since = t
            else:
                if neutral_since is not None and t-neutral_since >= .30 and pwm <= 46:
                    pulse_until = t+.25
                neutral_since = None
            pwm_history.append(55 if pwm and t < pulse_until else pwm)
        trace.append((t,x,y,h,speed,driver.s,driver.xte,cmd.v,cmd.steer,driver.phase))
        if driver.finished:
            break
        if cmd.v and launch is None:
            launch,release = t,None
        if not cmd.v and release is None:
            release,launch = t,None
        controls.append(cmd)
        delayed = controls[max(0,tick-round(lag/dt))]
        steering += (delayed.steer-steering)*min(1.,dt/car['steer_latency_s'])
        if tick <= trim_until_tick:
            # A short trim pulse and its trailing edge traverse the same
            # transport queue. Never discard it on the first neutral tick.
            j = tick-motor_ticks
            pwm = 0
            if j >= 0:
                pwm = pwm_history[j] if esc else (47 if controls[j].v else 0)
            target = esc_speed(pwm+pwm_bias) if pwm else 0.
            new = speed + ackermann.clamp((target-speed)*dt/.72,-plan['decel']*dt,dt)
        elif not cmd.v:
            braking = ackermann.clamp(t+dt-release-plan['coast_delay_s']-coast_bias,0.,dt)
            new = max(0.,speed-plan['decel']*braking)
        else:
            if esc:
                j = tick-motor_ticks
                pwm = pwm_history[j] if j >= 0 else 0
                target = esc_speed(pwm+pwm_bias)
                target = speed + (target-speed)*dt/.72
            else:
                target = 0. if t-launch < plan['release_delay_s'] else delayed.v
            drag = rolling_decel if esc else plan['decel']
            new = speed + ackermann.clamp(target-speed,-drag*dt,
                                          (1. if esc else plan['accel'])*dt)
        distance = (new+speed)*dt/2
        dh = distance*gain*steering*plan['gain']
        # Simulate the rear axle then transform back to base_footprint.
        offset = plan['rear_axle_offset_m']
        x += distance*math.cos(h+dh/2)+offset*(math.cos(h+dh)-math.cos(h))
        y += distance*math.sin(h+dh/2)+offset*(math.sin(h+dh)-math.sin(h))
        h += dh
        speed = new
    arr = np.array([r[:9] for r in trace])
    # Resolve the swept path at <= 6 mm; interpolate yaw before converting
    # to unit vectors. Integrator yaw is continuous across +/- pi.
    times = np.linspace(0.,len(arr)-1,1+(len(arr)-1)*max(1,math.ceil(dt*max(plan['vmax'],arr[:,4].max())/.006)))
    pos = np.arange(len(arr))
    x,y,h = [np.interp(times,pos,arr[:,i]) for i in (1,2,3)]
    direction = np.column_stack((np.cos(h),np.sin(h)))
    gap = task1_line.grid_clearance(np.column_stack((x,y)),direction,walls,cell,car)
    worst = float(np.interp(times[gap.argmin()],pos,arr[:,5]))
    # A controller's own estimated pose cannot certify a biased run.
    truth = {}
    for name, when, *_ in driver.log:
        if name in driver.stops:
            t0,x0,y0,h0,v0 = trace[round(when/dt)][:5]
            truth[name] = Sample(t0,x0,y0,h0,v0)
    boxes = all(name in truth and inside_box(truth[name],plan['signal' if name == 'signal' else 'finish'],
                                            driver.stop_body) for name in ('signal','6'))
    walk_names = ('walk_out',) if plan.get('skip_walk_back', False) else ('walk_out','walk_back')
    gaps = {name: round(stripe_gap(truth[name],plan['crosswalk'],plan['body'],name=='walk_out'),3)
            for name in walk_names if name in truth}
    walks = all(driver.stops.get(name,{}).get('held',0.)>=3.1 for name in walk_names)
    walks = walks and all(0. < gaps.get(name,0.) <= .5 for name in walk_names)
    reason = driver.phase
    if min(gap)<=0:
        reason = 'body_overlap'
    elif driver.finished and not (boxes and walks):
        reason = 'missed_stop'
    light_stop = driver.stops.get('signal',{})
    sig_lo = plan['signal']['box_x'][0] - .35
    sig_hi = plan['signal']['box_x'][1] + .35
    waiting = min(red_s, max(0., (trigger or 0.)+red_s-next((r[0] for r in trace
                      if r[-1]=='HOLD' and sig_lo<r[1]<sig_hi), t)))
    if light_stop.get('release') != 'green':
        waiting = 0.
        if reason == 'DONE':
            reason = 'unverified_light'
    result = dict(light=light_stop.get('release'),wait=round(waiting,2),net=round(t-waiting,2),
                  signal_x=light_stop.get('x'),finish_x=driver.stops.get('6',{}).get('x'),esc=esc,pwm_bias=pwm_bias,peak=round(float(arr[:,4].max()),3),vmax=plan['vmax'],red=red_s,dy=dy,da=da,gain=gain,lag=lag,coast_bias=coast_bias,
                  ok=reason=='DONE',reason=reason,
                  seconds=round(t,2),s=round(driver.s,3),gap=round(float(min(gap)),4),
                  worst_at=round(worst,3),xte=round(float(max(abs(arr[:,6]))),3))
    for name in ('walk_out','walk_back'):
        result[name] = gaps.get(name)
    for name,key in [('signal','signal_x'), ('6','finish_x')]:
        if name in truth:
            result[key] = round(truth[name].x,3)
    result.update(pose_bias=pose_bias, rolling_decel=rolling_decel, trigger_offset=trigger_offset)
    result['boxes'] = boxes
    result['under_60'] = bool(t < 60. and result['ok'])
    if walk_camera is not None:
        result['walk'] = driver.walk_status
    return result,driver.log,trace


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('out',type=Path)
    cli.add_argument('--design',type=Path,default=DESIGN)
    cli.add_argument('--field',type=Path,default=training.FIELD)
    cli.add_argument('--speeds',type=float,nargs='+',default=[.55,.95,1.10])
    starts = cli.add_mutually_exclusive_group()
    starts.add_argument('--start-survey', type=Path, help='stationary lidar survey for the measured start')
    starts.add_argument('--legacy-start',action='store_true',help='reproduce the original short simulation')
    cli.add_argument('--sweep',action='store_true')
    args = cli.parse_args()
    survey = None if args.legacy_start else (args.start_survey or 'auto')
    args.out.mkdir(parents=True,exist_ok=True)
    rows = []
    for v in args.speeds:
        data = build(args.design,args.field,v,start_survey=survey)
        print('start:', data[0]['track'][0][1:3], 'surveyed' if 'launch' in data[0] else 'design')
        print('clearance (m): square', round(data[0]['square_gap'],4),
              'circumscribed', round(data[0]['circle_gap'],4))
        with (args.out / ('plan-%.2f.json'%v)).open('w') as f:
            json.dump(data[0],f,allow_nan=False)
        for red in (3.,5.,5.43,10.):
            result,events,trace = simulate(data,red_s=red)
            print(result)
            rows.append(result)
            if red==5.43:
                with (args.out / ('trace-%.2f.csv'%v)).open('w',newline='') as f:
                    writer = csv.writer(f)
                    writer.writerow('t,x,y,yaw,v,s,xte,v_cmd,steer,phase'.split(','))
                    writer.writerows(trace)
                print(events)
        if args.sweep:
            for bias in (-1.,0.,1.):
                rows.append(simulate(data,red_s=5.,esc=True,pwm_bias=bias)[0])
            for case in itertools.product((-.025,.025),(-2.,2.),(.95,1.05),(.1,.16),(-.1,.1)):
                rows.append(simulate(data,5.43,*case)[0])
    with (args.out/'runs.csv').open('w',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
