"""Offline task 1 line audit. No ROS publishers, motor commands or live map writes.

Run on the PC with NumPy and SciPy. A plan contains *model* speeds, not throttle
commands. A green light, a clear track and measured stop lines are not inferred
from a static map.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree

import ackermann
from scan_match import read_map_yaml, read_pgm

FIELD = Path(__file__).parent / 'training' / 'field_20261031_1612.json'


def field_data(path=FIELD, *, candidate=False, verify_knots=True):
    path = Path(path)
    json_path = path.with_suffix('.json')
    if json_path.exists():
        config = json.loads(json_path.read_text(encoding='utf-8'))
        for ext in ('pgm', 'yaml'):
            digest = hashlib.sha256(path.with_suffix('.' + ext).read_bytes()).hexdigest()
            if digest != config[ext + '_sha256']:
                raise ValueError('Course and map do not match: ' + ext)
    else:
        if verify_knots:
            raise FileNotFoundError(str(json_path))
        config = {
            'pgm_sha256': hashlib.sha256(path.with_suffix('.pgm').read_bytes()).hexdigest(),
            'yaml_sha256': hashlib.sha256(path.with_suffix('.yaml').read_bytes()).hexdigest(),
        }
    if candidate:
        # Apply only to this in-memory copy. The physical grid and gates stay fixed.
        modified = set()
        for index, dx, dy in config['candidate_offsets_m']:
            if (not isinstance(index, int) or not 0 <= index < len(config['knots_txy'])
                    or index in modified or not np.isfinite([dx, dy]).all()):
                raise ValueError('Invalid candidate offset')
            modified.add(index)
            config['knots_txy'][index][1] += dx
            config['knots_txy'][index][2] += dy
    width, height, data = read_pgm(path.with_suffix('.pgm'))
    resolution, (ox, oy) = read_map_yaml(path.with_suffix('.yaml'))
    cells = np.frombuffer(data, dtype='u1').reshape(height, width)
    # Use the same pixel convention as scan_match.Matcher.score. Unknown is occupied.
    rows, cols = np.nonzero(cells < 250)
    walls = np.column_stack((cols * resolution + ox, (height - rows) * resolution + oy))
    return config, walls, resolution


def course(knots):
    t, x, y = np.array(knots, dtype=float).T
    if not np.all(np.isfinite(knots)) or np.any(np.diff(t) <= 0):
        raise ValueError('Invalid spline knots')
    spline = CubicSpline(t, np.column_stack((x, y)),
                         bc_type=((1, (1., 0.)), (1, (-1., 0.))))
    ticks = np.unique(np.r_[t, np.arange(t[0], t[-1], .01)])
    xy = spline(ticks)
    d, dd = spline(ticks, 1), spline(ticks, 2)
    norm = np.linalg.norm(d, axis=1)
    if np.min(norm) < 1e-5:
        raise ValueError('Degenerate tangent')
    tangent = d / norm[:, None]
    curvature = (d[:, 0] * dd[:, 1] - d[:, 1] * dd[:, 0]) / norm**3
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    if np.max(np.diff(s)) > .025 or np.min(np.diff(s)) <= 0:
        raise ValueError('Invalid spatial sampling')
    return s, xy, tangent, curvature


def footprint_clearance(xy, tangent, walls, cell, car):
    """Distance to all nearby occupied cells using a rotating rectangular footprint."""
    front, rear, left, right = [car['body_' + k + '_m'] for k in
                                 ('front', 'rear', 'left', 'right')]
    radius = math.hypot(max(front, rear), max(left, right))
    # The radius query covers every cell within half a metre of any corner.
    padding = cell / math.sqrt(2.)
    neighbors = cKDTree(walls).query_ball_point(xy, radius + padding + .5)
    count = np.array([len(n) for n in neighbors])
    indices = np.repeat(np.arange(len(xy)), count)
    near = np.fromiter((k for ns in neighbors for k in ns), dtype=np.intp)
    u, v = (walls[near] - xy[indices]).T
    c, sn = tangent[indices].T
    a, b = c*u + sn*v, c*v - sn*u
    dx = np.maximum(0., np.maximum(a - front, -a - rear))
    dy = np.maximum(0., np.maximum(b - left, -b - right))
    gap = np.full(len(xy), .5)
    np.minimum.at(gap, indices, np.hypot(dx, dy) - padding)
    # Account for motion between samples, including rotation at the corners.
    ds = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    arc = radius * np.linalg.norm(np.diff(tangent, axis=0), axis=1)
    return gap - .5 * np.maximum(np.r_[0, ds + arc], np.r_[ds + arc, 0])


def checkpoints(config, xy, tangent, car):
    """Resolve gates by travel direction so the figure eight cannot skip a visit."""
    x, y = xy.T
    f, r, w = car['body_front_m'], car['body_rear_m'], max(car['body_left_m'], car['body_right_m'])
    events = []

    def gate(label, error, allowed):
        candidates = np.flatnonzero(allowed)
        if not len(candidates):
            raise ValueError('Missing gate ' + label)
        i = int(candidates[np.argmin(abs(error[candidates]))])
        if abs(error[i]) > .025 or (events and i <= events[-1][1]):
            raise ValueError('Missed or out-of-order gate ' + label)
        events.append((label, i))
        return i

    def walk(outbound):
        mark = config['crosswalk']
        a = math.radians(mark['normal_deg'])
        n = np.array([math.cos(a), math.sin(a)])
        u = np.einsum('ij,j->i', tangent, n)
        slope = np.abs(tangent[:, 0]*n[1] - tangent[:, 1]*n[0])
        center = np.einsum('ij,j->i', xy - mark['near_edge_xy'], n)
        gap = (-center if outbound else center - mark['depth_m']) - f*abs(u) - w*slope
        allowed = (u > .8) if outbound else (u < -.8)
        i = gate('walk_out' if outbound else 'walk_back', gap - .30, allowed)
        if not 0 < gap[i] < .5:
            raise ValueError('Crosswalk stop outside target')
        return i

    def box(i, bounds):
        c, sn = tangent[i]
        for longitudinal in (-r, f):
            for lateral in (-w, w):
                px, py = xy[i] + np.array([c, sn])*longitudinal + np.array([-sn, c])*lateral
                if not (bounds['box_x'][0] < px < bounds['box_x'][1]
                        and bounds['box_y'][0] < py < bounds['box_y'][1]):
                    raise ValueError('Footprint outside estimated stop box')

    (a, ya), (b, yb) = config['cones_xy']
    east, west = tangent[:, 0] > .45, tangent[:, 0] < -.45
    out = walk(True)
    gate('2', x - a, east & (y > ya))
    signal = config['signal']
    light = gate('signal', x - signal['stop_x'], east & (y < yb))
    box(light, signal)
    gate('3', x - b, east & (y < yb))
    gate('4', x - b, west & (y > yb))
    gate('5', x - a, west & (y < ya))
    back = walk(False)
    box(-1, config['finish'])
    events.append(('6', len(xy)-1))
    return dict(events), [0, out, light, back, len(xy)-1]


def speed_profile(s, curvature, stops, car, accel):
    """Forward/backward passes enforce longitudinal limits at every stop."""
    ds = np.diff(s)
    if not (np.isfinite(curvature).all() and np.isfinite(s).all()
            and np.all(ds > 0) and accel > 0 and car['max_decel'] > 0):
        raise ValueError('Invalid speed profile inputs')
    v = np.minimum(car['v_max'], np.sqrt(car['max_lateral_accel'] /
                                        np.maximum(abs(curvature), 1e-9)))
    change = abs(np.diff(curvature)) / ds
    rate = car['steer_rate_max'] * car['curvature_per_cmd']
    limit = rate / np.maximum(change, 1e-9)
    v[1:] = np.minimum(v[1:], limit)
    v[:-1] = np.minimum(v[:-1], limit)
    v[stops] = 0.
    for i in range(1, len(s)):
        v[i] = min(v[i], math.sqrt(v[i-1]**2 + 2*accel*ds[i-1]))
    for i in range(len(s)-2, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i+1]**2 + 2*car['max_decel']*ds[i]))
    if not (np.all(np.isfinite(v)) and np.all(v[1:] + v[:-1] > 0)):
        raise ValueError('A section cannot be traversed')
    return v


def analyze(path=FIELD, *, candidate=False):
    config, walls, cell = field_data(path, candidate=candidate)
    car = ackermann.load_params()
    s, xy, tangent, k = course(config['knots_txy'])
    gap = footprint_clearance(xy, tangent, walls, cell, car)
    if np.min(gap) <= 0:
        raise ValueError('Predicted contact or unknown cells')
    # Use measured software limits as well as the mechanical model.
    left, right = np.minimum(car['max_curvature'], np.array(config['steer_limits_deg'])
                             * (2000/180) / 280 * car['curvature_per_cmd'])
    if k.max() > left or -k.min() > right:
        raise ValueError('Steering envelope exceeded')
    gates, stops = checkpoints(config, xy, tangent, car)
    v = speed_profile(s, k, stops, car, config['longitudinal_accel'])
    elapsed = np.r_[0., np.cumsum(2*np.diff(s)/(v[:-1]+v[1:]))]
    keep = np.unique(np.r_[np.arange(0, len(s), 4), list(gates.values()), np.argmin(gap)])
    data = np.column_stack((s, xy, np.degrees(np.arctan2(tangent[:, 1], tangent[:, 0])),
                            k, gap, v, elapsed))
    return {
        'mode': 'offline_only', 'map_sha256': config['pgm_sha256'],
        'line': 'candidate' if candidate else 'baseline',
        'start_xy_m': xy[0].round(5).tolist(),
        'columns': ['s_m', 'x_m', 'y_m', 'yaw_deg', 'curvature_per_m',
                    'gap_lower_bound_m', 'model_speed_mps', 'moving_s'],
        'samples': data[keep].round(5).tolist(),
        'gates': {name: data[i].round(5).tolist() for name, i in gates.items()},
        'holds': {'walk_out': 'standstill >= 3 s', 'signal': 'wait for verified green',
                  'walk_back': 'standstill >= 3 s', '6': 'stop'},
        'distance_m': round(float(s[-1]), 3), 'model_motion_s': round(float(elapsed[-1]), 2),
        'min_gap_m': round(float(gap.min()), 3),
        'min_radius_m': round(1/float(np.max(abs(k))), 3),
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report', type=Path)
    parser.add_argument('--candidate', action='store_true',
                        help='Test the alternative line with a shifted model start')
    args = parser.parse_args()
    result = analyze(candidate=args.candidate)
    if args.report:
        args.report.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False) + '\n',
                               encoding='utf-8')
    print(json.dumps({key: val for key, val in result.items() if key != 'samples'}, indent=2))
