"""Offline tracking regression for the two task 1 lines. No stop or light simulation."""
import argparse
import csv
import itertools
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

import ackermann
import task1_training as plan
import test_ackermann as simulator


class Grid:
    """Use the PGM cells from training, including unknown cells as occupied."""

    def __init__(self, path):
        self.width, self.height, data = plan.read_pgm(path.with_suffix('.pgm'))
        self.res, (self.ox, self.oy) = plan.read_map_yaml(path.with_suffix('.yaml'))
        cells = np.frombuffer(data, dtype='u1').reshape(self.height, self.width)
        self.dist = distance_transform_edt(cells >= 250) * self.res

    def clearance(self, x, y):
        col = round((x - self.ox) / self.res)
        row = round(self.height - (y - self.oy) / self.res)
        if not (0 <= col < self.width and 0 <= row < self.height):
            return 0.
        return max(0., float(self.dist[row, col]) - self.res / math.sqrt(2.))


def scenarios():
    # Reuse the same pose noise across lines and lookahead values.
    for look in (.60, .75):
        grid = itertools.product((-.025, .025), (-2, 2), (.95, 1.05), (.10, .16))
        for seed, (dy, yaw, gain, delay) in enumerate(grid, 1):
            yield dict(look=look, start_dy=dy, start_dyaw_deg=yaw, gain=gain,
                       cmd_delay=delay, seed=seed)


def evaluate(candidate=False, cases=None):
    report = plan.analyze(candidate=candidate)
    config, _, _ = plan.field_data(candidate=candidate)
    s, xy, _, _ = plan.course(config['knots_txy'])
    indices = np.unique(np.r_[np.arange(0, len(s), 10), len(s)-1])
    route = ackermann.Route(xy[indices].tolist())
    params = ackermann.load_params()
    left, right = config['steer_limits_deg']
    params['steer_cmd_max_pos'] = left * 2000 / 180 / 280
    params['steer_cmd_max_neg'] = right * 2000 / 180 / 280
    body = simulator.Body(params)
    grid = Grid(plan.FIELD)
    for case in scenarios() if cases is None else cases:
        args = case.copy()
        plant_k = params['curvature_per_cmd'] * args.pop('gain')
        result = simulator.sim(
            route, grid, body, params, v_cruise=params['v_cruise'],
            v_max=params['v_max'], v_min=params['v_min'], plant_K=plant_k,
            start_dx=0., max_t=82., dt=.025, ctrl_dt=.05, **args)
        yield dict(line=report['line'], **case, **result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--csv', type=Path, required=True)
    args = parser.parse_args()
    with args.csv.open('w', encoding='utf-8', newline='') as stream:
        writer = None
        for variant in (False, True):
            rows = list(evaluate(variant))
            if writer is None:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
                writer.writeheader()
            writer.writerows(rows)
            print(rows[0]['line'], 'OK', sum(r['verdict'] == 'OK' for r in rows),
                  '/', len(rows), 'min sampled body clearance (m)',
                  min(r['min_body_clearance_m'] for r in rows), flush=True)
