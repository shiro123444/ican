"""Reconstruct stopped LaserScans from a ground-test log. Local files only."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

from task1_training import FIELD, field_data, read_map_yaml, read_pgm

LASER_X = .07  # base_footprint <- laser_link, metres


def scan_points(frames):
    """Assign a common bearing before voting. Never interpolate across a depth edge."""
    if len(frames) < 4:
        raise ValueError('need four or more stationary scans')
    # Device appends a repeated seam (two bins past a full rotation).
    inc = abs(frames[0][1])
    if not math.isfinite(inc) or inc < 1e-5:
        raise ValueError('invalid angle step')
    n = round(2*math.pi/inc)
    if n < 90 or n > 8192:
        raise ValueError('short scan')
    angles = np.arange(n) * (2 * math.pi / n)
    samples = []
    for a, step, frame, ranges in frames:
        size = len(ranges)
        if (size < 90 or frame != 'laser_link' or not np.isfinite([a, step]).all()
                or abs(step) < 1e-5
                or not -.5 <= size - 2*math.pi/abs(step) <= 2.1):
            raise ValueError('invalid LaserScan geometry')
        index = np.rint(((angles - a) * np.sign(step) % (2 * math.pi)) / abs(step))
        r = np.asarray(ranges, float)[index.astype(int) % round(2*math.pi/abs(step))] / 1000.
        samples.append(np.where((r >= .155) & (r <= 12.5), r, np.nan))
    samples = np.asarray(samples)
    ok = np.isfinite(samples).sum(axis=0) >= max(4, len(frames)//2 + 1)
    if ok.sum() < 60:
        raise ValueError('too few supported beams')
    r = np.nanmedian(samples[:, ok], axis=0)
    return np.column_stack((LASER_X + r*np.cos(angles[ok]), r*np.sin(angles[ok])))


def transform(points, pose):
    x, y, h = pose
    c, sn = math.cos(h), math.sin(h)
    u,v = points.T
    return np.column_stack((x+c*u-sn*v,y+sn*u+c*v))


class Field:
    def __init__(self, path=FIELD):
        self.cfg, _, self.cell = field_data(path, candidate=True)
        self.ox, self.oy = read_map_yaml(path.with_suffix('.yaml'))[1]
        self.w, self.h, pixels = read_pgm(path.with_suffix('.pgm'))
        self.grid = np.frombuffer(pixels, dtype='u1').reshape(self.h, self.w)
        # Unknown is not a measured wall. The planning module treats it as blocked.
        self.dt = distance_transform_edt(self.grid > 70)*self.cell

    def distances(self, xy):
        col = np.rint((xy[..., 0]-self.ox)/self.cell).astype(int)
        row = self.h - np.rint((xy[..., 1]-self.oy)/self.cell).astype(int)
        valid = (col >= 0) & (col < self.w) & (row >= 0) & (row < self.h)
        return np.where(valid, self.dt[row.clip(0,self.h-1), col.clip(0,self.w-1)], 1.5)

    def align(self, points, prior, first=False):
        x, y, h = prior
        for width, step, yaw, dyaw, thin in [(.6 if first else .36, .06, 12, 2, 4),
                                              (.06, .01, 2, .5, 2)]:
            g = np.arange(-width, width+.001, step)
            offsets = np.stack(np.meshgrid(g+x,g+y),axis=-1).reshape(-1,2)
            reg = .040*np.linalg.norm(offsets-prior[:2], axis=1)
            best = math.inf
            for angle in h + np.radians(np.arange(-yaw, yaw+.01, dyaw)):
                rot = transform(points[::thin], (0, 0, angle))
                d = self.distances(rot + offsets[:,None,:])
                scores = np.minimum(d,.32).mean(axis=1) + .06*np.minimum(d,1.5).mean(axis=1)
                scores += reg + .06*abs(angle-prior[2])
                i = np.argmin(scores)
                if scores[i] < best:
                    best, pose = scores[i], (*offsets[i],angle)
            x,y,h = pose
        d = np.sort(self.distances(transform(points, pose)))
        return pose, (d[:int(.7*len(d))].mean(), (d<.15).mean(), d.mean())


def reconstruct(folder, path=FIELD):
    field = Field(path)
    _, x, y = field.cfg['knots_txy'][0]
    h = 0.
    results, clouds, count = [], [], 0
    seen = set()
    with (folder/'measured.csv').open(encoding='utf-8-sig') as f:
        for i, row in enumerate(csv.DictReader(f), 1):
            key = row['scan']
            if (not key.isalnum() or key in seen or int(row['attempt']) != i or
                    row['direction'] not in ('forward','reverse')):
                raise ValueError('invalid measurement: ' + key)
            seen.add(key)
            scan_dir = folder/'scans' if (folder/'scans').is_dir() else folder
            frames = json.loads((scan_dir/(key+'.json')).read_text())
            count += len(frames)
            pts = scan_points(frames)
            delta = math.radians(float(row['imu_change_deg']))
            length = float(row['odom_displacement_m'])
            if not np.isfinite([length,delta]).all() or length < 0:
                raise ValueError('invalid odometry: ' + key)
            ds = -length if row['direction']=='reverse' else length
            prior = x+ds*math.cos(h+delta/2), y+ds*math.sin(h+delta/2), h+delta
            pose, (fit,good,full) = field.align(pts,prior,i==1)
            correction = math.hypot(pose[0]-prior[0],pose[1]-prior[1])
            ok = bool(fit <= .10 and good >= .50 and full <= .45 and
                      correction < (.72 if i==1 else .37) and abs(pose[2]-prior[2]) < .25)
            # A weak match must not relocate all subsequent scans or vote on obstacles.
            x,y,h = pose if ok else prior
            results.append(dict(attempt=i,scan=key,x=round(x,4),y=round(y,4),
                                yaw_deg=round(math.degrees(h),2),fit=round(fit,4),
                                good=round(good,3),full=round(full,3),accepted=ok,
                                correction=round(correction,3),ended=row['ended_by'],
                                signed_m=round(ds,4),beams=len(pts)))
            clouds.append(transform(pts,(x,y,h)))
    if not results:
        raise ValueError('empty measurements')
    return field, results, clouds, count


def supported_cells(rows, clouds, cell=.05, votes=3):
    """One vote per *stop*, not per ray or per frame."""
    sets = [np.unique(np.rint(p/cell).astype(int),axis=0)
            for r,p in zip(rows,clouds) if r['accepted'] and abs(r['signed_m'])>.05]
    if not sets:
        raise ValueError('no usable scans')
    sites, counts = np.unique(np.vstack(sets),axis=0,return_counts=True)
    return sites[counts>=votes]*cell


def export(folder, out, path=FIELD):
    field, rows, clouds, n = reconstruct(folder, path)
    points = supported_cells(rows, clouds)
    extra = points[field.distances(points)>.15]
    out.mkdir(parents=True, exist_ok=True)
    with (out/'poses.csv').open('w',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    np.savez_compressed(out/'scans.npz', **{r['scan']:p for r,p in zip(rows,clouds)},
                        supported=points, discrepant=extra, frames=n,
                        map_sha256=field.cfg['pgm_sha256'])
    print(n, 'frames;', sum(r['accepted'] for r in rows), '/',len(rows),
          'poses accepted;',len(points),'supported sites;',len(extra),'off map')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder',type=Path)
    cli.add_argument('out',type=Path)
    cli.add_argument('--field',type=Path,default=FIELD)
    opt = cli.parse_args()
    export(opt.folder,opt.out,opt.field)
