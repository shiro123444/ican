"""Pack the offline reconstruction and simulation as a standalone, local HTML report."""
import argparse
import base64
import csv
import json
from pathlib import Path

import numpy as np

from task1_lidar import Field, LASER_X, transform
from task1_training import FIELD


def packed(points):
    # Little-endian signed mm; retain invalid/off-map filtering for display only.
    a = np.asarray(points)
    a = a[np.isfinite(a).all(axis=1) & (np.abs(a)<32).all(axis=1)]
    return base64.b64encode(np.rint(a*1000).astype('<i2').tobytes()).decode('ascii')


def table(path):
    with path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def report(folder, source, field=FIELD):
    grid = Field(field)
    if (source/'scans').is_dir():
        source = source/'scans'
    rows = table(folder/'poses.csv')
    runs = table(folder/'runs.csv')
    nominal = [r for r in runs if float(r['dy'])==float(r['da'])==0]
    vmax = max(float(r['vmax']) for r in nominal)
    plan = json.loads((folder/('plan-%.2f.json'%vmax)).read_text())
    trace = table(folder/('trace-%.2f.csv'%vmax))
    iy,ix = np.where(grid.grid<=70)
    walls = np.column_stack((grid.ox+grid.cell*ix,grid.oy+grid.cell*(grid.h-iy)))
    with np.load(folder/'scans.npz',allow_pickle=False) as scans:
        if not grid.cfg['pgm_sha256']==plan['pgm_sha256']==str(scans['map_sha256']):
            raise ValueError('map mismatch')
        for row in rows:
            key = row['scan']
            if not key.isalnum():
                raise ValueError('invalid scan name')
            pose = float(row['x']),float(row['y']),np.radians(float(row['yaw_deg']))
            frames = json.loads((source/(key+'.json')).read_text())
            start,step,_,ranges = frames[0]
            a = start+step*np.arange(len(ranges))
            r = np.array(ranges,dtype=float)/1000.
            raw = np.column_stack((LASER_X+r*np.cos(a),r*np.sin(a)))[r>0]
            row['raw'] = packed(transform(raw,pose))
            row['points'] = packed(scans[key])
        observed = packed(scans['supported'])
        frames = int(scans['frames'])
    path = np.array(plan['track'])
    gates = [[name,*np.round(path[np.argmin(abs(path[:,0]-s)),1:3],3)] for name,s in plan['events']]
    data = dict(rows=rows,frames=frames,map=packed(walls),sites=observed,
                profile=path[:,[0,1,2,5,6]].round(3).tolist(),gates=gates,
                cones=plan['cones_xy'],signal=plan['signal'],finish=plan['finish'],
                body=plan['body'],runs=nominal,peak=vmax,
                trace=[[round(float(row[k]),3) for k in ('t','x','y','yaw','v','s')]
                       for row in trace[::2]+[trace[-1]]])
    template = Path(__file__).with_name('task1_overlay.html').read_text(encoding='utf-8')
    payload = json.dumps(data,ensure_ascii=False,separators=(',',':'),allow_nan=False)
    # Data strings never enter HTML markup or executable scripts unescaped.
    page = template.replace('__DATA__',payload.replace('<',chr(92)+'u003c'))
    target = folder/'view.html'
    target.write_text(page,encoding='utf-8')
    print(target, target.stat().st_size, 'bytes')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder',type=Path,help='Directory containing run and scan reports')
    cli.add_argument('source',type=Path,help='Original scan directory')
    cli.add_argument('--field',type=Path,default=FIELD)
    args = cli.parse_args()
    report(args.folder,args.source,args.field)
