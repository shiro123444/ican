"""Fit an offline launch segment from a closed, stationary ROS 2 recording.

The finish, traffic light, crossing, source PGM and active vehicle plan are never
edited. Near the start only, use positive lidar evidence for free space. Missing
measurements leave old cells intact. A survey is never a drive authorization.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import struct

import numpy as np

from task1_lidar import LASER_X, Field, scan_points, transform


def unpack_scan(data):
    """Humble sensor_msgs/LaserScan, little endian XCDR1."""
    if data[:4] != b'\x00\x01\x00\x00' or len(data)<48:
        raise ValueError('unsupported scan encoding')
    length=struct.unpack_from('<I',data,12)[0]
    if data[16:16+length]!=b'laser_link\x00':
        raise ValueError('wrong laser frame')
    offset=(16+length+3)//4*4
    if len(data)<offset+32:
        raise ValueError('truncated LaserScan')
    a,_,step,_,_,lo,hi,n=struct.unpack_from('<7fI',data,offset)
    if not (90<=n<=8192 and 0<=lo<hi<=200. and offset+32+4*n<=len(data)):
        raise ValueError('invalid LaserScan')
    values=np.frombuffer(data,dtype='<f4',count=n,offset=offset+32)
    valid=np.isfinite(values)&(values>=lo)&(values<=hi)
    return a,step,'laser_link',np.rint(1000*np.where(valid,values,0)).astype(int).tolist()


def survey(bag,poses,field):
    if not (bag.parent/'metadata.yaml').is_file() or len(poses)<2:
        raise ValueError('need a closed bag and two localization snapshots')
    snapshots=[json.loads(p.read_text()) for p in poses]
    if any(p['waiting'] or p['lost'] or p['frozen'] or p['score']>.1 or
           p['good']<.5 or p['all']>.45 for p in snapshots):
        raise ValueError('unreliable localization')
    ref=np.array([[p['x'],p['y'],p['yaw']] for p in snapshots])
    pose=np.median(ref,axis=0)
    if (not np.isfinite(ref).all() or np.ptp(ref[:,:2],axis=0).max()>.04
            or np.ptp(ref[:,2])>.06 or abs(pose[2])>.065):
        raise ValueError('unstable start pose or heading')
    db=sqlite3.connect(bag.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
    try:
        rows=db.execute("select timestamp,data from messages join topics on topics.id=messages.topic_id "
                        "where name='/scan' and type='sensor_msgs/msg/LaserScan' order by timestamp").fetchall()
    finally:
        db.close()
    if len(rows)<120 or any(not rows[0][0]*1e-9-10<=p['t']<=rows[-1][0]*1e-9+10 for p in snapshots):
        raise ValueError('missing scans or localization from another run')
    mapping=Field(field)
    groups=[]
    checks=[]
    for i in np.linspace(0,len(rows)-12,10,dtype=int):
        points=scan_points([unpack_scan(b) for _,b in rows[i:i+12]])
        fit,(score,good,full)=mapping.align(points,pose)
        if (score>.10 or good<.50 or full>.45 or math.dist(fit[:2],pose[:2])>.05
                or abs(fit[2]-pose[2])>.05):
            raise ValueError('laser and localization disagree')
        checks.append([*fit,score,good,full])
        groups.append(points)
    # A normalized angular bin is usable as free space only when *every*
    # independent window sees beyond it. Independently retain nearby hits.
    lower=[]
    bins=360
    for points in groups:
        u,v=points.T
        angles=np.arctan2(v,u-LASER_X)
        distance=np.hypot(u-LASER_X,v)
        edges=np.arange(bins)*2*math.pi/bins
        d=np.abs((angles[:,None]-edges+math.pi)%(2*math.pi)-math.pi)
        nearest=np.where(d<=.018,distance[:,None],np.inf).min(axis=0)
        lower.append(np.where(np.isfinite(nearest),nearest,0.))
    hits=np.vstack(groups)
    hits=hits[(hits[:,0]<1.35)&(abs(hits[:,1])<.68)]
    return dict(source=hashlib.sha256(bag.read_bytes()).hexdigest(),pose=pose.tolist(),
                checks=np.round(checks,6).tolist(),scan_count=len(rows),pgm_sha256=mapping.cfg['pgm_sha256'],
                yaml_sha256=mapping.cfg['yaml_sha256'],ranges_mm=np.floor(np.min(lower,axis=0)*1000).astype(int).tolist(),
                hits_cm=np.unique(np.rint(hits*100).astype(int),axis=0).tolist())


def attach(cfg,walls,cell,record):
    """Splice a measured lead-in before the old spline. Re-audit all gates."""
    if any(cfg[k]!=record[k] for k in ('pgm_sha256','yaml_sha256')):
        raise ValueError('wrong start map')
    x,y,yaw=record['pose']
    t0,x0,y0=cfg['knots_txy'][0]
    if not (.2<x0-x<.95 and abs(y0-y)<.10 and abs(yaw)<.065 and t0==0):
        raise ValueError('outside the approach to start 1')
    checks=np.asarray(record['checks'],float)
    if (record['scan_count']<120 or checks.shape!=(10,6) or not np.isfinite(checks).all()
            or np.max(np.linalg.norm(checks[:,:2]-[x,y],axis=1))>.050001
            or np.max(np.abs(checks[:,2]-yaw))>.050001
            or np.any(checks[:,3]>.10) or np.any(checks[:,4]<.50) or np.any(checks[:,5]>.45)):
        raise ValueError('survey has insufficient localization support')
    ranges=np.array(record['ranges_mm'],float)/1000
    hits=np.array(record['hits_cm'],float)/100
    if (ranges.shape!=(360,) or not np.isfinite(ranges).all() or np.any((ranges<0)|(ranges>12.5))
            or hits.ndim!=2
            or hits.shape[1]!=2 or len(hits)<60 or not np.isfinite(hits).all()):
        raise ValueError('missing start observations')
    # Free-space update is confined to the observed start box. No changes
    # behind the measured wall, in unobserved sectors, or on the rest of the lap.
    dx,dy=(walls-[x,y]).T
    c,s=math.cos(yaw),math.sin(yaw)
    u,v=dx*c+dy*s,-dx*s+dy*c
    radius=np.hypot(u-LASER_X,v)
    idx=np.rint(np.degrees(np.arctan2(v,u-LASER_X))).astype(int)
    free=np.minimum.reduce([ranges[(idx+j)%360] for j in (-1,0,1)])
    cleared=(u>-.29)&(u<x0-x)&(abs(v)<.32)&(free>radius+cell/math.sqrt(2)+.005)
    rebuilt=np.vstack((walls[~cleared],transform(hits,(x,y,yaw))))
    length=math.dist((x,y),(x0,y0))
    knots=[[0.,x,y]]+[[t+length,a,b] for t,a,b in cfg['knots_txy']]
    return dict(cfg,knots_txy=knots,calibrated=False,
                launch=dict(pose=[x,y,yaw],source=record['source'],updated_cells=int(cleared.sum()))),rebuilt


if __name__=='__main__':
    from task1_training import FIELD
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag',type=Path)
    parser.add_argument('poses',type=Path,nargs='+')
    parser.add_argument('--field',type=Path,default=FIELD)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    record=survey(args.bag,args.poses,args.field)
    with args.out.open('x') as stream:
        json.dump(record,stream,allow_nan=False,indent=1)
    print('start:',record['pose'],'scans:',record['scan_count'])
