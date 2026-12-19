"""Refit a single forward pass through the field against observed + mapped cells."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

import ackermann
import task1_training as plan


def obstacles(config, walls, path):
    with np.load(path, allow_pickle=False) as archive:
        if str(archive['map_sha256']) != config['pgm_sha256']:
            raise ValueError('scans and course belong to different maps')
        sites = archive['supported']
    if sites.ndim != 2 or sites.shape[1] != 2 or not len(sites) or not np.isfinite(sites).all():
        raise ValueError('invalid occupied cells')
    return np.vstack((sites, walls))


def fit(cfg, walls, cell, car, legacy_corner_bump=True):
    # Fit the existing course from an approach anchor. The surveyed start is spliced upstream.
    knots = np.array(cfg['knots_txy'], float)
    base = knots[:,1:].copy()
    base[0] = cfg.get('approach_anchor_xy', base[0])
    if 'finish_target_xy' in cfg:
        base[-1] = cfg['finish_target_xy']
    elif legacy_corner_bump:
        base[-1] = [.20, .090]
    # Move the seed away from the newly observed corner on the return leg.
    if legacy_corner_bump and not cfg.get('clean_walls', False):
        base[24:28,1] += [.07, .11, .10, .03]
    k = len(base)
    u = knots[:,0]
    v = np.unique(np.r_[u, np.arange(0,u[-1],.055)])
    bc = ((1,np.zeros(k)), (1,np.zeros(k)))
    basis = CubicSpline(u, np.eye(k), bc_type=bc)
    end = CubicSpline(u, np.zeros_like(base), bc_type=((1,(1.,0.)), (1,(-1.,0.))))
    B,C,D = [basis(v,i) for i in range(3)]
    P,Q,R = [end(v,i) for i in range(3)]
    tree = cKDTree(walls)
    # Keep independent residuals for each side of a bottleneck. A single nearest
    # point alternates between opposite walls and can trap a finite difference fit.
    seed = np.einsum('ij,jk->ik', B,base)+P
    near = tree.query_ball_point(seed, .94)
    pair = np.repeat(np.arange(len(seed)),[len(n) for n in near])
    cells = walls[np.concatenate([np.asarray(n,int) for n in near])]
    base_dir = np.einsum('ij,jk->ik', C,base)+Q
    rel = cells-seed[pair]
    side_index = 2*pair + (rel[:,1]*base_dir[pair,0] > rel[:,0]*base_dir[pair,1])
    front, rear = car['body_front_m'],car['body_rear_m']
    side = max(car['body_left_m'],car['body_right_m'])
    left, right = np.array(cfg['steer_limits_deg'])*2000/180/280*car['curvature_per_cmd']
    def residual(x):
        y = base.copy()
        y[1:-1] = x.reshape((-1,2))
        point = np.einsum('ij,jk->ik', B,y)+P
        tangent = np.einsum('ij,jk->ik', C,y)+Q
        dd = np.einsum('ij,jk->ik', D,y)+R
        norm = np.maximum(np.linalg.norm(tangent,axis=1),1e-6)
        curv = (tangent[:,0]*dd[:,1]-tangent[:,1]*dd[:,0])/norm**3
        heading = tangent/norm[:,None]
        heading = body_heading(heading,curv,cfg['rear_axle_offset_m'])
        dx,dy = (cells-point[pair]).T
        c,sn = heading[pair].T
        a,b = c*dx+sn*dy, c*dy-sn*dx
        d2 = np.maximum(0.,np.maximum(a-front,-a-rear))**2 + np.maximum(0.,abs(b)-side)**2
        shortest = np.full(2*len(point),1.)
        np.minimum.at(shortest,side_index,d2)
        clearance = np.sqrt(shortest) - cell/np.sqrt(2.)
        turn = np.maximum(np.maximum(curv-left+.045,-curv-right+.045),0.)
        slew = np.maximum(abs(np.diff(curv))-2.1*np.diff(v)*norm[:-1],0.)
        return np.r_[np.maximum(.11-clearance,0)*14, np.maximum(.067-clearance,0)*90,
                     turn*80, slew*15, curv*.25, np.diff(curv)*2.0, np.sqrt(norm)*.8,
                     np.minimum(norm-.53,0)*12, (y-base).ravel()*.8]
    center = base[1:-1].ravel()
    result = least_squares(residual,center,bounds=(center-.26,center+.26),max_nfev=60,
                           ftol=1e-5,xtol=1e-5)
    knots[:,1:] = base
    knots[1:-1,1:] = result.x.reshape((-1,2))
    return knots.round(7).tolist()


def body_heading(tangent,k,offset):
    # A point ahead of the rear axle moves partly sideways in a turn.
    yaw = np.arctan2(tangent[:,1],tangent[:,0])-np.arctan(k*offset)
    return np.column_stack((np.cos(yaw),np.sin(yaw)))


def grid_clearance(xy, heading, walls, cell, car):
    """Lower bound on body-to-square distance along the separating normal.

    Project each occupied square onto the ray from its closest body point to
    its centre. Its support is <= the old circumscribed radius. A negative
    margin is unresolved/contact. Keep the between-sample motion allowance.
    """
    front, rear, left, right = [car['body_'+key+'_m'] for key in
                                 ('front','rear','left','right')]
    radius = np.hypot(max(front,rear),max(left,right))
    neighbors = cKDTree(walls).query_ball_point(xy, radius + cell/np.sqrt(2.) + .5)
    index = np.repeat(np.arange(len(xy)), [len(ids) for ids in neighbors])
    near = np.fromiter((v for ids in neighbors for v in ids),dtype=np.intp)
    dx,dy = (walls[near]-xy[index]).T
    c,sn = heading[index].T
    u,v = dx*c+dy*sn, dy*c-dx*sn
    u -= np.clip(u,-rear,front)
    v -= np.clip(v,-right,left)
    length = np.hypot(u,v)
    width = cell*.5*(np.abs(c*u-sn*v)+np.abs(sn*u+c*v))
    support = np.divide(width,length,out=np.full_like(length,cell/np.sqrt(2.)),where=length>0)
    gap = np.full(len(xy),.5)
    np.minimum.at(gap,index,length-support)
    motion = np.linalg.norm(np.diff(xy,axis=0),axis=1)
    angle = np.linalg.norm(np.diff(heading,axis=0),axis=1)
    motion += 2*radius*np.arcsin(np.minimum(1,angle*.5))
    return gap - .5*np.maximum(np.r_[0,motion],np.r_[motion,0])


def audit(cfg, walls, cell, car):
    s,xy,tangent,k = plan.course(cfg['knots_txy'])
    body = body_heading(tangent,k,cfg['rear_axle_offset_m'])
    gap = grid_clearance(xy,body,walls,cell,car)
    left,right = np.minimum(car['max_curvature'],np.asarray(cfg['steer_limits_deg'])*
                            2000/180/280*car['curvature_per_cmd'])
    if k.max()>left or -k.min()>right:
        raise ValueError('steering limit exceeded')
    gates,stops = plan.checkpoints(cfg,xy,body,car)
    return s,xy,tangent,k,gap,gates,stops


def refine_signal(knots, walls, cfg, car, cell, target=0.055):
    # The narrow corridor between the light and the wall constrains both corners
    # of the body at different stations. Refine only the entry, U-turn and exit.
    points = np.asarray(knots, float)
    u, original = points[:,0], points[:,1:]
    t = np.unique(np.r_[u[9:22], np.arange(u[9],u[21],.028)])
    # Use a fixed set of nearby occupied cells for a smooth objective and a
    # separate final dense check against *all* cells, including unknown ones.
    x_lo = min(cfg['signal']['box_x'][0], cfg['cones_xy'][1][0]) - 1.2
    x_hi = float(np.max(original[:,0])) + 1.4
    y_lo = min(cfg['signal']['box_y'][0], float(np.min(original[9:22,1]))) - 0.8
    y_hi = float(np.max(original[9:22,1])) + 0.9
    local = walls[(walls[:,0]>x_lo)&(walls[:,0]<x_hi)&(walls[:,1]>y_lo)&(walls[:,1]<y_hi)]
    seed = CubicSpline(u,original)(t)
    near = cKDTree(local).query_ball_point(seed, .93)
    pair = np.repeat(np.arange(len(seed)),[len(n) for n in near])
    cells = local[np.concatenate([np.asarray(n,int) for n in near])]
    front,rear = car['body_front_m'],car['body_rear_m']
    lateral = max(car['body_left_m'],car['body_right_m'])
    left,right = np.array(cfg['steer_limits_deg'])*2000/180/280*car['curvature_per_cmd']
    init = original[11:20].ravel().copy()
    def residual(z):
        q = original.copy()
        q[11:20] = z.reshape(-1,2)
        spl = CubicSpline(u,q,bc_type=((1,(1.,0.)),(1,(-1.,0.))))
        xy,vel,acc = (spl(t,i) for i in range(3))
        speed = np.maximum(.05,np.linalg.norm(vel,axis=1))
        k = (vel[:,0]*acc[:,1]-vel[:,1]*acc[:,0])/speed**3
        tangent = body_heading(vel,k,cfg['rear_axle_offset_m'])
        dx,dy = (cells-xy[pair]).T
        c,sn = tangent[pair].T
        f = dx*c+dy*sn
        side = np.abs(dy*c-dx*sn)
        dist = np.hypot(np.maximum(0,np.maximum(f-front,-rear-f)),np.maximum(0,side-lateral))
        deficit = np.maximum(0,target + cell/np.sqrt(2.) - dist)
        return np.r_[deficit**2*5000, np.maximum(k-left+.023,0)*60,
                     np.maximum(-k-right+.023,0)*60, np.diff(k)*1.2,
                     np.maximum(abs(np.diff(k))-1.95*np.diff(t)*speed[:-1],0)*35,
                     (z-init)*1.2, np.maximum(.5-speed,0)*10]
    result = least_squares(residual,init,bounds=(init-.22,init+.22),max_nfev=48,ftol=1e-6)
    points[11:20,1:] = result.x.reshape(-1,2)
    return points.round(7).tolist()


def make_design(field, scans):
    cfg,walls,cell = plan.field_data(field,candidate=True)
    if cell != .05:
        raise ValueError('requires 5cm grid')
    car = ackermann.load_params()
    joined = obstacles(cfg,walls,scans)
    sites = joined[:len(joined)-len(walls)]
    extra = sites[cKDTree(walls).query(sites)[0]>.01]
    # Leave 63 cm from base_footprint to the lamp plane for the fixed camera.
    # Only the target changes. The surveyed trigger and yellow box stay put.
    cfg['signal'] = dict(cfg['signal'], stop_x=round(cfg['cones_xy'][1][0]-.63, 4))
    cfg.update(observed_cells_5cm=np.rint(extra/cell).astype(int).tolist(),
               calibrated=False, rear_axle_offset_m=.13, coast_delay_s=.111,
               release_delay_s=.34, trigger_x=cfg['cones_xy'][1][0]-1.)
    cfg['knots_txy'] = refine_signal(fit(cfg,joined,cell,car), joined, cfg, car, cell)
    cfg.pop('candidate_offsets_m',None)
    s,xy,_,k,gap,_,_ = audit(cfg,joined,cell,car)
    print('metres',round(s[-1],3),'max curvature',round(max(abs(k)),3),
          'min gap',round(min(gap),3),'at',xy[gap.argmin()].round(3))
    if min(gap)<.03:
        raise ValueError('insufficient nominal clearance')
    return cfg


def save_design(cfg,out):
    # One knot or eight grid coordinates per line keeps the calibration reviewable.
    parts = []
    for k,v in cfg.items():
        if k in ('knots_txy','observed_cells_5cm'):
            width = 1 if k=='knots_txy' else 8
            text = '[\n    '+',\n    '.join(', '.join(json.dumps(x) for x in v[i:i+width])
                                      for i in range(0,len(v),width))+'\n  ]'
        else:
            text = json.dumps(v)
        parts.append(json.dumps(k)+': '+text)
    with out.open('x') as f:
        f.write('{\n  '+',\n  '.join(parts)+'\n}\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scans',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--field',type=Path,default=plan.FIELD)
    opts = parser.parse_args()
    save_design(make_design(opts.field,opts.scans),opts.out)
