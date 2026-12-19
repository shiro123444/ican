#!/usr/bin/env python3
"""On-site 10-minute Task 1 field calibration, map rectification, spline refit & web tool.

Solves the 3 major field differences between home testing and the national finals venue:
1. Warped/tilted SLAM enclosure vs. clean straight competition barriers (auto-rectify + clean map).
2. Shifted crosswalk position & optional return-leg crosswalk pass-through (--skip-walk-back).
3. Traffic-light photoelectric trigger at 1.0 m (yellow stop box centered so all 4 wheels fit AND
   horizontal light stays inside the fixed camera's upper FOV).

Works both as a fast CLI (< 3 seconds to build + simulate safe & fast plans) and as a local
interactive browser tool (`python3 map_anno/task1_live.py --serve`).
"""
import argparse
import hashlib
from http.server import ThreadingHTTPServer
import io
import json
import math
from pathlib import Path
import shlex
import sys
import threading
import time
import urllib.parse
import uuid

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

import ackermann
from scan_match import read_map_yaml, read_pgm
import task1_line
from task1_race import Sample, inside_box
from task1_ros import apply_runtime_overrides, validate_plan
import task1_sim
import task1_training as training

HERE = Path(__file__).resolve().parent
TEMPLATE_DESIGN = HERE / 'training' / 'task1_dec18.json'
LIVE_DIR = HERE / 'live'


def write_pgm_and_yaml(out_stem: Path, img: np.ndarray, resolution: float, origin_xy):
    """Write binary P5 .pgm and ROS 2 trinary .yaml, returning their SHA-256 digests."""
    out_stem = Path(out_stem)
    out_stem.parent.mkdir(parents=True, exist_ok=True)
    pgm_path = out_stem.with_suffix('.pgm')
    yaml_path = out_stem.with_suffix('.yaml')
    h, w = img.shape
    header = f"P5\n{w} {h}\n255\n".encode('ascii')
    pgm_bytes = header + np.ascontiguousarray(img, dtype=np.uint8).tobytes()
    pgm_path.write_bytes(pgm_bytes)
    ox, oy = float(origin_xy[0]), float(origin_xy[1])
    yaml_text = (
        f"image: {pgm_path.name}\n"
        f"mode: trinary\n"
        f"resolution: {resolution:.6g}\n"
        f"origin: [{ox:.6g}, {oy:.6g}, 0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.25\n"
    )
    yaml_bytes = yaml_text.encode('utf-8')
    yaml_path.write_bytes(yaml_bytes)
    return {
        'pgm_path': str(pgm_path),
        'yaml_path': str(yaml_path),
        'pgm_sha256': hashlib.sha256(pgm_bytes).hexdigest(),
        'yaml_sha256': hashlib.sha256(yaml_bytes).hexdigest(),
    }


def estimate_wall_angle_deg(pgm_path: Path, yaml_path: Path) -> float:
    """Estimate dominant enclosure long-wall angle in degrees (-45..+45) via histogram of wall pairs."""
    w, h, raw = read_pgm(str(pgm_path))
    res, (ox, oy) = read_map_yaml(str(yaml_path))
    img = np.frombuffer(raw, dtype=np.uint8).reshape(h, w)
    rows, cols = np.nonzero(img == 0)
    if len(rows) < 30:
        return 0.0
    pts = np.column_stack((cols * res + ox, (h - rows) * res + oy))
    # Subsample up to 1500 occupied cells and search angle maximizing concentrated X/Y histograms.
    if len(pts) > 1500:
        idx = np.linspace(0, len(pts) - 1, 1500, dtype=int)
        pts = pts[idx]
    best_deg, best_score = 0.0, -1.0
    for deg in np.linspace(-45.0, 45.0, 361):
        rad = math.radians(deg)
        c, s = math.cos(-rad), math.sin(-rad)
        rx = pts[:, 0] * c - pts[:, 1] * s
        ry = pts[:, 0] * s + pts[:, 1] * c
        hx, _ = np.histogram(rx, bins=max(10, int((rx.max() - rx.min()) / 0.08)))
        hy, _ = np.histogram(ry, bins=max(10, int((ry.max() - ry.min()) / 0.08)))
        score = float(np.sum(hx.astype(float) ** 2) + np.sum(hy.astype(float) ** 2))
        if score > best_score:
            best_score, best_deg = score, float(deg)
    return round(best_deg, 2)


def rectify_map(src_yaml: Path, out_stem: Path, *, rotate_deg: float = 0.0,
                shift_xy=(0.0, 0.0), target_res: float = 0.05,
                clean_interior_unknown: bool = False):
    """Rotate (-rotate_deg) and translate (+shift_xy) a SLAM map onto a 0.05 m canonical grid.

    In the canonical Task 1 frame:
      - Start zone `1` is near (0.0..0.5, 0.98) facing +X (east).
      - Finish zone `6` is near (0.20, 0.09) facing -X (west).
      - The 15.37 m long axis runs along +X (0 -> ~15.0 m).
    """
    src_yaml = Path(src_yaml)
    src_pgm = src_yaml.with_suffix('.pgm')
    w, h, raw = read_pgm(str(src_pgm))
    res, (ox, oy) = read_map_yaml(str(src_yaml))
    img = np.frombuffer(raw, dtype=np.uint8).reshape(h, w)

    # World corners of source image
    corners = np.array([
        [ox, oy],
        [ox + w * res, oy],
        [ox, oy + h * res],
        [ox + w * res, oy + h * res],
    ], dtype=float)
    rad = math.radians(-rotate_deg)
    c, s = math.cos(rad), math.sin(rad)
    dx, dy = float(shift_xy[0]), float(shift_xy[1])
    rot_corners = np.column_stack((
        corners[:, 0] * c - corners[:, 1] * s + dx,
        corners[:, 0] * s + corners[:, 1] * c + dy,
    ))
    pad = 1.0
    new_ox = math.floor((rot_corners[:, 0].min() - pad) / target_res) * target_res
    new_oy = math.floor((rot_corners[:, 1].min() - pad) / target_res) * target_res
    max_x = math.ceil((rot_corners[:, 0].max() + pad) / target_res) * target_res
    max_y = math.ceil((rot_corners[:, 1].max() + pad) / target_res) * target_res
    new_w = max(40, int(round((max_x - new_ox) / target_res)))
    new_h = max(40, int(round((max_y - new_oy) / target_res)))

    # Inverse-map destination cell centres back to source pixels (nearest-neighbour preserves trinary 0/205/254).
    cols = np.arange(new_w, dtype=np.float32) * target_res + new_ox
    rows_y = (new_h - np.arange(new_h, dtype=np.float32)) * target_res + new_oy
    wx, wy = np.meshgrid(cols, rows_y)
    ux = wx - dx
    uy = wy - dy
    # Inverse rotation (+rotate_deg)
    sx = ux * c + uy * s
    sy = -ux * s + uy * c
    sc = np.rint((sx - ox) / res).astype(np.int32)
    sr = np.rint(h - (sy - oy) / res).astype(np.int32)
    valid = (sc >= 0) & (sc < w) & (sr >= 0) & (sr < h)
    out = np.full((new_h, new_w), 205, dtype=np.uint8)
    out[valid] = img[sr[valid], sc[valid]]

    if clean_interior_unknown:
        # Remove isolated 1-2 cell unknown speckles surrounded by free space (common in rapid GMapping runs).
        free = (out == 254)
        unk = (out != 0) & (out != 254)
        p = np.pad(free.astype(np.int32), 2, mode='constant', constant_values=0)
        neigh_free = (
            p[0:-4, 2:-2] + p[4:, 2:-2] + p[2:-2, 0:-4] + p[2:-2, 4:] +
            p[1:-3, 1:-3] + p[1:-3, 3:-1] + p[3:-1, 1:-3] + p[3:-1, 3:-1]
        )
        out[unk & (neigh_free >= 6)] = 254

    meta = write_pgm_and_yaml(out_stem, out, target_res, (new_ox, new_oy))
    meta.update(width=new_w, height=new_h, resolution=target_res, origin=[new_ox, new_oy])
    return meta


def make_signal_preset_1m(light_x: float, lane_center_y: float = -0.58,
                          trigger_dist_m: float = 1.00, box_depth_m: float = 1.00,
                          box_width_m: float = 1.20):
    """Compute competition 1.0 m traffic-light trigger, yellow box & optimal stop_x.

    At the national finals:
      - Photoelectric sensor is ~1.0 m before the traffic light (`trigger_x = light_x - trigger_dist_m`).
      - Car triggers the beam and stops with all 4 wheels inside the yellow box.
      - With stop_body front=0.31 m and rear=0.27 m (0.58 m total), centering the car body inside
        a 1.0 m yellow box `[light_x - 1.15, light_x - 0.15]` places `stop_x = light_x - 0.67`
        (or if box starts right at trigger `[light_x - 1.05, light_x - 0.05]`, `stop_x = light_x - 0.57`,
        keeping nose 0.26..0.55 m from light and giving >=20 cm longitudinal margin on BOTH front & rear!).
      - Default competition yellow box spanning `[light_x - 1.20, light_x - 0.20]` puts:
          `trigger_x = light_x - 1.00`
          `stop_x    = light_x - 0.72` (nose at `light_x - 0.41`, rear at `light_x - 0.99`,
          ~21 cm rear margin, ~19 cm front margin, AND horizontal light stays centered in camera FOV!).
    """
    box_x1 = round(light_x - max(0.18, trigger_dist_m - 0.80), 4)
    box_x0 = round(box_x1 - box_depth_m, 4)
    # Center the asymmetric stop_body (front=0.31, rear=0.27 -> midpoint offset -0.02) inside box_x:
    stop_x = round(0.5 * (box_x0 + box_x1) - 0.02, 4)
    half_w = 0.5 * box_width_m
    return {
        'trigger_x': round(light_x - trigger_dist_m, 4),
        'signal': {
            'box_x': [box_x0, box_x1],
            'box_y': [round(lane_center_y - half_w, 4), round(lane_center_y + half_w, 4)],
            'stop_x': stop_x,
        },
    }


def warp_template_knots(template_cfg: dict, landmarks: dict, east_uturn_x: float = None):
    """Piecewise-smoothly adapt the proven 34-knot figure-8 template to new field landmarks.

    Preserves the topology and curvature smoothness of `task1_dec18.json` while shifting:
      - Start pose `[x0, y0]` (knot 0)
      - Outbound & return crosswalk corridor (`near_edge_xy`, `normal_deg`)
      - Cone A (`cones_xy[0]`, gates 2 & 5) and Cone B (`cones_xy[1]`, gates 3 & 4)
      - Signal approach & yellow box (`signal.stop_x`, lane Y)
      - East U-turn apex (`east_uturn_x`)
      - Finish yellow box target (`finish_target_xy`, knot 33)
    """
    knots = np.array(template_cfg['knots_txy'], dtype=float)
    u = knots[:, 0].copy()
    xy = knots[:, 1:].copy()

    t_cones = template_cfg['cones_xy']
    t_walk = template_cfg['crosswalk']['near_edge_xy']
    t_sig = template_cfg['signal']
    t_start = xy[0].copy()
    t_finish = xy[-1].copy()
    t_uturn_x = float(np.max(xy[:, 0]))

    n_cones = landmarks['cones_xy']
    n_walk = landmarks['crosswalk']['near_edge_xy']
    n_sig = landmarks['signal']
    n_finish_box = landmarks['finish']

    start_xy = landmarks.get('start_xy')
    if start_xy is None:
        start_xy = t_start.tolist()
    finish_xy = landmarks.get('finish_xy')
    if finish_xy is None:
        # Center asymmetric stop_body (front=0.31 facing -X, rear=0.27 toward +X) inside finish box:
        fx = 0.5 * (n_finish_box['box_x'][0] + n_finish_box['box_x'][1]) + 0.02
        fy = 0.5 * (n_finish_box['box_y'][0] + n_finish_box['box_y'][1])
        finish_xy = [round(fx, 4), round(fy, 4)]

    if east_uturn_x is None:
        # Shift east U-turn proportionally with cone B unless explicitly specified.
        east_uturn_x = t_uturn_x + (n_cones[1][0] - t_cones[1][0])

    # 1D piecewise-linear monotone X warp anchored at key field X stations, then smoothed:
    src_x = np.array([
        min(t_finish[0], t_start[0]) - 0.5,
        0.5 * (t_finish[0] + t_start[0]),
        t_walk[0],
        t_cones[0][0],
        t_sig['stop_x'],
        t_cones[1][0],
        t_uturn_x,
        t_uturn_x + 1.0,
    ], dtype=float)
    dst_x = np.array([
        min(finish_xy[0], start_xy[0]) - 0.5,
        0.5 * (finish_xy[0] + start_xy[0]),
        n_walk[0],
        n_cones[0][0],
        n_sig['stop_x'],
        n_cones[1][0],
        east_uturn_x,
        east_uturn_x + 1.0,
    ], dtype=float)
    # Ensure strict monotonicity of src_x for np.interp
    order = np.argsort(src_x)
    src_x, dst_x = src_x[order], dst_x[order]
    for idx in range(1, len(src_x)):
        if src_x[idx] <= src_x[idx - 1] + 0.05:
            src_x[idx] = src_x[idx - 1] + 0.05
        if dst_x[idx] <= dst_x[idx - 1] + 0.05:
            dst_x[idx] = dst_x[idx - 1] + 0.05

    xy[:, 0] = np.interp(xy[:, 0], src_x, dst_x)

    # Smooth knot-index Y adjustments for each functional segment of the 34-knot figure-8:
    dy_start = start_xy[1] - t_start[1]
    dy_walk = n_walk[1] - t_walk[1]
    dy_cone_a = n_cones[0][1] - t_cones[0][1]
    dy_cone_b = n_cones[1][1] - t_cones[1][1]
    t_sig_cy = 0.5 * (t_sig['box_y'][0] + t_sig['box_y'][1])
    n_sig_cy = 0.5 * (n_sig['box_y'][0] + n_sig['box_y'][1])
    dy_sig = n_sig_cy - t_sig_cy
    dy_finish = finish_xy[1] - t_finish[1]

    ctrl_idx = np.array([0, 3, 7, 10, 13, 14, 17, 19, 22, 26, 30, 33], dtype=float)
    ctrl_dy = np.array([
        dy_start,
        dy_walk,
        0.5 * (dy_walk + dy_cone_a),
        dy_cone_a,
        dy_sig,
        dy_sig,
        0.5 * (dy_sig + dy_cone_b),
        dy_cone_b,
        dy_cone_a,
        0.5 * (dy_cone_a + dy_walk),
        dy_walk,
        dy_finish,
    ], dtype=float)
    xy[:, 1] += np.interp(np.arange(len(xy), dtype=float), ctrl_idx, ctrl_dy)

    # Exact endpoints
    xy[0] = start_xy
    xy[1, 0] = max(xy[0, 0] + 0.30, xy[1, 0])
    xy[1, 1] = xy[0, 1] + 0.7 * (xy[1, 1] - xy[0, 1])
    xy[-1] = finish_xy
    xy[-2, 0] = max(xy[-1, 0] + 0.45, xy[-2, 0])
    xy[-2, 1] = xy[-1, 1] + 0.5 * (xy[-2, 1] - xy[-1, 1])

    # Recompute knot parameter u proportional to chord length while keeping average speed ~1.0
    chords = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    chords = np.maximum(chords, 0.18)
    new_u = np.r_[0.0, np.cumsum(chords)]
    return np.column_stack((new_u, xy)).round(7).tolist(), finish_xy


def refine_all_knots(cfg: dict, walls: np.ndarray, cell: float, car: dict):
    """Two-stage constrained spline optimization against the new map's walls + gate constraints."""
    knots = np.array(cfg['knots_txy'], dtype=float)
    u = knots[:, 0]
    base = knots[:, 1:].copy()
    k = len(base)
    v = np.unique(np.r_[u, np.arange(0, u[-1], 0.05)])
    bc = ((1, np.zeros(k)), (1, np.zeros(k)))
    basis = CubicSpline(u, np.eye(k), bc_type=bc)
    end = CubicSpline(u, np.zeros_like(base), bc_type=((1, (1., 0.)), (1, (-1., 0.))))
    B, C, D = [basis(v, i) for i in range(3)]
    P, Q, R = [end(v, i) for i in range(3)]

    tree = cKDTree(walls)
    seed = np.einsum('ij,jk->ik', B, base) + P
    near = tree.query_ball_point(seed, 1.05)
    counts = [len(n) for n in near]
    if sum(counts) > 0:
        pair = np.repeat(np.arange(len(seed)), counts)
        cells = walls[np.concatenate([np.asarray(n, int) for n in near])]
    else:
        pair = np.zeros(0, dtype=int)
        cells = np.zeros((0, 2), dtype=float)
    base_dir = np.einsum('ij,jk->ik', C, base) + Q
    if len(pair):
        rel = cells - seed[pair]
        side_index = 2 * pair + (rel[:, 1] * base_dir[pair, 0] > rel[:, 0] * base_dir[pair, 1])
    else:
        side_index = np.zeros(0, dtype=int)

    front, rear = car['body_front_m'], car['body_rear_m']
    side = max(car['body_left_m'], car['body_right_m'])
    left, right = np.array(cfg['steer_limits_deg']) * 2000 / 180 / 280 * car['curvature_per_cmd']

    # Soft gate attractors so cone passes, crosswalk perpendicularity & signal stop stay centered:
    (ax, ay), (bx, by) = cfg['cones_xy']
    sig = cfg['signal']
    sig_cy = 0.5 * (sig['box_y'][0] + sig['box_y'][1])

    def residual(x):
        y = base.copy()
        y[1:-1] = x.reshape((-1, 2))
        point = np.einsum('ij,jk->ik', B, y) + P
        tangent = np.einsum('ij,jk->ik', C, y) + Q
        dd = np.einsum('ij,jk->ik', D, y) + R
        norm = np.maximum(np.linalg.norm(tangent, axis=1), 1e-6)
        curv = (tangent[:, 0] * dd[:, 1] - tangent[:, 1] * dd[:, 0]) / norm ** 3
        heading = task1_line.body_heading(tangent / norm[:, None], curv, cfg['rear_axle_offset_m'])

        shortest = np.full(2 * len(point), 1.0)
        if len(pair):
            dx, dy = (cells - point[pair]).T
            c, sn = heading[pair].T
            a, b = c * dx + sn * dy, c * dy - sn * dx
            d2 = np.maximum(0., np.maximum(a - front, -a - rear)) ** 2 + np.maximum(0., abs(b) - side) ** 2
            np.minimum.at(shortest, side_index, d2)
        clearance = np.sqrt(shortest) - cell / np.sqrt(2.)
        turn = np.maximum(np.maximum(curv - left + .035, -curv - right + .035), 0.)
        slew = np.maximum(abs(np.diff(curv)) - 2.1 * np.diff(v) * norm[:-1], 0.)

        # Ensure cone corridors and signal box Y remain on the legal side:
        cone2_pen = max(0., (ay + 0.35) - y[10, 1]) * 30.0
        cone4_pen = max(0., (by + 0.35) - y[19, 1]) * 30.0
        cone5_pen = max(0., y[22, 1] - (ay - 0.35)) * 30.0
        sig_pen = abs(y[13, 1] - sig_cy) * 8.0 + max(0., y[14, 1] - (by - 0.35)) * 30.0

        return np.r_[
            np.maximum(.12 - clearance, 0) * 16,
            np.maximum(.070 - clearance, 0) * 95,
            turn * 85,
            slew * 16,
            curv * .25,
            np.diff(curv) * 2.0,
            np.sqrt(norm) * .7,
            np.minimum(norm - .50, 0) * 14,
            (y - base).ravel() * .75,
            [cone2_pen, cone4_pen, cone5_pen, sig_pen],
        ]

    center = base[1:-1].ravel()
    res = least_squares(residual, center, bounds=(center - .42, center + .42),
                        max_nfev=75, ftol=1e-5, xtol=1e-5)
    knots[1:-1, 1:] = res.x.reshape((-1, 2))
    fitted = knots.round(7).tolist()
    return task1_line.refine_signal(fitted, walls, cfg, car, cell)


def boundary_walls(pgm_path: Path, yaml_path: Path) -> np.ndarray:
    """Extract only boundary non-free cells (adjacent to at least one free cell) for fast fitting.

    Interior unknown blocks behind exterior barriers never affect closest-wall clearance as long as
    every free-to-nonfree boundary cell is retained, reducing least_squares pair count by >20x.
    """
    w, h, raw = read_pgm(str(pgm_path))
    res, (ox, oy) = read_map_yaml(str(yaml_path))
    img = np.frombuffer(raw, dtype=np.uint8).reshape(h, w)
    free = (img >= 250)
    nonfree = ~free
    p = np.pad(free, 1, mode='constant', constant_values=False)
    adj_free = (
        p[1:-1, :-2] | p[1:-1, 2:] | p[:-2, 1:-1] | p[2:, 1:-1] |
        p[:-2, :-2] | p[:-2, 2:] | p[2:, :-2] | p[2:, 2:]
    )
    rows, cols = np.nonzero(nonfree & adj_free)
    if len(rows) == 0:
        rows, cols = np.nonzero(nonfree)
    return np.column_stack((cols * res + ox, (h - rows) * res + oy))


def build_live_course(field_yaml: Path, landmarks: dict, out_dir: Path, *,
                      speeds=(0.55, 0.95), skip_walk_back: bool = False):
    """Fit, validate, and simulate live Task 1 plans on a rectified 5 cm field map."""
    t0 = time.monotonic()
    field_yaml = Path(field_yaml)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    template = json.loads(TEMPLATE_DESIGN.read_text(encoding='utf-8'))
    base_meta, walls, cell = training.field_data(field_yaml, verify_knots=False)
    if abs(cell - 0.05) > 1e-6:
        raise ValueError(f'Map resolution must be 0.05 m (got {cell}); run rectify_map first.')

    surf_walls = boundary_walls(field_yaml.with_suffix('.pgm'), field_yaml)
    # Also add virtual cones (radius ~0.10m) as wall points during fitting so the spline never clips a cone!
    cone_pts = []
    for cx, cy in landmarks['cones_xy']:
        for ang in np.linspace(0, 2 * math.pi, 16, endpoint=False):
            cone_pts.append([cx + 0.11 * math.cos(ang), cy + 0.11 * math.sin(ang)])
    fit_walls = np.vstack((surf_walls, np.asarray(cone_pts, float))) if cone_pts else surf_walls

    # Determine east U-turn apex from occupied wall near east end if not explicitly given
    east_uturn_x = landmarks.get('east_uturn_x')
    if east_uturn_x is None:
        w_pgm, h_pgm, raw_pgm = read_pgm(str(field_yaml.with_suffix('.pgm')))
        res_y, (ox, oy) = read_map_yaml(str(field_yaml))
        img = np.frombuffer(raw_pgm, dtype=np.uint8).reshape(h_pgm, w_pgm)
        occ_r, occ_c = np.nonzero(img == 0)
        if len(occ_c):
            occ_x = occ_c * res_y + ox
            occ_y = (h_pgm - occ_r) * res_y + oy
            east_band = occ_x[(occ_x > landmarks['cones_xy'][1][0] + 0.6) &
                              (occ_x < landmarks['cones_xy'][1][0] + 3.5) &
                              (occ_y > -0.8) & (occ_y < 2.2)]
            if len(east_band) >= 5:
                east_wall_x = float(np.percentile(east_band, 20))
                east_uturn_x = max(landmarks['cones_xy'][1][0] + 0.95, east_wall_x - 0.72)

    warped_knots, finish_xy = warp_template_knots(template, landmarks, east_uturn_x=east_uturn_x)

    cfg = {
        'pgm_sha256': base_meta['pgm_sha256'],
        'yaml_sha256': base_meta['yaml_sha256'],
        'cones_xy': landmarks['cones_xy'],
        'crosswalk': dict(landmarks['crosswalk']),
        'signal': dict(landmarks['signal']),
        'finish': dict(landmarks['finish']),
        'trigger_x': float(landmarks['trigger_x']),
        'steer_limits_deg': landmarks.get('steer_limits_deg', template['steer_limits_deg']),
        'longitudinal_accel': float(landmarks.get('longitudinal_accel', template['longitudinal_accel'])),
        'rear_axle_offset_m': float(landmarks.get('rear_axle_offset_m', template['rear_axle_offset_m'])),
        'coast_delay_s': float(landmarks.get('coast_delay_s', template['coast_delay_s'])),
        'release_delay_s': float(landmarks.get('release_delay_s', template['release_delay_s'])),
        'approach_anchor_xy': warped_knots[0][1:],
        'finish_target_xy': finish_xy,
        'clean_walls': True,
        'allow_clean_map': True,
        'skip_walk_back': bool(skip_walk_back),
        'knots_txy': warped_knots,
        'observed_cells_5cm': landmarks.get('observed_cells_5cm', []),
    }

    car = ackermann.load_params()
    cfg['knots_txy'] = refine_all_knots(cfg, fit_walls, cell, car)

    design_path = out_dir / 'design_live.json'
    design_path.write_text(json.dumps(cfg, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')

    plans = {}
    reports = {}
    for spd in speeds:
        data = task1_sim.build(cfg, field=field_yaml, vmax=float(spd),
                               start_survey=None, skip_walk_back=skip_walk_back)
        plan = data[0]
        validate_plan(plan, armed=True)
        sim_rep, sim_events, _ = task1_sim.simulate(data, red_s=5.0, esc=True)
        tag = f"{int(round(spd * 100)):03d}"
        plan_path = out_dir / f"plan_live_{tag}.json"
        plan_path.write_text(json.dumps(plan, allow_nan=False), encoding='utf-8')
        plans[tag] = plan
        reports[tag] = dict(sim_rep, plan_path=str(plan_path), events=sim_events)

    # Also write convenient aliases plan_safe.json (lowest speed) and plan_fast.json (highest speed)
    sorted_tags = sorted(plans.keys(), key=lambda k: int(k))
    (out_dir / 'plan_safe.json').write_text(json.dumps(plans[sorted_tags[0]], allow_nan=False), encoding='utf-8')
    (out_dir / 'plan_fast.json').write_text(json.dumps(plans[sorted_tags[-1]], allow_nan=False), encoding='utf-8')

    elapsed = round(time.monotonic() - t0, 3)
    primary = plans[sorted_tags[0]]
    return {
        'ok': all(r['ok'] for r in reports.values()),
        'elapsed_s': elapsed,
        'design_path': str(design_path),
        'field_yaml': str(field_yaml),
        'square_gap_m': round(primary['square_gap'], 4),
        'circle_gap_m': round(primary['circle_gap'], 4),
        'skip_walk_back': bool(skip_walk_back),
        'reports': reports,
        'track_xy': [[r[1], r[2], r[3], r[5]] for r in primary['track'][::2]],
        'events': primary['events'],
        'knots_txy': cfg['knots_txy'],
    }


def default_competition_landmarks():
    """Default landmarks matching the national finals specification (1.0 m light trigger, standard crosswalk)."""
    tpl = json.loads(TEMPLATE_DESIGN.read_text(encoding='utf-8'))
    light_x = tpl['cones_xy'][1][0]  # 13.23 m (light aligned with cone B's X plane)
    sig_preset = make_signal_preset_1m(light_x, lane_center_y=-0.56, trigger_dist_m=1.00)
    return {
        'start_xy': [0.35, 1.00],
        'crosswalk': {'near_edge_xy': [3.43, 0.54], 'normal_deg': -24.0, 'depth_m': 0.297},
        'cones_xy': [[10.20, 0.76], [13.23, 0.76]],
        'trigger_x': sig_preset['trigger_x'],
        'signal': sig_preset['signal'],
        'finish': {'box_x': [-0.30, 0.50], 'box_y': [-0.30, 0.50]},
    }


def map_png_bytes(pgm_path: Path):
    """Encode PGM to PNG bytes using cv2 or minimal pure-Python zlib PNG fallback."""
    w, h, raw = read_pgm(str(pgm_path))
    img = np.frombuffer(raw, dtype=np.uint8).reshape(h, w)
    try:
        import cv2
        ok, buf = cv2.imencode('.png', img)
        if ok:
            return bytes(buf)
    except ImportError:
        pass
    import struct
    import zlib
    raw_rows = b''.join(b'\x00' + img[r].tobytes() for r in range(h))
    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)
    ihdr = struct.pack('>IIBBBBB', w, h, 8, 0, 0, 0, 0)
    return b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', ihdr) + chunk(b'IDAT', zlib.compress(raw_rows, 6)) + chunk(b'IEND', b'')


def push_live_to_car(field_yaml: Path, out_dir: Path):
    """Upload rectified map (.pgm/.yaml), plan_safe.json, plan_fast.json, and updated task1 scripts to car."""
    import subprocess
    import car_ssh
    cfg, err = car_ssh.load_car_cfg()
    if err:
        return {'ok': False, 'error': car_ssh.car_hint(err)}
    ws = car_ssh.car_remote_ws(cfg)
    files = [
        Path(field_yaml).with_suffix('.pgm'),
        Path(field_yaml).with_suffix('.yaml'),
        Path(out_dir) / 'plan_safe.json',
        Path(out_dir) / 'plan_fast.json',
        HERE / 'ackermann.py',
        HERE / 'car_params.json',
        HERE / 'scan_match.py',
        HERE / 'task1_race.py',
        HERE / 'task1_ros.py',
        HERE.parent / 'car' / 'yolo_traffic_light_node.py',
        HERE.parent / 'car' / 'task1_crosswalk.py',
        HERE.parent / 'car' / 'task1_signal.py',
    ]
    uploaded = []
    for f in files:
        if not f.exists():
            return {'ok': False, 'error': f'missing local file: {f}'}
        rc, output = car_ssh.car_upload(cfg, str(f), f"{ws}/{f.name}", timeout=30)
        if rc != 0:
            return {'ok': False, 'error': f"scp {f.name} failed: {output.strip()}"}
        uploaded.append(f.name)
    return {'ok': True, 'remote_ws': ws, 'uploaded': uploaded}


def pull_map_from_car(remote_name: str, dest_dir: Path):
    """Pull <remote_name>.pgm and <remote_name>.yaml from ~/racecar/ (or ~/racecar/maps/) on the car."""
    import subprocess
    import car_ssh
    cfg, err = car_ssh.load_car_cfg()
    if err:
        return {'ok': False, 'error': car_ssh.car_hint(err)}
    ws = car_ssh.car_remote_ws(cfg)
    dest_dir = Path(dest_dir)
    dest_dir.mkdir(parents=True, exist_ok=True)
    stem = Path(remote_name).stem
    for subdir in ('', 'maps/', 'src/racecar/map/', 'src/racecar/maps/'):
        ok_both = True
        for ext in ('.pgm', '.yaml'):
            remote_path = f"{ws}/{subdir}{stem}{ext}"
            local_path = dest_dir / f"{stem}{ext}"
            rc, _output = car_ssh.car_download(cfg, remote_path, str(local_path), timeout=30)
            if rc != 0 or not local_path.exists():
                ok_both = False
                break
        if ok_both:
            return {'ok': True, 'field_yaml': str(dest_dir / f"{stem}.yaml")}
    return {'ok': False, 'error': f'Could not find {stem}.pgm/.yaml in {ws}/ or {ws}/maps/'}


def car_console_request(path: str, *, post: bool = False):
    """Call the car's existing local web-console API over SSH, returning its JSON response."""
    import car_ssh
    cfg, err = car_ssh.load_car_cfg()
    if err:
        return {'ok': False, 'error': car_ssh.car_hint(err)}
    rc, output = car_ssh.car_exec(
        cfg, f"curl -sS {'-X POST ' if post else ''}http://127.0.0.1:8088{shlex.quote(path)}",
        timeout=20)
    if rc != 0:
        return {'ok': False, 'error': output.strip() or '无法连接车端控制台 8088'}
    try:
        payload = json.loads(output)
    except json.JSONDecodeError:
        return {'ok': False, 'error': f'车端控制台返回了无法识别的内容：{output[:300]}'}
    if not payload.get('ok', False):
        return {'ok': False, 'error': payload.get('msg') or payload.get('error') or str(payload)}
    return payload


def ensure_car_stack_on_car(cfg, ws: str):
    """Reuse a complete driver/lidar/IMU stack, or start Run_car directly over SSH."""
    import car_ssh
    stack_pidfile = f'{ws}/.task1_car_stack.pid'
    stack_log = f'{ws}/task1_car_stack.log'
    qws = shlex.quote(ws)
    qpid = shlex.quote(stack_pidfile)
    qlog = shlex.quote(stack_log)
    inner_start = (
        f'. /opt/ros/humble/setup.bash 2>/dev/null || exit 8; '
        f'cd {qws} || exit 7; '
        '. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null || exit 9; '
        'exec ros2 launch racecar Run_car.launch.py'
    )
    command = (
        "driver=$(pgrep -f '[r]acecar_driver_node' | head -1 || true); "
        "lidar=$(pgrep -f '[l]slidar_driver_node' | head -1 || true); "
        "imu=$(pgrep -f '[p]ublisher_imu_node' | head -1 || true); "
        'if [ -n "$driver" ] && [ -n "$lidar" ] && [ -n "$imu" ]; then '
        'echo "底盘、雷达和 IMU 已运行"; '
        'elif [ -n "$driver$lidar$imu" ]; then '
        'echo "底盘节点不完整；为避免重复启动，请先在车端检查 Run_car"; exit 6; '
        'else '
        f"nohup bash -c {shlex.quote(inner_start)} "
        f">{qlog} 2>&1 </dev/null & echo $! > {qpid}; "
        'ready=0; for i in $(seq 1 20); do '
        "if pgrep -f '[r]acecar_driver_node' >/dev/null && "
        "pgrep -f '[l]slidar_driver_node' >/dev/null && "
        "pgrep -f '[p]ublisher_imu_node' >/dev/null; then ready=1; break; fi; "
        'sleep 1; done; '
        f'if [ "$ready" != 1 ]; then tail -n 30 {qlog}; exit 10; fi; '
        'echo "底盘、雷达和 IMU 已启动"; fi'
    )
    rc, output = car_ssh.car_exec(cfg, command, timeout=25)
    if rc != 0:
        return {'ok': False, 'error': output.strip() or '底盘与传感器准备失败'}
    return {'ok': True, 'message': output.strip(), 'log': stack_log}


def start_task1_on_car(speed: str, field_name: str = 'field_live'):
    """Start the selected, already-uploaded task plan and its horizontal-light camera node."""
    if speed not in ('safe', 'fast'):
        return {'ok': False, 'error': '路线选择无效'}
    if not field_name or not all(c.isalnum() or c in '_-' for c in field_name):
        return {'ok': False, 'error': '地图文件名无效'}
    import car_ssh
    cfg, err = car_ssh.load_car_cfg()
    if err:
        return {'ok': False, 'error': car_ssh.car_hint(err)}
    ws = car_ssh.car_remote_ws(cfg)
    plan = f'{ws}/plan_{speed}.json'
    field = f'{ws}/{field_name}.yaml'
    map_pgm = f'{ws}/{field_name}.pgm'
    pidfile = f'{ws}/.task1_live.pid'
    preflight = (
        f'test -s {shlex.quote(plan)} && test -s {shlex.quote(field)} && test -s {shlex.quote(map_pgm)} || '
        f'{{ echo "缺少已推送的路线或地图"; exit 2; }}; '
        f'if test -s {shlex.quote(pidfile)} && kill -0 "$(cat {shlex.quote(pidfile)})" 2>/dev/null; '
        f'then echo "任务一已经在运行"; exit 3; fi'
    )
    rc, output = car_ssh.car_exec(cfg, preflight, timeout=10)
    if rc != 0:
        return {'ok': False, 'error': output.strip() or '发车预检失败'}
    base = ensure_car_stack_on_car(cfg, ws)
    if not base.get('ok'):
        return {'ok': False, 'error': '底盘与传感器启动失败：' + base.get('error', '未知错误')}
    logfile = f'{ws}/task1_live.log'
    # Repeat checks immediately before launch to reduce the window for duplicate starts.
    script = (
        f'test -s {shlex.quote(plan)} && test -s {shlex.quote(field)} && test -s {shlex.quote(map_pgm)} || '
        f'{{ echo "缺少已推送的路线或地图"; exit 2; }}; '
        f'if test -s {shlex.quote(pidfile)} && kill -0 "$(cat {shlex.quote(pidfile)})" 2>/dev/null; '
        f'then echo "任务一已经在运行"; exit 3; fi; '
        f"nohup bash -c 'trap \"kill $task $cam 2>/dev/null || true\" EXIT TERM INT; "
        f"source /opt/ros/humble/setup.bash 2>/dev/null; "
        f"source {shlex.quote(ws + '/install/setup.bash')} 2>/dev/null; "
        f"python3 -u {shlex.quote(ws + '/yolo_traffic_light_node.py')} --ros-args -p light_backend:=horizontal & cam=$!; "
        f"python3 {shlex.quote(ws + '/task1_ros.py')} {shlex.quote(plan)} --field {shlex.quote(field)} & task=$!; wait $task' "
        f'>{shlex.quote(logfile)} 2>&1 </dev/null & echo $! > {shlex.quote(pidfile)}; '
        f'sleep 1; kill -0 "$(cat {shlex.quote(pidfile)})" 2>/dev/null || '
        f'{{ cat {shlex.quote(logfile)}; rm -f {shlex.quote(pidfile)}; exit 4; }}; echo 已启动'
    )
    rc, output = car_ssh.car_exec(cfg, script, timeout=12)
    if rc != 0:
        return {'ok': False, 'error': output.strip() or '任务一启动失败'}
    return {'ok': True, 'message': output.strip(), 'plan': f'plan_{speed}.json', 'log': logfile}


def stop_task1_on_car():
    """Stop only the process recorded by this workflow's pid file."""
    import car_ssh
    cfg, err = car_ssh.load_car_cfg()
    if err:
        return {'ok': False, 'error': car_ssh.car_hint(err)}
    ws = car_ssh.car_remote_ws(cfg)
    pidfile = f'{ws}/.task1_live.pid'
    script = (f'if test -s {shlex.quote(pidfile)}; then '
              f'pid="$(cat {shlex.quote(pidfile)})"; kill -TERM "$pid" 2>/dev/null || true; '
              f'rm -f {shlex.quote(pidfile)}; echo 已发送停止信号; '
              f'else echo 任务一没有通过本向导启动; fi')
    rc, output = car_ssh.car_exec(cfg, script, timeout=10)
    return {'ok': rc == 0, 'message': output.strip(), 'error': output.strip() if rc else ''}


def console_handler(initial_field: Path, out_dir: Path):
    pc_dir = str(HERE.parent / 'pc')
    if pc_dir not in sys.path:
        sys.path.insert(0, pc_dir)
    import local_console
    from competition_client import CarClient, checksums
    lock = threading.RLock()
    state = {
        'raw_field': Path(initial_field),
        'active_field': Path(initial_field),
        'out_dir': Path(out_dir),
        'landmarks': default_competition_landmarks(),
        'skip_walk_back': False,
        'last_build': None,
        'pushed': False,
        'built_landmarks': None,
        'built_skip_walk_back': None,
        'retry': None,
        'instance': '',
        'version': '',
        'checksums': None,
        'map_id': uuid.uuid4().hex,
    }
    html_path = HERE / 'task1_live.html'

    def invalidate():
        state.update(last_build=None, pushed=False, checksums=None, version='')

    class Handler(local_console.Handler):
        def log_message(self, fmt, *args):
            pass

        def do_GET(self):
            parsed = urllib.parse.urlparse(self.path)
            if parsed.path in ('/api/state', '/api/map.png'):
                with lock:
                    try:
                        return self._get(parsed)
                    except (ValueError, OSError, IndexError) as exc:
                        return self._json({'ok': False, 'error': str(exc)}, 400)
            return self._get(parsed)

        def _get(self, parsed):
            if parsed.path == '/local/health':
                return self._json(dict(ok=True, mode='local', version=local_console.VERSION,
                                       capabilities=['cars', 'probe', 'discover', 'task1']))
            if parsed.path == '/planner':
                body = html_path.read_bytes()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if parsed.path == '/api/state':
                fy = state['active_field']
                if not fy.is_file() or not fy.with_suffix('.pgm').is_file():
                    return self._json({'ok': False, 'error': '请先完成建图或拉取地图'}, 409)
                w, h, _ = read_pgm(str(fy.with_suffix('.pgm')))
                res, (ox, oy) = read_map_yaml(str(fy.with_suffix('.yaml')))
                est_deg = estimate_wall_angle_deg(fy.with_suffix('.pgm'), fy.with_suffix('.yaml'))
                self._json({
                    'field_yaml': str(fy),
                    'map_id': state['map_id'],
                    'raw_field': str(state['raw_field']),
                    'map': {'w': w, 'h': h, 'res': res, 'ox': ox, 'oy': oy, 'est_wall_deg': est_deg},
                    'landmarks': state['landmarks'],
                    'skip_walk_back': state['skip_walk_back'],
                    'last_build': state['last_build'],
                    'pushed': state['pushed'],
                    'version': state['version'],
                    'instance': state['instance'],
                })
                return
            if parsed.path == '/api/map.png':
                if self._q().get('map_id') != state['map_id']:
                    return self._json({'ok': False, 'error': '地图已更新，请刷新'}, 409)
                png = map_png_bytes(state['active_field'].with_suffix('.pgm'))
                self.send_response(200)
                self.send_header('Content-Type', 'image/png')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(png)))
                self.end_headers()
                self.wfile.write(png)
                return
            return super().do_GET()

        def do_POST(self):
            host = self.headers.get('Host', '')
            if (self.headers.get('Origin', 'http://' + host) != 'http://' + host
                    or self.headers.get_content_type() != 'application/json'):
                self.close_connection = True
                return self._json({'ok': False, 'error': '需要本地控制台 JSON 请求'}, 403)
            if self.path.startswith('/local/'):
                return super().do_POST()
            body = self._body_json()
            if not isinstance(body, dict) or not lock.acquire(blocking=False):
                return self._json({'ok': False, 'error': '正在处理另一项操作，请稍后重试'}, 409)
            try:
                self._planner(body)
            except Exception as exc:
                self._json({'ok': False, 'error': str(exc)}, 400)
            finally:
                lock.release()

        def _planner(self, body):
            instance = body.get('instance', '')
            if self.path in ('/api/map_action', '/api/pull_map'):
                car = CarClient(instance)
                action = body.get('action')
                name = str(body.get('name', '')).strip()
                if self.path == '/api/pull_map':
                    name = str(body.get('remote_name', '')).strip()
                    res = dict(ok=True, field_yaml=str(car.download(name, state['out_dir'])))
                elif action in ('save', 'retry'):
                    retry = None
                    if action == 'retry':
                        old = state['retry']
                        if not old or (instance, name) != old[:2]:
                            raise ValueError('没有匹配的待下载地图')
                        retry = old[2]
                    res = car.finish_map(name, state['out_dir'], retry)
                    state['retry'] = (instance, res['name'], res.pop('retry')) if res.get('retry') else None
                    res['retry'] = bool(state['retry'])
                else:
                    raise ValueError('建图启停请使用车端接口')
                if res.get('field_yaml'):
                    invalidate()
                    field = Path(res['field_yaml'])
                    state.update(raw_field=field, active_field=field, instance=instance, retry=None,
                                 map_id=uuid.uuid4().hex, landmarks=default_competition_landmarks(), skip_walk_back=False)
                return self._json(res, 200 if res['ok'] else 502)
            if self.path in ('/api/rectify', '/api/preset_1m', '/api/build', '/api/push_car'):
                if body.get('map_id') != state['map_id']:
                    raise ValueError('地图已在其他页面更新，请刷新后重新标注')
                if state['instance'] and instance != state['instance']:
                    raise ValueError('车辆或车端服务已变化，请重新拉取地图')
            if self.path == '/api/push_car':
                if not state['last_build'] or not state['last_build'].get('ok'):
                    raise ValueError('请先生成并通过路线校验')
                if (body.get('landmarks') != state['built_landmarks'] or
                        bool(body.get('skip_walk_back')) != state['built_skip_walk_back']):
                    raise ValueError('标注已变化，请重新生成并校验路线')
                res = CarClient(instance).deploy(state['active_field'], state['out_dir'], state['checksums'])
                state.update(pushed=True, version=res['version'], instance=instance)
                return self._json(res)
            if self.path in ('/api/rectify', '/api/preset_1m', '/api/build'):
                invalidate()
            try:
                if self.path == '/api/rectify':
                    rot = float(body.get('rotate_deg', 0.0))
                    sx = float(body.get('shift_x', 0.0))
                    sy = float(body.get('shift_y', 0.0))
                    clean = bool(body.get('clean_interior_unknown', True))
                    src = state['raw_field']
                    out_stem = state['out_dir'] / 'rectified' / uuid.uuid4().hex / 'field_live'
                    out_stem.parent.mkdir(parents=True)
                    meta = rectify_map(src, out_stem, rotate_deg=rot, shift_xy=(sx, sy),
                                       clean_interior_unknown=clean)
                    state['active_field'] = Path(meta['yaml_path'])
                    state['map_id'] = uuid.uuid4().hex
                    state['last_build'] = None
                    state['pushed'] = False
                    self._json({'ok': True, 'meta': meta})
                    return
                if self.path == '/api/preset_1m':
                    lx = float(body.get('light_x', state['landmarks']['cones_xy'][1][0]))
                    ly = float(body.get('lane_y', -0.56))
                    td = float(body.get('trigger_dist_m', 1.0))
                    preset = make_signal_preset_1m(lx, lane_center_y=ly, trigger_dist_m=td)
                    state['landmarks']['trigger_x'] = preset['trigger_x']
                    state['landmarks']['signal'] = preset['signal']
                    self._json({'ok': True, 'landmarks': state['landmarks']})
                    return
                if self.path == '/api/build':
                    landmarks = body['landmarks']
                    skip = bool(body.get('skip_walk_back'))
                    speeds = (.55, .95)
                    res = build_live_course(
                        state['active_field'],
                        landmarks,
                        state['out_dir'],
                        speeds=speeds,
                        skip_walk_back=skip,
                    )
                    if res['ok']:
                        state['checksums'] = checksums(state['active_field'], state['out_dir'])
                    state.update(landmarks=landmarks, skip_walk_back=skip, last_build=res)
                    state['built_landmarks'] = json.loads(json.dumps(state['landmarks']))
                    state['built_skip_walk_back'] = state['skip_walk_back']
                    state['pushed'] = False
                    self._json(res)
                    return
            except Exception as exc:
                self._json({'ok': False, 'error': str(exc)}, 400)
                return
            self._json({'ok': False, 'error': '请使用新版控制台，发车由车端统一管理'}, 404)

    return Handler


def serve_ui(initial_field: Path, out_dir: Path, host: str = '127.0.0.1', port: int = 8098):
    srv = ThreadingHTTPServer((host, port), console_handler(initial_field, out_dir))
    print(f"[task1_live] 统一比赛控制台已启动: http://{host}:{port}", flush=True)
    print(f"[task1_live] 当前地图: {initial_field} | 输出目录: {out_dir}", flush=True)
    srv.serve_forever()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--field', type=Path, default=training.FIELD.with_suffix('.yaml'),
                     help='input map .yaml (raw SLAM map or rectified 5cm map)')
    cli.add_argument('--out', type=Path, default=LIVE_DIR,
                     help='output directory for rectified map and plan_safe.json / plan_fast.json')
    cli.add_argument('--landmarks', type=Path, default=None,
                     help='optional JSON file with measured field landmarks')
    cli.add_argument('--rectify-deg', type=float, default=None,
                     help='rotate raw map by -deg (use "auto" via --auto-rectify)')
    cli.add_argument('--auto-rectify', action='store_true',
                     help='auto-detect dominant wall angle and rectify map to 0.05m grid')
    cli.add_argument('--shift-xy', type=float, nargs=2, default=[0.0, 0.0],
                     help='translate map origin in metres after rotation (dx dy)')
    cli.add_argument('--light-x', type=float, default=None,
                     help='apply 1.0m competition traffic light preset at X=light_x')
    cli.add_argument('--skip-walk-back', action='store_true',
                     help='build plan with return-leg crosswalk pass-through (no 3s stop)')
    cli.add_argument('--speeds', type=float, nargs='+', default=[0.55, 0.95],
                     help='target vmax list to build & verify (default: 0.55 safe, 0.95 fast)')
    cli.add_argument('--push', action='store_true',
                     help='upload map + plan_safe.json + plan_fast.json to car via car_ssh')
    cli.add_argument('--serve', action='store_true',
                     help='launch interactive local browser calibration UI')
    cli.add_argument('--port', type=int, default=8098)
    args = cli.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    active_field = args.field

    if args.auto_rectify or args.rectify_deg is not None or any(args.shift_xy):
        deg = args.rectify_deg
        if deg is None:
            deg = estimate_wall_angle_deg(active_field.with_suffix('.pgm'), active_field.with_suffix('.yaml'))
        meta = rectify_map(active_field, args.out / 'field_live',
                           rotate_deg=deg, shift_xy=args.shift_xy, clean_interior_unknown=True)
        active_field = Path(meta['yaml_path'])
        print(f"[rectify] angle={deg:.2f} deg, shift={args.shift_xy} -> {active_field}")

    if args.serve:
        serve_ui(active_field, args.out, port=args.port)
        return

    landmarks = (json.loads(args.landmarks.read_text(encoding='utf-8'))
                 if args.landmarks else default_competition_landmarks())
    if args.light_x is not None:
        preset = make_signal_preset_1m(args.light_x)
        landmarks['trigger_x'] = preset['trigger_x']
        landmarks['signal'] = preset['signal']

    res = build_live_course(active_field, landmarks, args.out,
                            speeds=tuple(args.speeds), skip_walk_back=args.skip_walk_back)
    print(json.dumps({k: v for k, v in res.items() if k not in ('track_xy', 'knots_txy')},
                     indent=2, ensure_ascii=False))
    if args.push:
        print(json.dumps(push_live_to_car(active_field, args.out), indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
