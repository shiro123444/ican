"""Task 1 paper-strip detector. No ROS, camera access or motion commands.

The input must be a full (uncropped) BGR image. Calibration maps normalized
image coordinates to metres forward and left of the centre of the *nose*.
"""
import argparse
from itertools import combinations
import json
import math
from pathlib import Path

import cv2
import numpy as np


def _papers(hsv, floor):
    h, w = hsv.shape[:2]
    mask = cv2.inRange(hsv, (0, 0, floor), (179, 74, 255))
    # A strip at a metre can be only a few pixels tall. Do not erode it,
    # impose a portrait aspect ratio, or assume that it is below mid-frame.
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    papers = []
    for contour in contours:
        x, y, bw, bh = cv2.boundingRect(contour)
        if (x <= 0 or x+bw >= w or y < .12*h or y+bh >= .97*h
                or not .018*w <= bw <= .33*w or not .012*h <= bh <= .33*h):
            continue
        area = cv2.contourArea(contour)
        if area < max(.00024*h*w, .16*bw*bh):
            continue
        hull = cv2.convexHull(contour)
        if area < .70*cv2.contourArea(hull):
            continue
        length = cv2.arcLength(hull, True)
        for epsilon in (.015, .025, .04):
            poly = cv2.approxPolyDP(hull, epsilon*length, True)
            if len(poly) <= 4:
                break
        if len(poly) != 4:
            continue
        corners = sorted(poly[:, 0].tolist(), key=lambda pt: pt[1])
        edges = []
        for (u, v), (a, b) in (corners[:2], corners[2:]):
            if abs(a-u) < .012*w or abs(b-v) > min(.55*bh, .55*abs(a-u)):
                break
            edges.append(((a+u+1)/(2*w), (b+v+1)/(2*h), abs(a-u)/w))
        if len(edges) == 2 and .60 <= edges[1][2]/edges[0][2] <= 2.4:
            far, near = edges
            papers.append((near[0], near[1], near[2], far[0], far[1]))
    return sorted(papers)


def _row(papers):
    """Find a regular row from at least three visible, separate paper strips."""
    if not 3 <= len(papers) <= 24:
        return []
    best = []
    best_score = (0, -1.)
    for left, middle, right in combinations(papers, 3):
        dx = right[0]-left[0]
        if dx < .10 or abs(right[1]-left[1]) > .48*dx:
            continue
        pitch = dx/2
        if abs(middle[0]-left[0]-pitch) > .32*pitch:
            continue
        slope = (right[1]-left[1])/dx
        # Find all compatible neighbours, allowing for perspective and a
        # missing strip. Reject alignment of unrelated bright patches.
        row = []
        for p in papers:
            if (abs(p[1]-left[1]-slope*(p[0]-left[0])) > .027
                    or not .23*pitch < p[2] < .82*pitch
                    or not .42 < (p[1]-p[4])/(middle[1]-middle[4]) < 2.4):
                continue
            if row and p[0]-row[-1][0] < .55*pitch:
                continue
            row.append(p)
        score = (len(row), -abs(middle[0]-.5))
        if (all(p in row for p in (left, middle, right))
                and row[0][0] < .62 and row[-1][0] > .38
                and score > best_score):
            best, best_score = row, score
    return best


def strip_row(frame):
    # Reflections on the light wooden floor may join all papers at V=185.
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    return _row(_papers(hsv, 225)) or _row(_papers(hsv, 185))


def _project(matrix, uv):
    homogeneous = np.column_stack((uv, np.ones(len(uv)))) @ matrix.T
    if np.any(np.abs(homogeneous[:, 2]) < 1e-8):
        raise ValueError('point on horizon')
    return homogeneous[:, :2]/homogeneous[:, 2:]


def _calibration_rows(frame):
    row = strip_row(frame)
    if len(row) < 3:
        raise ValueError('need three centred calibration strips')
    # A full training crossing may include more than three sheets. Use
    # the middle visible strip and its immediate neighbours in both views.
    centre = min(range(len(row)), key=lambda i: abs(row[i][0]-.5))
    if centre == 0 or centre == len(row)-1 or abs(row[centre][0]-.5)>.12:
        raise ValueError('centre the calibration strip on the nose')
    row = row[centre-1:centre+2]
    return [p[:2] for p in row], [p[3:] for p in row]


def _valid_target(far,near,depth,pitch):
    return (.35 <= near <= .90 and .90 <= far <= 1.30 and far-near >= .12
            and .20 <= depth <= .50 and .14 <= pitch <= .28)


def calibrate(far_frame, near_frame, distances=(1., .80), depth=.297, pitch=.21):
    """Three centred strips. Hold out the two inner edges for validation."""
    far, near = distances
    if not _valid_target(far,near,depth,pitch):
        raise ValueError('check calibration distances, strip depth and centre pitch in metres')
    if far_frame.shape != near_frame.shape:
        raise ValueError('different camera modes')
    front1, back1 = _calibration_rows(far_frame)
    front2, back2 = _calibration_rows(near_frame)
    pixels = np.array(front2+back1+front1+back2)
    ground = np.array([(x, y) for x in (near, far+depth, far, near+depth) for y in (pitch, 0., -pitch)])
    if np.any(pixels[:3, 1]-pixels[3:6, 1] < .025):
        raise ValueError('check distances, frame order and pitch')
    matrix, _ = cv2.findHomography(pixels[:6], ground[:6], 0)
    if matrix is None:
        raise ValueError('degenerate calibration')
    residual = np.linalg.norm(_project(matrix, pixels)-ground, axis=1)
    if not np.all(residual < .05):
        raise ValueError('ground check exceeds 5 cm: %.3f m' % residual.max())
    matrix, _ = cv2.findHomography(pixels, ground, 0)
    if matrix is None or not np.all(np.linalg.norm(_project(matrix, pixels)-ground, axis=1) < .05):
        raise ValueError('unstable ground projection')
    h, w = far_frame.shape[:2]
    return dict(model='task1-nose-v1', aspect=w/h, matrix=matrix.tolist(),
                distances_m=[far, near], depth_m=depth, pitch_m=pitch,
                check_max_m=float(residual[6:].max()))


def _valid_edge_target(far, near, check, pitch):
    return (.35 <= near <= .90 and .90 <= far <= 1.30 and .14 <= pitch <= .28
            and near + .08 <= check <= far - .08 and check >= .77)


def calibrate_edges(far_frames, near_frames, check_frames, distances, check, pitch):
    """Use only tape-measured approaching edges. Never train on the third pose.

    Multiple exposures at the same pose reduce quantization noise. The holdout
    and all individual exposures must pass, even when their median looks good.
    """
    far, near = distances
    if not _valid_edge_target(far, near, check, pitch):
        raise ValueError('need distinct measured near, intermediate and far distances')
    groups = (far_frames, near_frames, check_frames)
    if any(not len(frames) for frames in groups):
        raise ValueError('each measured distance needs at least one image')
    shape = far_frames[0].shape
    if any(im.shape != shape for frames in groups for im in frames):
        raise ValueError('different camera modes')
    samples = [np.asarray([_calibration_rows(im)[0] for im in frames]) for frames in groups]
    far_uv, near_uv = [np.median(group, axis=0) for group in samples[:2]]
    if np.any(near_uv[:, 1] - far_uv[:, 1] < .015):
        raise ValueError('check frame order and camera pitch')
    targets = [np.array([(x, y) for y in (pitch, 0., -pitch)]) for x in (far, near, check)]
    matrix, _ = cv2.findHomography(np.vstack((far_uv, near_uv)), np.vstack(targets[:2]), 0)
    if matrix is None or not np.isfinite(matrix).all() or np.linalg.matrix_rank(matrix) != 3:
        raise ValueError('degenerate calibration')
    errors = []
    for frames, expected in zip(samples, targets):
        delta = _project(matrix, frames.reshape(-1, 2)).reshape(frames.shape) - expected
        errors.append(float(np.linalg.norm(delta, axis=-1).max()))
    if not all(e < .05 for e in errors):
        raise ValueError('ground check exceeds 5 cm (far, near, independent): %s m' % errors)
    h, w = shape[:2]
    return dict(model='task1-nose-edges-v1', aspect=w/h, matrix=matrix.tolist(),
                distances_m=[far, near], pitch_m=pitch, check_distance_m=check,
                fit_max_m=max(errors[:2]), check_max_m=errors[2],
                frames_per_pose=[len(group) for group in groups])


def load_calibration(path):
    data = json.loads(Path(path).read_text())
    matrix = np.array(data['matrix'], dtype=float)
    far, near = data['distances_m']
    if data['model'] == 'task1-nose-edges-v1':
        valid = (_valid_edge_target(far, near, data['check_distance_m'], data['pitch_m'])
                 and 0 <= data['fit_max_m'] < .05)
    else:
        valid = (data['model'] == 'task1-nose-v1'
                 and _valid_target(far, near, data['depth_m'], data['pitch_m']))
    if (not valid or not 0 <= data['check_max_m'] < .05
            or not .4 < data['aspect'] < 2.5 or matrix.shape != (3, 3)
            or not np.isfinite(matrix).all() or np.linalg.matrix_rank(matrix) != 3):
        raise ValueError('invalid ground calibration')
    return data


def detect(frame, calibration=None):
    row = strip_row(frame)
    result = dict(count=len(row), points=[])
    if not row:
        return result
    result['near_uv'] = [[round(x, 5), round(y, 5)] for x, y, *_ in row]
    if calibration is None:
        return result
    h, w = frame.shape[:2]
    if not math.isclose(w/h, calibration['aspect'], rel_tol=.002):
        raise ValueError('camera aspect changed')
    ground = _project(np.asarray(calibration['matrix']), result['near_uv'])
    # Outside the measured band use pixel evidence only. Do not extrapolate
    # across the horizon or use strongly distorted peripheral strips.
    far, near = calibration['distances_m']
    # Tape-only calibration has no measured edge behind the far reference.
    lo, hi = max(.77, near-.03), min(1.32, far+calibration.get('depth_m', 0.)+.03)
    points = [(float(x), float(y)) for x, y in ground if lo <= x <= hi and abs(y) <= .42]
    if len(points) >= 3:
        result['points'] = points
    return result


def _read(path):
    frame = cv2.imread(str(path))
    if frame is None:
        raise ValueError('cannot read '+str(path))
    return frame


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frames', type=Path, nargs='+')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--calibrate', type=Path, help='write a new calibration JSON')
    group.add_argument('--calibration', type=Path, help='use an existing ground calibration')
    parser.add_argument('--distances-cm', nargs=2, type=float, default=(100,80), metavar=('FAR','NEAR'))
    parser.add_argument('--paper-cm', nargs=3, type=float, default=(29.7,10.5,10.5),
                        metavar=('LENGTH','WIDTH','GAP'))
    parser.add_argument('--edge-check-cm', type=float,
                        help='use near edges only, in three equal batches: far, near, independent check')
    args = parser.parse_args()
    if args.edge_check_cm is not None and not args.calibrate:
        parser.error('--edge-check-cm requires --calibrate')
    if args.calibrate:
        length,width,gap = args.paper_cm
        distances = [v/100 for v in args.distances_cm]
        pitch = (width+gap)/100
        if args.edge_check_cm is not None:
            if len(args.frames) % 3:
                parser.error('supply equal numbers of far, near and check frames')
            n = len(args.frames)//3
            batches = [list(map(_read, args.frames[i:i+n])) for i in range(0, len(args.frames), n)]
            calibration = calibrate_edges(*batches, distances, args.edge_check_cm/100, pitch)
        else:
            if len(args.frames) != 2:
                parser.error('supply the far frame followed by the near frame')
            calibration = calibrate(*map(_read, args.frames), distances=distances,
                                    depth=length/100, pitch=pitch)
        with args.calibrate.open('x') as out:
            json.dump(calibration, out, indent=2, allow_nan=False)
        print('check_max_m', calibration['check_max_m'])
    else:
        calibration = load_calibration(args.calibration) if args.calibration else None
    for path in args.frames:
        print(path, json.dumps(detect(_read(path), calibration), allow_nan=False))
