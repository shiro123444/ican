"""ROS 2 Task 1 autonomous race node.
Direct 100Hz IMU-gyro + vectorized sub-cell distance-field Lidar localization
(completely replaces broken rf2o_laser_odometry). Managed runs wait for explicit release.

No ROS imports or side effects when imported in an offline test.
"""
import argparse
from collections import deque
import hashlib
import json
import math
import os
from pathlib import Path
import time

import numpy as np

import ackermann
import scan_match as SM
from scan_match import Matcher
from task1_race import Race, Sample, WalkFrame, Command, inside_box


class FastImuScanLocalizer:
    """100 Hz IMU gyro heading + 10 Hz sub-cell bilinear distance-field scan matching."""
    def __init__(self, pgm_path: Path, yaml_path: Path, start_xyh, imu_yaw_sign=1.):
        w, h, raw = SM.read_pgm(str(pgm_path))
        res, (ox, oy) = SM.read_map_yaml(str(yaml_path))
        self.w, self.h, self.res, self.ox, self.oy = w, h, float(res), float(ox), float(oy)
        img = np.frombuffer(raw, dtype=np.uint8).reshape(h, w)
        free = (img == 254)
        padded = np.pad(free, 1, mode='constant', constant_values=False)
        surf = (img == 0) & (padded[1:-1, :-2] | padded[1:-1, 2:] | padded[:-2, 1:-1] | padded[2:, 1:-1])
        try:
            import cv2
            self._cv = cv2
            self.dt_grid = cv2.distanceTransform((~surf).astype(np.uint8), cv2.DIST_L2, 5).astype(np.float32) * self.res
        except ImportError:
            self._cv = None
            from scipy.ndimage import distance_transform_edt
            self.dt_grid = distance_transform_edt(~surf).astype(np.float32) * self.res

        self.nominal_start = (float(start_xyh[0]), float(start_xyh[1]), float(start_xyh[2]))
        self.initialized = False
        self.pose_x, self.pose_y, self.pose_yaw = self.nominal_start
        self.last_score = 0.0

        # IMU gyro integration state
        self.imu_yaw_sign = imu_yaw_sign
        self.imu_ready = False
        self._bias_buf = []
        self.gyro_bias = 0.0
        self.imu_yaw = 0.0
        self._last_imu_t = None
        self.imu_hist = deque(maxlen=250)  # (ros_t, mono_t, imu_yaw)

        # Scan tracking state
        self.scan_imu_yaw = 0.0
        self.last_scan_ros_t = None
        self.last_scan_mono_t = None
        self.v_forward = 0.0
        self.cum_jump_x = 0.0
        self.cum_jump_y = 0.0
        self.scan_pose_hist = deque(maxlen=20)  # (ros_t, x, y, yaw, cum_jump_x, cum_jump_y)
        self.mono_pose_hist = deque(maxlen=80)  # (mono_t, x, y, yaw)

        # Precompute the coarse and fine candidate grids.
        c_dx = np.linspace(-0.16, 0.16, 9, dtype=np.float32)
        c_dy = np.linspace(-0.16, 0.16, 9, dtype=np.float32)
        c_da = np.radians(np.linspace(-5.0, 5.0, 5, dtype=np.float32))
        self._coarse = tuple(a.ravel()[:, None] for a in np.meshgrid(c_dx, c_dy, c_da, indexing='ij'))

        self.recoveries = 0
        self._retry_after = -math.inf
        wide = np.linspace(-.45, .45, 11, dtype=np.float32)
        angles = np.radians(np.linspace(-15., 15., 7, dtype=np.float32))
        self._wide = tuple(a.reshape(-1, 1) for a in np.meshgrid(wide, wide, angles))

        # A smaller low-speed grid leaves time for denser beam sampling.
        near = (abs(self._coarse[0][:,0]) <= .12) & (abs(self._coarse[1][:,0]) <= .12)
        self._near = tuple(a[near] for a in self._coarse)

        f_dx = np.linspace(-0.03, 0.03, 7, dtype=np.float32)
        f_dy = np.linspace(-0.03, 0.03, 7, dtype=np.float32)
        f_da = np.radians(np.linspace(-1.5, 1.5, 5, dtype=np.float32))
        self._fine = tuple(a.ravel()[:, None] for a in np.meshgrid(f_dx, f_dy, f_da, indexing='ij'))

    def on_imu(self, ros_t: float, mono_t: float, wz: float):
        if not math.isfinite(wz):
            return
        wz *= self.imu_yaw_sign
        if not self.imu_ready:
            self._bias_buf.append(wz)
            if len(self._bias_buf) >= 30:
                self.gyro_bias = float(np.median(self._bias_buf))
                self.imu_ready = True
                self._last_imu_t = ros_t
                self._last_wz = wz - self.gyro_bias
                self.imu_hist.append((ros_t, mono_t, 0.0))
            return
        dt = ros_t - self._last_imu_t
        if dt <= 0.:
            return
        if dt > 0.25:
            dt = .02
        w_clean = wz - self.gyro_bias
        self.imu_yaw += 0.5 * (self._last_wz + w_clean) * dt
        self._last_wz = w_clean
        self._last_imu_t = ros_t
        self.imu_hist.append((ros_t, mono_t, self.imu_yaw))

    def _imu_at_ros(self, ros_t: float) -> float:
        if not self.imu_hist:
            return self.imu_yaw
        if ros_t <= self.imu_hist[0][0]:
            return self.imu_hist[0][2]
        if ros_t >= self.imu_hist[-1][0]:
            return self.imu_hist[-1][2]
        # Linear search from right (scan is typically 2-10 IMU samples old)
        prev_t, _, prev_y = self.imu_hist[-1]
        for t, _, y in reversed(self.imu_hist):
            if t <= ros_t:
                span = prev_t - t
                if span <= 1e-6:
                    return y
                alpha = (ros_t - t) / span
                return y + alpha * (prev_y - y)
            prev_t, prev_y = t, y
        return self.imu_yaw

    def _score_bilinear(self, wx, wy, keep_ratio=0.75):
        u = (wx - self.ox) / self.res
        v = self.h - (wy - self.oy) / self.res
        if self._cv is not None:
            # Keep the distance field interpolation in native code. The old
            # NumPy path allocated a dozen full matrices twice per scan.
            cv = self._cv
            d = cv.remap(self.dt_grid, u.astype(np.float32, copy=False),
                         v.astype(np.float32, copy=False), cv.INTER_LINEAR,
                         borderMode=cv.BORDER_CONSTANT, borderValue=1.5)
            k = max(1, int(keep_ratio*d.shape[1]))
            d.partition(k-1, axis=1)
            return d[:, :k].mean(axis=1)
        c0 = np.floor(u).astype(np.int32)
        r0 = np.floor(v).astype(np.int32)
        fu = (u - c0).astype(np.float32)
        fv = (v - r0).astype(np.float32)
        inb = (c0 >= 0) & (c0 < self.w - 1) & (r0 >= 0) & (r0 < self.h - 1)
        c0c = np.clip(c0, 0, self.w - 2)
        r0c = np.clip(r0, 0, self.h - 2)
        g = self.dt_grid
        d = ((1.0 - fv) * ((1.0 - fu) * g[r0c, c0c] + fu * g[r0c, c0c + 1]) +
             fv * ((1.0 - fu) * g[r0c + 1, c0c] + fu * g[r0c + 1, c0c + 1]))
        d = np.where(inb, d, 1.5)
        k = max(1, int(keep_ratio * d.shape[1]))
        part = np.partition(d, k - 1, axis=1)[:, :k]
        return part.mean(axis=1)

    def _extract_beams(self, angle_min, angle_inc, ranges, stride=4, sweep=0., yaw_rate=0.):
        rng = np.asarray(ranges, dtype=np.float32)
        n = len(rng)
        ang = np.float32(angle_min) + np.arange(n, dtype=np.float32) * np.float32(angle_inc)
        mask = np.isfinite(rng) & (rng >= 0.16) & (rng <= 6.5)
        if int(mask.sum()) < 45:
            return None, None
        rng_m = rng[mask][::stride]
        ang_m = ang[mask][::stride]
        bx = np.float32(0.07) + rng_m * np.cos(ang_m)
        by = rng_m * np.sin(ang_m)
        # This scanner publishes ascending angles but acquires clockwise.
        # Express each ray in the frame at the effective scan time.
        if sweep:
            dt = (.5 - np.flatnonzero(mask)[::stride].astype(np.float32)/n) * sweep
            c, sn = np.cos(dt*yaw_rate), np.sin(dt*yaw_rate)
            bx, by = c*bx-sn*by+self.v_forward*dt, sn*bx+c*by
        return bx[None, :], by[None, :]

    def _lock_initial_pose(self, bx, by):
        x0, y0, h0 = self.nominal_start
        xs = np.linspace(x0 - 0.55, x0 + 0.55, 29, dtype=np.float32)
        ys = np.linspace(y0 - 0.32, y0 + 0.32, 17, dtype=np.float32)
        hs = h0 + np.radians(np.linspace(-24.0, 24.0, 25, dtype=np.float32))
        X, Y, H = [a.ravel() for a in np.meshgrid(xs, ys, hs, indexing='ij')]
        best_sc = 1e9
        best_pose = self.nominal_start
        chunk = 1024
        for start in range(0, len(X), chunk):
            end = min(len(X), start + chunk)
            xc = X[start:end, None]
            yc = Y[start:end, None]
            hc = H[start:end, None]
            ca, sa = np.cos(hc), np.sin(hc)
            wx = xc + ca * bx - sa * by
            wy = yc + sa * bx + ca * by
            sc = self._score_bilinear(wx, wy, keep_ratio=0.75)
            idx = int(np.argmin(sc))
            if float(sc[idx]) < best_sc:
                best_sc = float(sc[idx])
                best_pose = (float(X[start + idx]), float(Y[start + idx]), float(H[start + idx]))

        # Fine sub-centimeter refinement around coarse start winner
        fx = best_pose[0] + np.linspace(-0.04, 0.04, 11, dtype=np.float32)
        fy = best_pose[1] + np.linspace(-0.04, 0.04, 11, dtype=np.float32)
        fh = best_pose[2] + np.radians(np.linspace(-2.5, 2.5, 11, dtype=np.float32))
        FX, FY, FH = [a.ravel()[:, None] for a in np.meshgrid(fx, fy, fh, indexing='ij')]
        ca, sa = np.cos(FH), np.sin(FH)
        sc = self._score_bilinear(FX + ca * bx - sa * by, FY + sa * bx + ca * by, keep_ratio=0.75)
        idx = int(np.argmin(sc))
        return float(FX[idx, 0]), float(FY[idx, 0]), ackermann.wrap(float(FH[idx, 0])), float(sc[idx])

    def on_scan(self, ros_t: float, mono_t: float, angle_min: float, angle_inc: float, ranges, cmd_v: float = 0.0, scan_time=0., preparing=False):
        if not self.imu_ready:
            return
        # run-v2 /scan: time_increment=0, header near publish, effective
        # heading lag ~25 ms against /IMU_data. Keep both clocks aligned.
        sweep = scan_time if .075 <= scan_time <= .125 else 0.
        ros_t -= .25*sweep
        mono_t -= .25*sweep
        if not self.initialized:
            bx, by = self._extract_beams(angle_min, angle_inc, ranges, stride=3)
            if bx is None:
                return
            self.pose_x, self.pose_y, self.pose_yaw, self.last_score = self._lock_initial_pose(bx, by)
            self.scan_imu_yaw = self._imu_at_ros(ros_t)
            self.last_scan_ros_t = ros_t
            self.last_scan_mono_t = mono_t
            self.v_forward = 0.0
            self.cum_jump_x = 0.0
            self.cum_jump_y = 0.0
            self.scan_pose_hist.append((ros_t, self.pose_x, self.pose_y, self.pose_yaw, 0.0, 0.0))
            self.mono_pose_hist.append((mono_t, self.pose_x, self.pose_y, self.pose_yaw))
            self.initialized = True
            return

        dt = ros_t - self.last_scan_ros_t
        if dt <= 0.02:
            return
        dt_clamped = min(0.35, dt)
        iyaw = self._imu_at_ros(ros_t)
        dyaw = iyaw - self.scan_imu_yaw
        self.scan_imu_yaw = iyaw
        self.last_scan_ros_t = ros_t
        self.last_scan_mono_t = mono_t

        # Stationary lock: prevent along-corridor drift when parked at crosswalk or red light
        if not preparing and cmd_v <= 0.001 and self.v_forward < 0.025 and abs(dyaw) < 0.006 and self.last_score <= .08:
            self.pose_yaw = ackermann.wrap(self.pose_yaw + dyaw)
            self.v_forward = 0.0
            self.scan_pose_hist.append((ros_t, self.pose_x, self.pose_y, self.pose_yaw,
                                        self.cum_jump_x, self.cum_jump_y))
            self.mono_pose_hist.append((mono_t, self.pose_x, self.pose_y, self.pose_yaw))
            return

        near = self.v_forward < .75 and dt < .14 and abs(dyaw) < .12
        bx, by = self._extract_beams(angle_min, angle_inc, ranges, stride=3 if near else 5,
                                     sweep=sweep, yaw_rate=dyaw/dt)
        if bx is None:
            self.pose_yaw = ackermann.wrap(self.pose_yaw + dyaw)
            return

        mid_yaw = self.pose_yaw + 0.5 * dyaw
        pred_x = self.pose_x + self.v_forward * dt_clamped * math.cos(mid_yaw)
        pred_y = self.pose_y + self.v_forward * dt_clamped * math.sin(mid_yaw)
        pred_yaw = ackermann.wrap(self.pose_yaw + dyaw)

        # Along-track acceleration is less predictable than lateral slip.
        c, sn = math.cos(mid_yaw), math.sin(mid_yaw)
        def penalty(dx, dy, da):
            lat = dy*c-dx*sn
            return .10*np.abs(da) + .025*np.hypot(dx,dy) + .20*lat**2

        # Stage 1: Coarse search around IMU + velocity prediction
        CDX, CDY, CDA = self._near if near else self._coarse
        ca, sa = np.cos(pred_yaw + CDA), np.sin(pred_yaw + CDA)
        raw_sc = self._score_bilinear(pred_x + CDX + ca * bx - sa * by,
                                      pred_y + CDY + sa * bx + ca * by)
        reg_sc = raw_sc + penalty(CDX[:, 0], CDY[:, 0], CDA[:, 0])
        b1 = int(np.argmin(reg_sc))
        cx = pred_x + float(CDX[b1, 0])
        cy = pred_y + float(CDY[b1, 0])
        cyaw = pred_yaw + float(CDA[b1, 0])

        # Stage 2: Fine sub-centimeter search
        FDX, FDY, FDA = self._fine
        total_da = (cyaw - pred_yaw) + FDA[:, 0]
        total_dx = (cx - pred_x) + FDX[:, 0]
        total_dy = (cy - pred_y) + FDY[:, 0]
        ca, sa = np.cos(cyaw + FDA), np.sin(cyaw + FDA)
        raw_sc2 = self._score_bilinear(cx + FDX + ca * bx - sa * by,
                                       cy + FDY + sa * bx + ca * by)
        reg_sc2 = raw_sc2 + penalty(total_dx, total_dy, total_da)
        b2 = int(np.argmin(reg_sc2))

        self.last_score = float(raw_sc2[b2])
        raw_x = cx + float(FDX[b2, 0])
        raw_y = cy + float(FDY[b2, 0])
        innov_x = raw_x - pred_x
        innov_y = raw_y - pred_y
        innov = math.hypot(innov_x, innov_y)
        # Dampen unconfirmed single-scan map jumps (>8 cm) while preserving genuine convergence
        max_step = 0.08 + 0.15 * dt_clamped
        if innov > max_step and self.last_score <= 0.08:
            scale = max(0.50, max_step / innov)
            self.pose_x = pred_x + innov_x * scale
            self.pose_y = pred_y + innov_y * scale
            self.cum_jump_x += self.pose_x - pred_x
            self.cum_jump_y += self.pose_y - pred_y
        else:
            self.pose_x = raw_x
            self.pose_y = raw_y
        # Trust 100Hz IMU gyro for short-term yaw, blend 25% scan-match yaw to prevent long-term drift
        self.pose_yaw = ackermann.wrap(pred_yaw + 0.25 * float(total_da[b2]))

        # A wide search is a proposal only. Require a strong improvement
        # on the full beam set before changing pose, especially near crossings.
        at_edge = abs(total_da[b2]) > .08 or math.hypot(total_dx[b2], total_dy[b2]) > .15
        if (self.last_score > .08 or (at_edge and self.last_score > .065)) and ros_t >= self._retry_after:
            self._retry_after = ros_t + .35
            dx, dy, da = self._wide
            ca, sa = np.cos(pred_yaw+da), np.sin(pred_yaw+da)
            u, w = bx, by
            score = self._score_bilinear(pred_x+dx+ca*u-sa*w, pred_y+dy+sa*u+ca*w, keep_ratio=.80)
            j = np.argmin(score+.004*np.hypot(dx[:,0],dy[:,0])+.008*abs(da[:,0]))
            x = pred_x + dx[j,0] + FDX
            y = pred_y + dy[j,0] + FDY
            h = pred_yaw + da[j,0] + FDA
            ca, sa = np.cos(h), np.sin(h)
            full = self._score_bilinear(x+ca*bx-sa*by, y+sa*bx+ca*by)
            j = np.argmin(full)
            if full[j] < min(.075, .72*self.last_score):
                self.pose_x, self.pose_y = float(x[j,0]), float(y[j,0])
                self.pose_yaw = ackermann.wrap(float(h[j,0]))
                self.last_score = float(full[j])
                self.recoveries += 1
                self.cum_jump_x = 0.0
                self.cum_jump_y = 0.0
                # Never differentiate a map correction into a throttle input.
                self.scan_pose_hist.clear()
                self.mono_pose_hist.clear()

        self.scan_pose_hist.append((ros_t, self.pose_x, self.pose_y, self.pose_yaw,
                                    self.cum_jump_x, self.cum_jump_y))
        self.mono_pose_hist.append((mono_t, self.pose_x, self.pose_y, self.pose_yaw))

        # Estimate clean forward speed over ~0.18s window (2 scans) for fast closed-loop speed control.
        # Subtract cumulative damped map-correction jumps across the entire [t0, t1] window so a
        # jump at scan k-1 cannot inflate speed at scan k.
        if len(self.scan_pose_hist) >= 2:
            t1, x1, y1, h1, jx1, jy1 = self.scan_pose_hist[-1]
            t0, x0, y0, h0, jx0, jy0 = next(
                (p for p in reversed(self.scan_pose_hist) if t1 - p[0] >= 0.16),
                self.scan_pose_hist[0])
            if 0.05 <= t1 - t0 <= 1.2:
                mid = h0 + .5*ackermann.wrap(h1-h0)
                dx_clean = (x1 - x0) - (jx1 - jx0)
                dy_clean = (y1 - y0) - (jy1 - jy0)
                along = dx_clean * math.cos(mid) + dy_clean * math.sin(mid)
                v_inst = max(0.0, min(2.0, along / (t1 - t0)))
                # Restrict single-scan jumps but allow rapid decay on release.
                estimate = .25*self.v_forward + .75*v_inst
                self.v_forward = ackermann.clamp(estimate, max(0., self.v_forward-1.65*dt_clamped),
                                                 self.v_forward+1.25*dt_clamped)

    def live_pose(self, mono_now: float):
        """Extrapolate the scan fix to the control tick with gyro and forward speed."""
        dyaw = self.imu_yaw - self.scan_imu_yaw
        yaw_now = ackermann.wrap(self.pose_yaw + dyaw)
        dt = 0.0 if self.last_scan_mono_t is None else max(0.0, min(0.15, mono_now - self.last_scan_mono_t))
        mid_yaw = self.pose_yaw + 0.5 * dyaw
        x_now = self.pose_x + self.v_forward * dt * math.cos(mid_yaw)
        y_now = self.pose_y + self.v_forward * dt * math.sin(mid_yaw)
        return x_now, y_now, yaw_now, self.v_forward

    def pose_at_mono(self, mono_t: float):
        if not self.mono_pose_hist:
            return None
        # Scan fixes are ordered by acquisition time. Interpolate through the
        # +/-pi seam, and use IMU history for a frame newer than the last fix.
        prev = self.mono_pose_hist[0]
        if mono_t < prev[0]:
            return None
        for row in self.mono_pose_hist:
            if row[0] >= mono_t:
                if row[0] == prev[0]:
                    return row[1:]
                if row[0]-prev[0] > .25:
                    return None
                f = (mono_t-prev[0])/(row[0]-prev[0])
                return (prev[1]+f*(row[1]-prev[1]), prev[2]+f*(row[2]-prev[2]),
                        ackermann.wrap(prev[3]+f*ackermann.wrap(row[3]-prev[3])))
            prev = row
        dt = mono_t-prev[0]
        if dt > .15:
            return None
        dh = self._imu_at_ros(self.last_scan_ros_t+dt)-self.scan_imu_yaw
        return (prev[1]+self.v_forward*dt*math.cos(prev[3]+dh/2),
                prev[2]+self.v_forward*dt*math.sin(prev[3]+dh/2), ackermann.wrap(prev[3]+dh))


def esc_speed(offset):
    """Estimated steady speed for PWM minus 1500. Intermediate values are interpolated."""
    if offset <= 40:
        return max(0., .418*(offset-25)/15)
    if offset <= 45:
        return .418 + .0328*(offset-40)
    return .582 + .0878*(offset-45)


class SpeedGovernor:
    """Return PWM offset / 100. Only the driver owns the 1555 launch pulse."""
    def __init__(self, decel_rate=None):
        self.decel_rate = decel_rate
        self.last = self.stall_since = None
        self.history = deque(maxlen=24)
        self.i_term = 0.
        self.output = 0.

    def step(self, v_des, v_actual, now):
        dt = .05 if self.last is None else ackermann.clamp(now-self.last, .0, .2)
        self.last = now
        if v_des <= .01:
            self.stall_since = None
            self.i_term = 0.
            self.output = 0.
            self.history.clear()
            return 0.
        if v_des < .32:
            # Bypass the automatic <=1546 launch boost. Race bounds this
            # pulse and sends neutral before waiting for the next fix.
            self.output = .47
            return self.output
        if v_actual < .06:
            if self.stall_since is None:
                self.stall_since = now
            dwell = .25 if self.decel_rate is not None else .60
            self.output = .45 if now-self.stall_since < dwell else .46
            return self.output
        self.stall_since = None
        v_des = min(v_des, 1.25)
        # Project delayed scan feedback across recent motor commands. This
        # resumes torque before a long 1525 coast undershoots the entry speed.
        predicted = v_actual
        start = now-.34
        for i, (t, pwm) in enumerate(self.history):
            end = self.history[i+1][0] if i+1 < len(self.history) else now
            if end <= start:
                continue
            span = min(.10, end-max(t,start))
            predicted += span*ackermann.clamp((esc_speed(pwm)-predicted)/.72, -.55, 1.)
        err = v_des-predicted
        # Piecewise inverse of the v2/v3 fitted ESC response. The unobserved
        # intermediate PWM range is interpolated, never commanded open-loop.
        ff = .40 + (v_des-.418)/3.28 if v_des <= .582 else .45 + (v_des-.582)/8.78
        ceiling = ackermann.clamp(.45 + .12*(v_des-.48), .45, .50)
        ceiling += min(.05, .20*max(0., v_des-.90))
        # Blend down to rolling coast only for substantial overspeed in
        # a slow zone. No binary cut when cruise feedback crosses target.
        floor = .25 + .11*ackermann.clamp((v_des-.50)/.20, 0., 1.)
        u = ff + .105*err + self.i_term + .32*min(0.,err)
        u -= .70*max(0., -err-.12)
        if floor < u < ceiling or (u >= ceiling and err < 0) or (u <= floor and err > 0):
            self.i_term = ackermann.clamp(self.i_term*(1.-.30*dt)+.065*err*dt, -.035, .035)
        output = ackermann.clamp(u, floor, ceiling)
        if self.output:
            output = min(output, self.output+.80*dt)
            if self.decel_rate is not None:
                output = max(self.output - self.decel_rate*dt, output)
        self.output = output
        self.history.append((now, round(output*100)))
        return output


def apply_runtime_overrides(plan, *, skip_walk_back=False, walk_out_offset=0.0,
                            walk_back_offset=0.0, signal_stop_offset=0.0,
                            finish_stop_offset=0.0, trigger_offset=0.0,
                            vmax_cap=None, armed=False):
    """Apply fast inter-run field micro-adjustments without refitting splines.

    Sign convention (all in metres along the car's travel direction at that stop):
      +walk_out_offset    : stop further forward (closer to crosswalk)
      -walk_out_offset    : stop earlier (farther from crosswalk)
      +walk_back_offset   : stop further forward (closer to crosswalk on return)
      -walk_back_offset   : stop earlier (farther from crosswalk on return)
      +signal_stop_offset : stop further east (+X, closer to traffic light)
      -signal_stop_offset : stop earlier west (-X, farther from traffic light)
      +finish_stop_offset : stop further west (-X, deeper into finish box)
      -finish_stop_offset : stop earlier east (+X, shallower in finish box)
    """
    out = json.loads(json.dumps(plan))
    for name, val in (('walk_out_offset', walk_out_offset),
                      ('walk_back_offset', walk_back_offset),
                      ('signal_stop_offset', signal_stop_offset),
                      ('finish_stop_offset', finish_stop_offset),
                      ('trigger_offset', trigger_offset)):
        if not math.isfinite(val) or abs(val) > 0.40:
            raise ValueError(f'{name} out of safe +/-0.40 m range: {val}')

    if skip_walk_back:
        out['skip_walk_back'] = True
    if walk_out_offset:
        out['walk_out_offset_m'] = round(float(out.get('walk_out_offset_m', 0.)) + walk_out_offset, 4)
    if walk_back_offset:
        out['walk_back_offset_m'] = round(float(out.get('walk_back_offset_m', 0.)) + walk_back_offset, 4)
    for key in ('walk_out_offset_m', 'walk_back_offset_m'):
        eff_gap = out.get('walk_gap', .25) - out.get(key, 0.)
        if not (0.05 <= eff_gap <= 0.48):
            raise ValueError(f'{key} yields unsafe target crosswalk gap {eff_gap:.3f} m')

    stop_body = out.get('stop_body', out['body'])
    if signal_stop_offset:
        new_sx = round(float(out['signal']['stop_x']) + signal_stop_offset, 4)
        out['signal'] = dict(out['signal'], stop_x=new_sx)
        # Verify the closest track pose near new_sx still fits inside the signal box.
        sig_station = dict(out['events'])['signal']
        near_rows = [r for r in out['track'] if abs(r[0] - sig_station) < 1.2]
        best = min(near_rows, key=lambda r: abs(r[1] - new_sx))
        h = best[3]
        pose = Sample(0., new_sx, best[2] + (new_sx - best[1]) * math.tan(h), h, 0.)
        if not inside_box(pose, out['signal'], stop_body):
            raise ValueError(f'signal stop_x={new_sx} puts car footprint outside signal box')

    if trigger_offset:
        out['trigger_x'] = round(float(out['trigger_x']) + trigger_offset, 4)

    if finish_stop_offset:
        # Travel at finish is westbound (-X), so +offset (drive further) shifts x by -offset.
        base_fx = float(out.get('finish_stop_x', out['track'][-1][1]))
        new_fx = round(base_fx - finish_stop_offset, 4)
        out['finish_stop_x'] = new_fx
        last = out['track'][-1]
        pose = Sample(0., new_fx, last[2], last[3], 0.)
        if not inside_box(pose, out['finish'], stop_body):
            raise ValueError(f'finish_stop_x={new_fx} puts car footprint outside finish box')

    if vmax_cap is not None:
        if not math.isfinite(vmax_cap) or not (0.35 <= vmax_cap <= 1.25):
            raise ValueError(f'vmax_cap out of [0.35, 1.25] m/s range: {vmax_cap}')
        out['vmax'] = round(min(float(out['vmax']), float(vmax_cap)), 4)
        out['track'] = [
            [r[0], r[1], r[2], r[3], r[4], round(min(r[5], out['vmax']), 7), r[6]]
            for r in out['track']
        ]

    validate_plan(out, armed)
    return out


def validate_plan(plan, armed=False):
    if plan.get('imu_yaw_sign',1.) not in (-1.,1.):
        raise ValueError('invalid gyro direction')
    for key in ('gain', 'left', 'right', 'vmax', 'lateral', 'decel', 'accel', 'steer_rate',
                'coast_delay_s', 'rear_axle_offset_m', 'square_gap', 'circle_gap'):
        if not math.isfinite(plan[key]) or plan[key] <= 0:
            raise ValueError('bad parameter: '+key)
    if (plan['square_gap'] < .03 or plan['circle_gap'] <= 0 or len(plan['body']) != 4
            or any(not .05 < x < .6 for x in plan['body'])):
        raise ValueError('invalid footprint or clearance')
    stop_body = plan.get('stop_body', plan['body'])
    if (len(stop_body) != 4 or any(not a <= b < .6 for a,b in zip(plan['body'],stop_body))
            or not .18 <= plan.get('walk_gap', .30) <= .32):
        raise ValueError('invalid parking geometry')
    rows = plan['track']
    if len(rows) < 2 or rows[0][0] != 0:
        raise ValueError('empty course')
    for i, row in enumerate(rows):
        if len(row) != 7 or not all(map(math.isfinite, row)):
            raise ValueError('bad route sample')
        s, x, y, h, k, v, gap = row
        if not (0 < v <= plan['vmax']+1e-7 and gap >= .03 and
                -plan['right']*plan['gain'] <= k <= plan['left']*plan['gain']):
            raise ValueError('route outside limits')
        if i:
            ds = s-rows[i-1][0]
            if not 0 < ds <= .09 or abs(math.hypot(x-rows[i-1][1], y-rows[i-1][2])-ds) > .001:
                raise ValueError('route discontinuity')
    prev = 0.
    for name, station in plan['events']:
        if not prev < station <= rows[-1][0]+1e-6:
            raise ValueError('invalid gate order')
        prev = station
    if abs(prev-rows[-1][0]) > 1e-6:
        raise ValueError('invalid finish')
    Race(plan)


def load_plan(path, field, armed=False):
    plan = json.loads(path.read_text())
    validate_plan(plan, armed)
    for ext in ('pgm', 'yaml'):
        data = field.with_suffix('.'+ext).read_bytes()
        if hashlib.sha256(data).hexdigest() != plan[ext+'_sha256']:
            raise ValueError('wrong map: '+ext)
    return plan, Matcher(field.with_suffix('.pgm'), field.with_suffix('.yaml'))


def decode_scan(msg):
    if (msg.header.frame_id != 'laser_link' or len(msg.ranges) < 90 or
            not all(math.isfinite(x) for x in (msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max))
            or not 0 <= msg.range_min <= .20 or msg.range_max <= 1 or
            abs(abs(msg.angle_increment)*len(msg.ranges)-2*math.pi) > .10):
        raise ValueError('bad scan geometry')
    points, front = [], [0]*6
    for i, r in enumerate(msg.ranges):
        if not math.isfinite(r) or not max(.01, msg.range_min) <= r <= msg.range_max:
            continue
        a = ackermann.wrap(msg.angle_min+i*msg.angle_increment)
        if -math.pi/3 <= a < math.pi/3:
            front[min(5, int((a+math.pi/3)*9/math.pi))] += 1
        points.append((.07+r*math.cos(a), r*math.sin(a)))
    if len(points) < 60 or min(front) < 2:
        raise ValueError('insufficient scan coverage')
    return points


def camera_evidence(text, now, previous=-1):
    item = json.loads(text)
    seq = item['sequence']
    if (type(seq) is not int or seq <= previous or not -.05 <= now-item['captured'] <= .35 or
            item['light'] not in ('UNKNOWN', 'RED', 'GREEN')):
        raise ValueError('bad or stale camera evidence')
    walk = item.get('walk') or {}
    count, points = walk.get('count', 0), walk.get('points', [])
    if (type(count) is not int or not 0 <= count <= 24 or not isinstance(points, list)
            or len(points) > count):
        raise ValueError("invalid stripe count")
    valid_points = [pair for pair in points if isinstance(pair, list) and len(pair) == 2
                    and .77 <= pair[0] <= 1.32 and abs(pair[1]) <= .42]
    if len(valid_points) != len(points):
        raise ValueError("invalid stripe point")
    return item['light'], seq, item['captured'], count, valid_points


def light_evidence(text, now, previous=-1):
    return camera_evidence(text, now, previous)[:3]


def walk_in_map(sequence, captured, count, points, pose, front):
    """Convert distances from nose to map using the pose at frame capture."""
    x, y, h = pose
    c, s = math.cos(h), math.sin(h)
    world = tuple((x+(front+u)*c-v*s, y+(front+u)*s+v*c) for u, v in points)
    return WalkFrame(sequence, captured, count, world, (x, y, h))


def stamp(msg):
    return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9


def competition_graph_error(node):
    """Verify actual DDS endpoints, never assume the installed launch accepted remaps."""
    def subscribers(topic):
        return [s.node_name for s in node.get_subscriptions_info_by_topic(topic)]

    def publishers(topic):
        return sorted(p.node_name for p in node.get_publishers_info_by_topic(topic))

    if any(subscribers(t) != ['racecar_driver'] for t in ('/competition/drive', '/competition/disabled')):
        return '等待独立底盘接入，检查 competition.launch.py 的话题重映射'
    if any('racecar_driver' in subscribers(t) for t in ('/teleop_cmd_vel', '/car_cmd_vel')):
        return '普通底盘仍在运行'
    if publishers('/competition/disabled') or publishers('/competition/drive') != ['racecar_web', 'task1_race']:
        return '比赛控制话题异常'
    for topic in ('/scan', '/IMU_data', '/task1/light_frame'):
        if node.count_publishers(topic) != 1:
            return f'{topic} 发布者缺失或重复'
    return ''


def start_pose_ok(loc, start):
    return (loc.last_score <= .08 and abs(loc.v_forward) < .04 and abs(loc._last_wz) < .10
            and math.dist((loc.pose_x, loc.pose_y), start[:2]) <= .20
            and abs(ackermann.wrap(loc.pose_yaw - start[2])) <= math.radians(12))


def sensor_error(loc, now, capture, released):
    if not loc.imu_hist or not 0 <= now - loc.imu_hist[-1][1] <= .3:
        return '等待有效 IMU 数据'
    if not loc.initialized or not 0 <= now - loc.last_scan_mono_t <= .5:
        return '等待有效雷达数据与定位'
    if not -.05 <= now - capture <= (.75 if released else .3):
        return '等待有效比赛画面'
    return ''


def start_requested(released, fd=0):
    """Only a single G on a still-open supervisor pipe authorizes launch."""
    import os
    import select
    if not select.select([fd], [], [], 0)[0]:
        return False
    if os.read(fd, 2) != b'G' or released or select.select([fd], [], [], 0)[0]:
        raise RuntimeError('车端控制服务已断开或取消')
    return True


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('plan', type=Path)
    cli.add_argument('--field', type=Path, default=Path(__file__).parent/'training/field_20261031_1612.yaml')
    cli.add_argument('--arm', action='store_true', default=True, help='drive /car_cmd_vel (enabled by default)')
    cli.add_argument('--shadow', action='store_true', help='shadow mode without publishing /car_cmd_vel')
    cli.add_argument('--no-checks', action='store_true',
                     help='skip plan geometry and map sha256 gates for new maps/models')
    cli.add_argument('--managed', help='8088 run ID; isolated drive topic and stdin start gate')
    cli.add_argument('--skip-walk-back', action='store_true',
                     help='pass return crosswalk without stopping (when referee confirms outbound-only)')
    cli.add_argument('--walk-out-offset', type=float, default=0.0,
                     help='outbound crosswalk stop offset in m (+forward / -earlier)')
    cli.add_argument('--walk-back-offset', type=float, default=0.0,
                     help='return crosswalk stop offset in m (+forward / -earlier)')
    cli.add_argument('--signal-stop-offset', type=float, default=0.0,
                     help='traffic light stop_x offset in m (+east closer / -west farther)')
    cli.add_argument('--finish-stop-offset', type=float, default=0.0,
                     help='finish box stop offset in m along travel (+deeper west / -earlier east)')
    cli.add_argument('--trigger-offset', type=float, default=0.0,
                     help='photoelectric trigger_x offset in m (+east / -west)')
    cli.add_argument('--vmax-cap', type=float, default=None,
                     help='cap maximum track speed in m/s (e.g. 0.55 for safe Run 1)')
    args = cli.parse_args()
    if args.managed and args.shadow:
        cli.error('managed and shadow are mutually exclusive')
    armed = not args.shadow
    plan = json.loads(args.plan.read_text())
    if not args.no_checks:
        validate_plan(plan, armed)
    if (args.skip_walk_back or args.walk_out_offset or args.walk_back_offset or
            args.signal_stop_offset or args.finish_stop_offset or
            args.trigger_offset or args.vmax_cap is not None):
        plan = apply_runtime_overrides(
            plan,
            skip_walk_back=args.skip_walk_back,
            walk_out_offset=args.walk_out_offset,
            walk_back_offset=args.walk_back_offset,
            signal_stop_offset=args.signal_stop_offset,
            finish_stop_offset=args.finish_stop_offset,
            trigger_offset=args.trigger_offset,
            vmax_cap=args.vmax_cap,
            armed=armed,
        )
    if not args.no_checks:
        for ext in ('pgm', 'yaml'):
            data = args.field.with_suffix('.'+ext).read_bytes()
            if hashlib.sha256(data).hexdigest() != plan[ext+'_sha256']:
                raise ValueError('wrong map: '+ext)

    start_xyh = plan['track'][0][1:4]
    localizer = FastImuScanLocalizer(args.field.with_suffix('.pgm'),
                                     args.field.with_suffix('.yaml'),
                                     start_xyh, plan.get("imu_yaw_sign", 1.))

    if armed:
        # Independent of the launcher lock, including manual starts. The
        # abstract socket belongs to this process until exit (also SIGKILL).
        import socket
        drive_owner = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        drive_owner.bind('\0ricecar.task1.car_cmd_vel')

    import rclpy
    import tf2_ros
    from rclpy.node import Node
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist, TransformStamped
    from sensor_msgs.msg import LaserScan, Imu
    from std_msgs.msg import String

    class Task1(Node):
        def __init__(self):
            super().__init__('task1_race')
            self.driver = Race(plan)
            self.loc = localizer
            self.gov = SpeedGovernor(decel_rate=plan.get('gov_decel_rate'))
            self.tf_br = tf2_ros.TransformBroadcaster(self)
            self.loc_tf_pub = self.create_publisher(TransformStamped, '/localizer/tf', 10)
            self.light, self.seq, self.capture = 'UNKNOWN', -1, -math.inf
            self.pending = deque(maxlen=8)
            self.last_cmd = Command()
            self.last_log_t = 0.
            self._logged_lock = False
            self.status = self.create_publisher(String, '/task1/status', 10)
            self.drive_topic = '/competition/drive' if args.managed else '/car_cmd_vel'
            self.drive = self.create_publisher(Twist, self.drive_topic, 1 if args.managed else 10) if armed else None
            self.released = not args.managed
            self.still_since = self.graph_checked = 0
            self.graph_error = '等待 ROS'
            self.create_subscription(Imu, '/IMU_data', self.on_imu, qos_profile_sensor_data)
            # Do not replay an old steering sequence after a CPU stall.
            from copy import copy
            latest = copy(qos_profile_sensor_data)
            latest.depth = 1
            self.create_subscription(LaserScan, '/scan', self.on_scan, latest)
            self.create_subscription(String, '/task1/light_frame', self.on_camera, 1)
            self.control_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(.05, self.tick, clock=self.control_clock)
            self.record = None
            if args.managed and os.environ.get('TASK1_RECORD'):
                try:
                    import task1_record
                    self.record = task1_record.connect('task')
                except Exception as exc:
                    print('任务记录初始化失败:', exc, flush=True)

        def on_imu(self, msg):
            if self.record and self.record.options['raw']:
                self.record.offer('imu', msg)
            age = self.get_clock().now().nanoseconds * 1e-9 - stamp(msg) if args.managed else 0.
            if not -.1 <= age <= .25:
                return
            self.loc.on_imu(stamp(msg), time.monotonic() - max(0., age), float(msg.angular_velocity.z))

        def on_scan(self, msg):
            if self.record and self.record.options['raw']:
                self.record.offer('scan', msg)
            # Exclude executor queueing delay from the acquisition time.
            age = self.get_clock().now().nanoseconds*1e-9 - stamp(msg)
            if args.managed:
                if not -.1 <= age <= .5:
                    return
                # An empty scan must not renew the last valid pose while parked.
                ranges = np.asarray(msg.ranges, dtype=np.float32)
                if (not math.isfinite(msg.angle_min) or not math.isfinite(msg.angle_increment)
                        or abs(abs(msg.angle_increment)*len(ranges)-2*math.pi) > .10
                        or np.count_nonzero((ranges >= .16) & (ranges <= 6.5)) < 45):
                    return
            self.loc.on_scan(stamp(msg), time.monotonic()-max(0., age),
                             float(msg.angle_min), float(msg.angle_increment),
                             msg.ranges, cmd_v=0. if self.driver.phase == 'COAST' else self.last_cmd.v,
                             scan_time=float(msg.scan_time), preparing=not self.released)
            if self.loc.initialized and not self._logged_lock:
                self._logged_lock = True
                self.get_logger().info(
                    f"Initial pose locked: ({self.loc.pose_x:.3f}, {self.loc.pose_y:.3f}, "
                    f"{math.degrees(self.loc.pose_yaw):.1f}deg) score={self.loc.last_score:.4f} "
                    f"gyro_bias={self.loc.gyro_bias:+.5f} rad/s"
                )

        def on_camera(self, msg):
            try:
                now = time.monotonic()
                self.light, self.seq, self.capture, count, points = camera_evidence(msg.data, now, self.seq)
                self.pending.append((self.seq, self.capture, count, points))
            except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
                pass

        def walk_frame(self, now):
            while self.pending:
                seq, ts, count, points = self.pending.popleft()
                if now - ts > .50:
                    continue
                if not points:
                    return WalkFrame(seq, ts, count)
                pose = self.loc.pose_at_mono(ts)
                if pose is None:
                    return None
                return walk_in_map(seq, ts, count, points, pose, plan['body'][0])
            return None

        def broadcast_pose(self, x, y, h):
            now_msg = self.get_clock().now().to_msg()
            sz, cz = math.sin(h * 0.5), math.cos(h * 0.5)
            # The installed chassis stack already owns odom -> base_footprint.
            # Keep the race pose in the map frame without competing with RF2O.
            t_ob = TransformStamped()
            t_ob.header.stamp = now_msg
            t_ob.header.frame_id = 'map' if args.managed else 'odom'
            t_ob.child_frame_id = 'competition_base' if args.managed else 'base_footprint'
            t_ob.transform.translation.x = float(x)
            t_ob.transform.translation.y = float(y)
            t_ob.transform.rotation.z = float(sz)
            t_ob.transform.rotation.w = float(cz)
            if args.managed:
                self.tf_br.sendTransform(t_ob)
            else:
                t_mo = TransformStamped()
                t_mo.header.stamp = now_msg
                t_mo.header.frame_id = 'map'
                t_mo.child_frame_id = 'odom'
                t_mo.transform.rotation.w = 1.0
                self.tf_br.sendTransform([t_mo, t_ob])
            self.loc_tf_pub.publish(t_ob)

        def send(self, cmd, speed=None, target=None, xte=None):
            self.last_cmd = cmd
            if self.drive:
                msg = Twist()
                msg.linear.x, msg.angular.z = float(cmd.v), float(cmd.steer)
                self.drive.publish(msg)
                if self.record and self.record.options['motion']:
                    self.record.offer('command', (msg.linear.x, msg.angular.z, speed, target, xte, self.driver.phase))

        def report(self, **state):
            text = json.dumps(state)
            self.status.publish(String(data=text))
            if self.record:
                self.record.offer('status', text)

        def managed_gate(self, now):
            # EOF also stops a managed run if the car-side supervisor dies.
            request = start_requested(self.released)
            if now - self.graph_checked > .25 or request:
                self.graph_error = competition_graph_error(self)
                self.graph_checked = now
            reason = self.graph_error or sensor_error(self.loc, time.monotonic(), self.capture, self.released)
            if self.released:
                if reason:
                    raise RuntimeError(reason)
                return True
            if not reason and not start_pose_ok(self.loc, start_xyh):
                reason = '检查起点位置、方向和静止状态'
            if reason:
                self.still_since = 0
            else:
                self.still_since = self.still_since or now
                if now - self.still_since < 1:
                    reason = '请保持静止 1 秒'
            if request:
                if reason:
                    raise RuntimeError('发车条件失效：' + reason)
                self.released = True
                self.driver = Race(plan)
                return True
            self.report(
                run_id=args.managed, phase='PREPARE', ready=not reason, reason=reason,
                x=self.loc.pose_x if self.loc.initialized else None,
                y=self.loc.pose_y if self.loc.initialized else None,
                yaw=self.loc.pose_yaw if self.loc.initialized else None,
                camera_seq=self.seq, score=self.loc.last_score if self.loc.initialized else None)
            return False

        def tick(self):
            now = time.monotonic()
            if args.managed and not self.managed_gate(now):
                return
            if armed and self.count_subscribers(self.drive_topic) < 1:
                if args.managed:
                    raise RuntimeError('比赛底盘断开')
                self.get_logger().info('waiting for racecar_driver on /car_cmd_vel', throttle_duration_sec=1.)
                return
            if not self.loc.initialized:
                why = 'IMU bias (30 frames)' if not self.loc.imu_ready else 'first LaserScan'
                self.get_logger().info('waiting for ' + why, throttle_duration_sec=1.)
                return

            if now - self.loc.last_scan_mono_t > .4:
                self.get_logger().warn('LaserScan update delayed', throttle_duration_sec=1.)
            x, y, h, v = self.loc.live_pose(now)
            self.broadcast_pose(x, y, h)
            light = self.light if now - self.capture <= .30 else 'UNKNOWN'
            sample = Sample(now, x, y, h, v, light, self.seq, walk=self.walk_frame(now))
            raw_cmd = self.driver.update(sample)
            target = raw_cmd.v
            if self.loc.last_score > .08 or now-self.loc.last_scan_mono_t > .25:
                target = min(target, .36)
            u_pwm = self.gov.step(target, v, now)
            cmd = Command(u_pwm, raw_cmd.steer)
            self.send(cmd, v, target, self.driver.xte)

            ev = self.driver.events[self.driver.index][0] if self.driver.index < len(self.driver.events) else 'DONE'
            if now - self.last_log_t >= 1.0 or self.driver.finished:
                self.last_log_t = now
                self.get_logger().info(
                    f"phase={self.driver.phase} next={ev} s={self.driver.s:.2f}/{self.driver.ss[-1]:.2f} "
                    f"pos=({x:.2f},{y:.2f},{math.degrees(h):.1f}deg) "
                    f"v={v:.2f}/{raw_cmd.v:.2f} pwm={u_pwm:.2f} steer={cmd.steer:+.2f} xte={self.driver.xte:+.3f} "
                    f"sc={self.loc.last_score:.3f} light={light}"
                )
            self.report(
                run_id=args.managed, total=round(self.driver.ss[-1], 3),
                phase=self.driver.phase, stops=self.driver.stops, s=round(self.driver.s, 3),
                shadow=not armed, next_event=ev, x=round(x, 3), y=round(y, 3),
                yaw=round(h, 4), speed=round(v, 3), v_target=round(target, 3), recoveries=self.loc.recoveries,
                score=round(self.loc.last_score, 4), scan_age=round(now-self.loc.last_scan_mono_t, 3),
                camera_seq=self.seq, camera_age=round(now-self.capture,3) if self.seq >= 0 else None,
                v=round(cmd.v, 3), steer=round(cmd.steer, 3), light=light,
                events=self.driver.log, walk=self.driver.walk_status)

    rclpy.init(args=[])
    node = Task1()
    try:
        while rclpy.ok() and not node.driver.finished:
            rclpy.spin_once(node, timeout_sec=.05)
        print('FINISHED:', node.driver.phase, node.driver.stops, node.driver.log, flush=True)
    finally:
        if rclpy.ok():
            for _ in range(5):
                node.send(Command())
                time.sleep(0.02)
            node.destroy_node()
            rclpy.shutdown()
        if node.record:
            node.record.close()


if __name__ == '__main__':
    main()
