"""
Tightly-Coupled UWB + IMU Extended Kalman Filter (8-state + CV fallback).

State vector (8x1):
  x = [px, py, vx, vy, d_yaw, b_ax, b_ay, b_gz]^T
    px, py : 2D position in UWB map frame (m)
    vx, vy : 2D velocity in UWB map frame (m/s)
    d_yaw  : Heading offset from AttitudeFilter World0 frame to UWB map frame (rad)
             True heading in UWB map = yaw0 + d_yaw
    b_ax, b_ay : Residual accelerometer bias in Body X, Y axes (m/s^2)
    b_gz   : Residual gyro Z bias around World Z (rad/s)

Key capabilities:
  - 100 Hz IMU Prediction using 3D tilt-compensated & gravity-removed acceleration
  - ~40 Hz Tightly-Coupled UWB Range Update (handles single-anchor drops seamlessly)
  - Asymmetric Huber / Dynamic-R NLOS Rejection (prevents obstacle jumps!)
  - Joseph-form covariance update (guarantees P remains symmetric & positive definite)
  - Zero-Velocity Update (ZUPT) + fine gyro bias tracking when stationary
  - Automatic initial heading alignment (works even if tag starts facing any angle)
  - Automatic Constant-Velocity fallback when IMU stream is unavailable
"""

import math
from collections import deque
import numpy as np

from attitude_filter import GRAVITY, quat_to_euler


def wrap_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def least_squares_fix(anchor_pos: np.ndarray, ranges: np.ndarray, guess: np.ndarray):
    """
    Gauss-Newton trilateration on sum (||p - a_i|| - r_i)^2.
    Needs >= 3 anchors. Returns (position, rms_residual) or None.
    """
    p = np.array(guess, dtype=float)
    for _ in range(15):
        d = p - anchor_pos
        dist = np.linalg.norm(d, axis=1)
        dist[dist < 1e-6] = 1e-6
        J = d / dist[:, None]
        res = dist - ranges
        try:
            step = np.linalg.lstsq(J, res, rcond=None)[0]
        except np.linalg.LinAlgError:
            return None
        p -= step
        if np.linalg.norm(step) < 1e-4:
            break
    res = np.linalg.norm(p - anchor_pos, axis=1) - ranges
    return p, float(np.sqrt(np.mean(res ** 2)))


class UwbImuEKF:
    """8-state Tightly-Coupled UWB + IMU EKF with CV fallback."""

    IDX_PX, IDX_PY = 0, 1
    IDX_VX, IDX_VY = 2, 3
    IDX_DYAW = 4
    IDX_BAX, IDX_BAY = 5, 6
    IDX_BGZ = 7

    def __init__(
        self,
        range_sigma: float = 0.12,
        accel_sigma: float = 0.35,
        accel_sigma_no_imu: float = 0.80,
        gyro_z_sigma: float = 0.025,
        gyro_bias_rw: float = 0.0008,
        accel_bias_rw: float = 0.004,
        initial_yaw_deg=None,
        auto_align_yaw: bool = True,
    ):
        self.r_var = range_sigma ** 2
        self.q_acc_imu = accel_sigma ** 2
        self.q_acc_cv = accel_sigma_no_imu ** 2
        self.q_gz = gyro_z_sigma ** 2
        self.q_bgz_rw = gyro_bias_rw ** 2
        self.q_ba_rw = accel_bias_rw ** 2

        self.initial_yaw_deg = initial_yaw_deg
        self.auto_align_yaw = auto_align_yaw

        self.x = None
        self.P = None
        self.last_cv_t = None
        self.last_imu_wall_t = None
        self.last_accept_t = None

        # Diagnostics
        self.yaw0 = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.a_world = np.zeros(2, dtype=float)
        self.is_stationary = False
        self.using_imu = False
        self.yaw_aligned = initial_yaw_deg is not None

        # Auto-alignment buffers (collects displacement in World0 vs UWB during initial move)
        self._align_p0_uwb = None
        self._align_v_w0 = np.zeros(2, dtype=float)
        self._align_p_w0 = np.zeros(2, dtype=float)
        self._neg_streak = {}  # anchor_key -> consecutive negative residual count

    def init(self, pos, t_wall: float, yaw0: float = 0.0):
        """Initialize EKF at 2D position [x, y]."""
        init_yaw = math.radians(self.initial_yaw_deg) if self.initial_yaw_deg is not None else 0.0
        d_yaw0 = wrap_angle(init_yaw - yaw0)
        yaw_std = math.radians(15.0) if self.initial_yaw_deg is not None else math.radians(90.0)

        self.x = np.array([float(pos[0]), float(pos[1]), 0.0, 0.0, d_yaw0, 0.0, 0.0, 0.0], dtype=float)
        self.P = np.diag([
            0.30 ** 2, 0.30 ** 2,   # px, py
            0.50 ** 2, 0.50 ** 2,   # vx, vy
            yaw_std ** 2,           # d_yaw
            0.03 ** 2, 0.03 ** 2,   # b_ax, b_ay (already 6-face calibrated on STM32)
            0.02 ** 2,              # b_gz
        ])
        self.last_cv_t = t_wall
        self.last_accept_t = t_wall
        self.yaw0 = yaw0
        self.yaw_aligned = self.initial_yaw_deg is not None
        self._align_p0_uwb = np.array(pos, dtype=float)
        self._align_v_w0[:] = 0.0
        self._align_p_w0[:] = 0.0
        self._neg_streak.clear()

    def is_initialized(self) -> bool:
        return self.x is not None

    def get_yaw(self) -> float:
        """Estimated heading in the UWB map frame (rad)."""
        if self.x is None:
            return 0.0
        return wrap_angle(self.yaw0 + self.x[self.IDX_DYAW])

    def predict_imu(self, att_out: dict, t_wall: float):
        """
        100 Hz IMU Prediction Step using gravity-removed acceleration from AttitudeFilter.
        """
        self.last_imu_wall_t = t_wall
        self.last_cv_t = t_wall
        self.using_imu = True

        self.roll = att_out["roll"]
        self.pitch = att_out["pitch"]
        self.yaw0 = att_out["yaw0"]
        self.is_stationary = att_out["is_stationary"]

        if self.x is None:
            return

        dt = att_out["dt"]
        if dt <= 0.0:
            return

        R = att_out["R"]  # 3x3 Body -> World0
        a_body = att_out["accel_ms2"]
        b_ax = self.x[self.IDX_BAX]
        b_ay = self.x[self.IDX_BAY]
        d_yaw = self.x[self.IDX_DYAW]
        b_gz = self.x[self.IDX_BGZ]

        # 1. Remove estimated body accel bias, rotate to World0, remove gravity
        a_body_corr = np.array([a_body[0] - b_ax, a_body[1] - b_ay, a_body[2]], dtype=float)
        a_lin0 = R @ a_body_corr - np.array([0.0, 0.0, GRAVITY])

        # Accumulate World0 motion for automatic initial yaw alignment if needed
        if self.auto_align_yaw and not self.yaw_aligned:
            if self.is_stationary:
                self._align_v_w0[:] = 0.0
                self._align_p_w0[:] = 0.0
                self._align_p0_uwb = self.x[:2].copy()
            else:
                self._align_p_w0 += self._align_v_w0 * dt + 0.5 * a_lin0[:2] * (dt * dt)
                self._align_v_w0 += a_lin0[:2] * dt

        # 2. If heading isn't aligned yet, do NOT push position with unaligned IMU accel!
        # Instead propagate with Constant Velocity while accumulating World0 motion for auto-alignment.
        px, py, vx, vy = self.x[0], self.x[1], self.x[2], self.x[3]
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2

        if self.auto_align_yaw and not self.yaw_aligned:
            self.a_world[:] = 0.0
            self.x[0] = px + vx * dt
            self.x[1] = py + vy * dt
            F = np.eye(8, dtype=float)
            F[0, 2] = dt
            F[1, 3] = dt
            qa = self.q_acc_cv
            Q = np.zeros((8, 8), dtype=float)
            for i in (0, 1):
                Q[i, i] = qa * dt4 / 4.0
                Q[i, i + 2] = Q[i + 2, i] = qa * dt3 / 2.0
                Q[i + 2, i + 2] = qa * dt2
            Q[4, 4] = self.q_gz * dt
            Q[7, 7] = self.q_bgz_rw * dt
            self.P = F @ self.P @ F.T + Q
            self.P = 0.5 * (self.P + self.P.T)
            if self.is_stationary:
                self._update_zupt(att_out["wz_world"])
            return

        # 3. Rotate horizontal acceleration World0 -> UWB Map Frame via R_z(d_yaw)
        c, s = math.cos(d_yaw), math.sin(d_yaw)
        Rz = np.array([[c, -s], [s, c]], dtype=float)
        a_w = Rz @ a_lin0[:2]
        self.a_world = a_w

        # Mapping from body accel bias [b_ax, b_ay] -> world acceleration
        M = Rz @ R[:2, :2]

        # 4. Nonlinear State Propagation
        self.x[0] = px + vx * dt + 0.5 * a_w[0] * dt2
        self.x[1] = py + vy * dt + 0.5 * a_w[1] * dt2
        self.x[2] = vx + a_w[0] * dt
        self.x[3] = vy + a_w[1] * dt
        self.x[4] = wrap_angle(d_yaw - b_gz * dt)

        # 5. Linearized Transition Jacobian F (8x8)
        F = np.eye(8, dtype=float)
        F[0, 2] = dt
        F[1, 3] = dt

        # da_world / d(d_yaw) = [-a_w[1], a_w[0]]
        F[0, 4] = -0.5 * a_w[1] * dt2
        F[1, 4] = 0.5 * a_w[0] * dt2
        F[2, 4] = -a_w[1] * dt
        F[3, 4] = a_w[0] * dt

        # da_world / d(b_a_body) = -M
        F[0:2, 5:7] = -0.5 * M * dt2
        F[2:4, 5:7] = -M * dt

        # d(d_yaw) / d(b_gz) = -dt
        F[4, 7] = -dt

        # 6. Process Noise Covariance Q (8x8)
        qa = self.q_acc_imu

        Q = np.zeros((8, 8), dtype=float)
        # Position-velocity coupled acceleration noise
        for i in (0, 1):
            Q[i, i] = qa * dt4 / 4.0
            Q[i, i + 2] = Q[i + 2, i] = qa * dt3 / 2.0
            Q[i + 2, i + 2] = qa * dt2

        Q[4, 4] = self.q_gz * dt
        Q[5, 5] = self.q_ba_rw * dt
        Q[6, 6] = self.q_ba_rw * dt
        Q[7, 7] = self.q_bgz_rw * dt

        self.P = F @ self.P @ F.T + Q
        self.P = 0.5 * (self.P + self.P.T)

        # 7. Apply Zero-Velocity Update (ZUPT) when tag is physically stationary
        if self.is_stationary:
            self._update_zupt(att_out["wz_world"])

    def predict_cv(self, t_wall: float):
        """
        Fallback Constant-Velocity Prediction when IMU packets are absent (> 0.15 s).
        """
        if self.x is None:
            self.last_cv_t = t_wall
            return
        if self.last_imu_wall_t is not None and (t_wall - self.last_imu_wall_t) < 0.15:
            # IMU is active; prediction is already driven at 100 Hz by predict_imu()
            return

        self.using_imu = False
        dt = max(t_wall - (self.last_cv_t if self.last_cv_t is not None else t_wall), 0.0)
        self.last_cv_t = t_wall
        if dt <= 0.0:
            return

        F = np.eye(8, dtype=float)
        F[0, 2] = dt
        F[1, 3] = dt

        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        qa = self.q_acc_cv

        Q = np.zeros((8, 8), dtype=float)
        for i in (0, 1):
            Q[i, i] = qa * dt4 / 4.0
            Q[i, i + 2] = Q[i + 2, i] = qa * dt3 / 2.0
            Q[i + 2, i + 2] = qa * dt2

        self.x = F @ self.x
        self.x[4] = wrap_angle(self.x[4])
        self.P = F @ self.P @ F.T + Q
        self.P = 0.5 * (self.P + self.P.T)

    def _update_zupt(self, wz_world: float):
        """Zero-Velocity Update + gyro Z residual bias tracking when stationary."""
        # 1. Velocity -> [0, 0]
        H_v = np.zeros((2, 8), dtype=float)
        H_v[0, 2] = 1.0
        H_v[1, 3] = 1.0
        z_v = np.zeros(2, dtype=float)
        R_v = np.diag([0.025 ** 2, 0.025 ** 2])

        y_v = z_v - self.x[2:4]
        S_v = H_v @ self.P @ H_v.T + R_v
        K_v = np.linalg.solve(S_v, H_v @ self.P).T
        self.x = self.x + K_v @ y_v
        I_KH = np.eye(8) - K_v @ H_v
        self.P = I_KH @ self.P @ I_KH.T + K_v @ R_v @ K_v.T

        # 2. Stationary World-Z gyro reading -> b_gz
        H_g = np.zeros((1, 8), dtype=float)
        H_g[0, 7] = 1.0
        R_g = np.array([[0.015 ** 2]], dtype=float)
        y_g = wz_world - self.x[7]
        S_g = float((H_g @ self.P @ H_g.T)[0, 0]) + float(R_g[0, 0])
        K_g = (self.P @ H_g.T) / S_g
        self.x = self.x + K_g.flatten() * y_g
        I_KHg = np.eye(8) - K_g @ H_g
        self.P = I_KHg @ self.P @ I_KHg.T + (K_g @ R_g @ K_g.T)
        self.x[4] = wrap_angle(self.x[4])
        self.P = 0.5 * (self.P + self.P.T)

    def try_align_yaw(self):
        """
        Automatically resolves unknown initial yaw (even at 90 or 180 deg)
        by comparing UWB displacement against World0 IMU displacement on first motion.
        """
        if self.x is None or not self.auto_align_yaw or self.yaw_aligned:
            return False
        if self._align_p0_uwb is None:
            self._align_p0_uwb = self.x[:2].copy()
            return False

        dp_uwb = self.x[:2] - self._align_p0_uwb
        dist_uwb = float(np.linalg.norm(dp_uwb))
        dist_w0 = float(np.linalg.norm(self._align_p_w0))

        if dist_uwb > 0.40 and dist_w0 > 0.18:
            ang_uwb = math.atan2(dp_uwb[1], dp_uwb[0])
            ang_w0 = math.atan2(self._align_p_w0[1], self._align_p_w0[0])
            d_yaw_new = wrap_angle(ang_uwb - ang_w0)
            self.x[4] = d_yaw_new
            # Rotate velocity to match newly resolved heading
            c, s = math.cos(d_yaw_new), math.sin(d_yaw_new)
            v_rot = np.array([
                c * self._align_v_w0[0] - s * self._align_v_w0[1],
                s * self._align_v_w0[0] + c * self._align_v_w0[1],
            ], dtype=float)
            self.x[2:4] = 0.5 * self.x[2:4] + 0.5 * v_rot
            # Tighten yaw uncertainty now that coarse heading is resolved
            self.P[4, 4] = math.radians(22.0) ** 2
            self.P[4, :4] = 0.0
            self.P[:4, 4] = 0.0
            self.P[4, 5:] = 0.0
            self.P[5:, 4] = 0.0
            self.yaw_aligned = True
            return True
        return False

    def update_range(self, anchor_pos: np.ndarray, r: float, t_wall: float = None, anchor_id: str = "") -> bool:
        """
        Tightly-Coupled UWB Range Update with 3-zone IGG3 NLOS Rejection.
        Returns True if measurement was accepted/weighted, False if hard-rejected.
        """
        if self.x is None:
            return False

        d = self.x[:2] - anchor_pos
        pred = float(np.linalg.norm(d))
        if pred < 1e-4:
            return False

        H = np.zeros((1, 8), dtype=float)
        H[0, 0] = d[0] / pred
        H[0, 1] = d[1] / pred

        h_p_ht = float((H @ self.P @ H.T)[0, 0])
        y = r - pred
        S0 = h_p_ht + self.r_var
        sigma_innov = math.sqrt(max(S0, 1e-9))

        # 3-Zone Asymmetric IGG3 Robust M-Estimator for UWB NLOS:
        # Note on negative residuals (y < -3.0*sigma):
        #   - 1-2 samples in a row: unphysical glitch -> reject.
        #   - >= 3 consecutive negative residuals from the same anchor: UWB doesn't have sustained
        #     negative NLOS! This means the EKF drifted away during a prior outage and this anchor
        #     just came back clean -> accept with moderated R so EKF snaps back cleanly!
        current_r_var = self.r_var
        if y < -3.0 * sigma_innov:
            streak = self._neg_streak.get(anchor_id, 0) + 1
            self._neg_streak[anchor_id] = streak
            if streak < 3 or y < -2.5:
                return False
            current_r_var = self.r_var * 4.0
        else:
            self._neg_streak[anchor_id] = 0
            if y > 3.2 * sigma_innov or y > 0.55:
                return False
            elif y > 2.0 * sigma_innov:
                ratio = y / (2.0 * sigma_innov)
                current_r_var = self.r_var * min((ratio ** 2) * 4.0, 100.0)

        S = h_p_ht + current_r_var
        K = (self.P @ H.T) / S  # 8 x 1

        self.x = self.x + K.flatten() * y
        self.x[4] = wrap_angle(self.x[4])

        # Clamp biases to physically sensible bounds so unobservable modes can't run away
        self.x[5] = max(-0.5, min(0.5, self.x[5]))
        self.x[6] = max(-0.5, min(0.5, self.x[6]))
        self.x[7] = max(-0.15, min(0.15, self.x[7]))

        # Joseph form covariance update (numerically stable, preserves PSD & symmetry)
        I_KH = np.eye(8) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + (K @ K.T) * current_r_var
        self.P = 0.5 * (self.P + self.P.T)

        if t_wall is not None and current_r_var <= self.r_var * 1.1:
            self.last_accept_t = t_wall

        self.try_align_yaw()
        return True


class FusionTracker:
    """
    High-level tracker wrapping AttitudeFilter + UwbImuEKF + least_squares_fix.
    Supports both UWB+IMU mode (100Hz + 40Hz) and UWB-only fallback seamlessly.
    """

    CLEAN_FIX_RMS = 0.25
    DIVERGED_FIXES = 6

    def __init__(
        self,
        anchors: dict,
        range_sigma: float = 0.12,
        accel_sigma: float = 0.35,
        accel_sigma_no_imu: float = 0.80,
        gyro_z_sigma: float = 0.025,
        gyro_bias_rw: float = 0.0008,
        accel_bias_rw: float = 0.004,
        initial_yaw_deg=None,
        auto_align_yaw: bool = True,
        use_raw_range: bool = True,
        raw_only: bool = False,
    ):
        from attitude_filter import AttitudeFilter

        self.anchors = anchors
        self.range_sigma = range_sigma
        self.use_raw_range = use_raw_range
        self.raw_only = raw_only

        self.att = AttitudeFilter()
        self.ekf = UwbImuEKF(
            range_sigma=range_sigma,
            accel_sigma=accel_sigma,
            accel_sigma_no_imu=accel_sigma_no_imu,
            gyro_z_sigma=gyro_z_sigma,
            gyro_bias_rw=gyro_bias_rw,
            accel_bias_rw=accel_bias_rw,
            initial_yaw_deg=initial_yaw_deg,
            auto_align_yaw=auto_align_yaw,
        )

        self.last = {}  # anchor_id -> (t_wall, range_m)
        self.last_fix = None
        self.disagree = 0
        self.n_restarts = 0
        self.n_used = 0
        self.n_rejected = 0
        self.n_unknown = 0
        self.n_imu = 0

        self.fixes = deque(maxlen=60)
        self.track = deque(maxlen=400)
        self.centre = np.mean([a["pos"] for a in anchors.values()], axis=0)

    def add_imu(self, t_wall: float, t_ms: float, accel_g, gyro_dps):
        """Process one 100 Hz IMU packet."""
        if self.raw_only:
            return
        self.n_imu += 1
        att_out = self.att.update(t_ms, accel_g, gyro_dps)
        self.ekf.predict_imu(att_out, t_wall)
        if self.ekf.is_initialized():
            # Record track smoothly at ~30-50Hz without flooding plot memory
            if self.n_imu % 2 == 0:
                self.track.append(self.ekf.x[:2].copy())

    def add_range(self, t_wall: float, tag: str, d_filt: float, d_raw=None):
        """Process one UWB DIST packet."""
        a = self.anchors.get(tag)
        if a is None:
            self.n_unknown += 1
            return

        # Choose zero-lag compensated raw range if configured and available
        if d_raw is not None and self.use_raw_range:
            r = a["scale"] * d_raw - a["bias"]
        elif d_raw is not None:
            # Tag already applied scale * d - bias + IIR
            r = d_filt
        else:
            # Legacy format without 'raw'
            r = a["scale"] * d_filt - a["bias"]

        self.last[tag] = (t_wall, r)

        fresh = [(self.anchors[k]["pos"], v[1]) for k, v in self.last.items() if t_wall - v[0] < 1.5]
        if self.raw_only:
            if len(fresh) >= 3:
                guess = self.last_fix[0] if self.last_fix is not None else self.centre
                fix = least_squares_fix(
                    np.array([f[0] for f in fresh]),
                    np.array([f[1] for f in fresh]),
                    guess,
                )
                if fix is not None:
                    self.last_fix = fix
                    self.fixes.append(fix[0])
                    self.track.append(fix[0].copy())
                    self.n_used += 1
            return

        # Compute LS fix for initialization & clean-fix divergence watch
        if len(fresh) >= 3:
            guess = self.ekf.x[:2] if self.ekf.is_initialized() else self.centre
            fix = least_squares_fix(
                np.array([f[0] for f in fresh]),
                np.array([f[1] for f in fresh]),
                guess,
            )
            if fix is not None:
                p, rms = fix
                self.fixes.append(p)
                if not self.ekf.is_initialized():
                    yaw0 = quat_to_euler(self.att.q)[2] if self.att.q is not None else 0.0
                    self.ekf.init(p, t_wall, yaw0=yaw0)
                else:
                    # With 3 anchors, 1 blocked anchor can STILL make least-squares appear clean (rms < 0.25m)
                    # at a shifted fake point! Never reset if >= 2 anchors currently agree with the EKF.
                    n_agree = sum(
                        1 for apos, arng in fresh
                        if abs(arng - float(np.linalg.norm(self.ekf.x[:2] - apos))) < max(0.45, 3.5 * self.range_sigma)
                    )
                    recently_accepted = (self.ekf.last_accept_t is not None) and ((t_wall - self.ekf.last_accept_t) < 0.8)
                    if n_agree >= 2 or recently_accepted:
                        self.disagree = 0
                    elif rms < self.CLEAN_FIX_RMS:
                        sigma = math.sqrt(max(np.linalg.eigvalsh(self.ekf.P[:2, :2])))
                        far = np.linalg.norm(p - self.ekf.x[:2]) > max(0.6, 3.0 * sigma + 2.0 * self.range_sigma)
                        self.disagree = self.disagree + 1 if far else 0
                    else:
                        self.disagree = 0

                # Restart ONLY if filter has truly lost track of ALL anchors for a sustained period
                if self.disagree >= self.DIVERGED_FIXES:
                    self.ekf.init(p, t_wall, yaw0=self.ekf.yaw0)
                    self.disagree = 0
                    self.n_restarts += 1

        if not self.ekf.is_initialized():
            return

        # Fallback CV predict if IMU isn't active
        self.ekf.predict_cv(t_wall)

        if self.ekf.update_range(a["pos"], r, t_wall=t_wall, anchor_id=tag):
            self.n_used += 1
        else:
            self.n_rejected += 1
        self.track.append(self.ekf.x[:2].copy())
