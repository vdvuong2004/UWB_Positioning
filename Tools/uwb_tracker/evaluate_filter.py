"""
Quantitative Benchmark & Verification for UWB_IMU_Filter.

Simulates a challenging indoor tracking run matching UWB_Positioning hardware:
  - 3 Anchors matching anchors.json: (0, 4.5), (0, 0), (-4.9, 4.5)
  - Tag starts stationary for 1.0s at an unknown initial heading (+125 deg)
  - Moves along a figure-8 path with Roll/Pitch tilt oscillation, gyro Z bias (+0.8 dps),
    and accelerometer bias (+0.02 g)
  - Sustains TWO heavy NLOS obstacle blockages:
      * Anchor 3 blocked during t = 5.0..6.5 s (+1.1 m bias, 60 UWB frames!)
      * Anchor 1 blocked during t = 10.0..11.2 s (+0.9 m bias, 48 UWB frames!)

Compares 4 approaches on identical input data:
  1. Raw Least-Squares (Gauss-Newton)
  2. Legacy UWB-Only EKF (from UWB_Positioning repo: GATE=3.0 + hard-reset at 6 rejects)
  3. New Robust UWB-Only EKF (fallback mode without IMU)
  4. New UWB + IMU Tightly-Coupled 8-state EKF (full sensor fusion)
"""

import math
import os
import numpy as np

from attitude_filter import GRAVITY, euler_to_quat, quat_to_rotmat
from uwb_imu_ekf import FusionTracker, least_squares_fix


class LegacyRangeEKF:
    """Exact copy of original RangeEKF from UWB_Positioning/Tools/uwb_tracker/uwb_tracker.py."""
    GATE = 3.0

    def __init__(self, range_sigma=0.12, accel_sigma=0.5):
        self.r_var = range_sigma ** 2
        self.q = accel_sigma ** 2
        self.x = None
        self.P = None
        self.t = None
        self.rejected_in_row = 0

    def init(self, pos, t):
        self.x = np.array([pos[0], pos[1], 0.0, 0.0])
        self.P = np.diag([0.3 ** 2, 0.3 ** 2, 0.5 ** 2, 0.5 ** 2])
        self.t = t
        self.rejected_in_row = 0

    def predict(self, t):
        dt = max(t - self.t, 0.0)
        self.t = t
        if dt == 0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        dt2, dt3, dt4 = dt * dt, dt ** 3, dt ** 4
        Q = self.q * np.array([
            [dt4 / 4, 0, dt3 / 2, 0],
            [0, dt4 / 4, 0, dt3 / 2],
            [dt3 / 2, 0, dt2, 0],
            [0, dt3 / 2, 0, dt2],
        ])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, anchor, r):
        d = self.x[:2] - anchor
        pred = float(np.linalg.norm(d))
        if pred < 1e-6:
            return False
        H = np.array([d[0] / pred, d[1] / pred, 0.0, 0.0])
        S = float(H @ self.P @ H) + self.r_var
        y = r - pred
        if y * y / S > self.GATE ** 2:
            self.rejected_in_row += 1
            return False
        self.rejected_in_row = 0
        K = (self.P @ H) / S
        self.x = self.x + K * y
        self.P = (np.eye(4) - np.outer(K, H)) @ self.P
        return True


def run_benchmark():
    rng = np.random.default_rng(42)
    anchors = {
        "1": {"name": "A1", "pos": np.array([0.0, 4.5]), "bias": 0.0, "scale": 1.0},
        "2": {"name": "A2", "pos": np.array([0.0, 0.0]), "bias": 0.0, "scale": 1.0},
        "3": {"name": "A3", "pos": np.array([-4.9, 4.5]), "bias": 0.0, "scale": 1.0},
    }
    centre = np.array([-1.6, 2.8])
    span = 1.6
    omega_path = 2.0 * math.pi / 16.0
    yaw_offset = math.radians(125.0)
    gyro_bias_dps = np.array([0.2, -0.15, 0.80])
    acc_bias_g = np.array([0.015, -0.012, 0.005])
    sigma_r = 0.12

    def truth_at(t):
        # Smooth C^2 phase progression tau(t) starting at rest (t < 1.0)
        # Body faces arbitrary initial heading 125 deg and turns smoothly with the figure-8!
        if t < 1.0:
            tau = 0.0
            dtau = 0.0
            ddtau = 0.0
        elif t < 2.2:
            # Smooth ramp up over 1.2 s using polynomial quintic/cosine
            u = (t - 1.0) / 1.2
            s = 0.5 * (1.0 - math.cos(math.pi * u))
            ds = 0.5 * (math.pi / 1.2) * math.sin(math.pi * u)
            # Integrate s smoothly: for simplicity, use s*omega as dtau with exact derivative
            tau = (t - 1.0) - (1.2 / math.pi) * math.sin(math.pi * u) if False else None
            # Let's define smooth phase directly: tau = 0.5 * t_eff^2 / ramp at start
            tau = (t - 1.0) ** 2 / (2.0 * 1.2)
            dtau = (t - 1.0) / 1.2
            ddtau = 1.0 / 1.2
        else:
            tau = 0.6 + (t - 2.2)
            dtau = 1.0
            ddtau = 0.0

        w = omega_path * tau
        dw = omega_path * dtau
        ddw = omega_path * ddtau

        # Local figure-8 rotated so initial tangent aligns with yaw_offset = 125 deg
        # Unrotated initial tangent at w=0 is (1, 1.1) -> angle ~47.73 deg
        base_ang = math.atan2(1.1, 1.0)
        rot_ang = yaw_offset - base_ang
        cr_a, sr_a = math.cos(rot_ang), math.sin(rot_ang)

        lx = span * math.sin(w)
        ly = 0.55 * span * math.sin(2.0 * w)
        dlx_dw = span * math.cos(w)
        dly_dw = 1.1 * span * math.cos(2.0 * w)
        ddlx_dw2 = -span * math.sin(w)
        ddly_dw2 = -2.2 * span * math.sin(2.0 * w)

        lvx = dlx_dw * dw
        lvy = dly_dw * dw
        lax = ddlx_dw2 * (dw ** 2) + dlx_dw * ddw
        lay = ddly_dw2 * (dw ** 2) + dly_dw * ddw

        px = centre[0] + cr_a * lx - sr_a * ly
        py = centre[1] + sr_a * lx + cr_a * ly
        vx = cr_a * lvx - sr_a * lvy
        vy = sr_a * lvx + cr_a * lvy
        ax = cr_a * lax - sr_a * lay
        ay = sr_a * lax + cr_a * lay

        # Smooth physical heading: rotates continuously with path + gentle yaw oscillation
        yaw = yaw_offset + 0.5 * math.sin(0.6 * w)
        yaw_rate = 0.5 * 0.6 * math.cos(0.6 * w) * dw
        roll = 0.10 * math.sin(2.0 * t)
        pitch = 0.08 * math.cos(1.5 * t)
        return np.array([px, py]), np.array([vx, vy]), np.array([ax, ay]), roll, pitch, yaw, yaw_rate

    # Estimators
    legacy_ekf = LegacyRangeEKF(range_sigma=sigma_r, accel_sigma=0.5)
    legacy_last = {}
    legacy_disagree = 0
    legacy_restarts = 0

    robust_uwb_only = FusionTracker(anchors=anchors, range_sigma=sigma_r, accel_sigma_no_imu=0.8)
    fusion_tracker = FusionTracker(
        anchors=anchors, range_sigma=sigma_r, accel_sigma=0.45,
        gyro_z_sigma=0.015, accel_bias_rw=0.0015, auto_align_yaw=True
    )

    # Logs for evaluation
    ts_eval = []
    gt_pts = []
    ls_pts = []
    leg_pts = []
    rob_pts = []
    fus_pts = []
    nlos_flags = []

    dt = 0.01
    T_TOTAL = 18.0
    n_steps = int(T_TOTAL / dt)
    q_prev = None

    for step in range(n_steps):
        t = step * dt
        p, _, a_w, roll, pitch, yaw, yaw_rate = truth_at(t)
        q_bw = euler_to_quat(roll, pitch, yaw)
        R_bw = quat_to_rotmat(q_bw)

        a_spec = np.array([a_w[0], a_w[1], GRAVITY])
        a_body_g = (R_bw.T @ a_spec) / GRAVITY + acc_bias_g + rng.normal(0.0, 0.008, 3)

        if q_prev is None:
            w_body = np.zeros(3)
        else:
            q_conj = np.array([q_prev[0], -q_prev[1], -q_prev[2], -q_prev[3]])
            from attitude_filter import quat_mul
            dq = quat_mul(q_conj, q_bw)
            if dq[0] < 0:
                dq = -dq
            v_norm = float(np.linalg.norm(dq[1:]))
            if v_norm > 1e-12:
                ang = 2.0 * math.atan2(v_norm, dq[0])
                w_body = (ang / dt) * (dq[1:] / v_norm)
            else:
                w_body = np.zeros(3)
        q_prev = q_bw
        g_body_dps = np.rad2deg(w_body) + gyro_bias_dps + rng.normal(0.0, 0.2, 3)

        # Feed 100 Hz IMU to fusion tracker
        fusion_tracker.add_imu(t, t * 1000.0, a_body_g, g_body_dps)

        # Every 25 ms (2-3 steps -> 40 Hz UWB round)
        if step % 3 == 0:
            is_nlos_now = (5.0 <= t <= 6.5) or (10.0 <= t <= 11.2)
            ls_now = None
            for tag, a in anchors.items():
                r = float(np.linalg.norm(p - a["pos"])) + rng.normal(0.0, sigma_r)
                if tag == "3" and 5.0 <= t <= 6.5:
                    r += 1.15 + rng.uniform(-0.1, 0.2)
                elif tag == "1" and 10.0 <= t <= 11.2:
                    r += 0.95 + rng.uniform(-0.1, 0.2)
                elif rng.random() < 0.015:
                    r += rng.uniform(0.5, 1.2)
                r = max(r, 0.05)

                # 1. Legacy UWB-only EKF
                legacy_last[tag] = (t, r)
                fresh = [(anchors[k]["pos"], v[1]) for k, v in legacy_last.items() if t - v[0] < 1.5]
                if len(fresh) >= 3:
                    guess = legacy_ekf.x[:2] if legacy_ekf.x is not None else centre
                    fix = least_squares_fix(np.array([f[0] for f in fresh]), np.array([f[1] for f in fresh]), guess)
                    if fix is not None:
                        ls_now, rms = fix
                        if legacy_ekf.x is None:
                            legacy_ekf.init(ls_now, t)
                        elif rms < 0.25:
                            sig = math.sqrt(max(np.linalg.eigvalsh(legacy_ekf.P[:2, :2])))
                            far = np.linalg.norm(ls_now - legacy_ekf.x[:2]) > max(0.5, 3 * sig + 2 * sigma_r)
                            legacy_disagree = legacy_disagree + 1 if far else 0
                        if legacy_ekf.rejected_in_row >= 6 or legacy_disagree >= 4:
                            legacy_ekf.init(ls_now, t)
                            legacy_disagree = 0
                            legacy_restarts += 1
                if legacy_ekf.x is not None:
                    legacy_ekf.predict(t)
                    legacy_ekf.update(a["pos"], r)

                # 2. New Robust UWB-only (no IMU)
                robust_uwb_only.add_range(t, tag, r, r)

                # 3. New UWB + IMU Fusion
                fusion_tracker.add_range(t, tag, r, r)

            if ls_now is not None and legacy_ekf.x is not None and fusion_tracker.ekf.is_initialized():
                ts_eval.append(t)
                gt_pts.append(p.copy())
                ls_pts.append(ls_now.copy())
                leg_pts.append(legacy_ekf.x[:2].copy())
                rob_pts.append(robust_uwb_only.ekf.x[:2].copy())
                fus_pts.append(fusion_tracker.ekf.x[:2].copy())
                nlos_flags.append(is_nlos_now)

    gt = np.array(gt_pts)
    ls = np.array(ls_pts)
    leg = np.array(leg_pts)
    rob = np.array(rob_pts)
    fus = np.array(fus_pts)
    nlos = np.array(nlos_flags)

    def metrics(est):
        err = np.linalg.norm(est - gt, axis=1)
        rms_all = float(np.sqrt(np.mean(err ** 2)))
        rms_los = float(np.sqrt(np.mean(err[~nlos] ** 2)))
        rms_nlos = float(np.sqrt(np.mean(err[nlos] ** 2)))
        max_err = float(np.max(err))
        return rms_all, rms_los, rms_nlos, max_err

    print("=== BENCHMARK RESULTS (with 1.5s & 1.2s NLOS Obstacle Bursts) ===")
    for name, est in [
        ("1. Raw Least-Squares", ls),
        ("2. Legacy UWB-Only EKF", leg),
        ("3. Robust UWB-Only EKF", rob),
        ("4. New UWB + IMU EKF", fus),
    ]:
        all_r, los_r, nlos_r, mx = metrics(est)
        print(f"{name:24s} | RMS All: {all_r:.3f} m | LOS: {los_r:.3f} m | NLOS: {nlos_r:.3f} m | Max: {mx:.3f} m")
    print(f"Legacy EKF false restarts: {legacy_restarts} | Fusion EKF restarts: {fusion_tracker.n_restarts}")
    yaw_err_deg = abs(math.degrees((fusion_tracker.ekf.get_yaw() - truth_at(T_TOTAL - dt)[5] + math.pi) % (2 * math.pi) - math.pi))
    print(f"Final Yaw error (auto-aligned from unknown 125 deg): {yaw_err_deg:.2f} deg")

    # Save comparison figure
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))

    # Left: 2D Trajectory
    for k, a in anchors.items():
        ax1.plot(*a["pos"], "^", markersize=11, label=f"Anchor {k}")
    ax1.plot(gt[:, 0], gt[:, 1], "k-", linewidth=2.2, label="Ground Truth")
    ax1.plot(ls[:, 0], ls[:, 1], ".", color="0.7", markersize=3, label="Raw LS")
    ax1.plot(leg[:, 0], leg[:, 1], "--", color="tab:orange", linewidth=1.3, label="Legacy EKF")
    ax1.plot(fus[:, 0], fus[:, 1], "-", color="tab:red", linewidth=2.0, label="New UWB+IMU EKF")
    ax1.set_aspect("equal")
    ax1.grid(True, alpha=0.3)
    ax1.set_xlabel("x (m)")
    ax1.set_ylabel("y (m)")
    ax1.set_title("2D Trajectory under Heavy NLOS Obstacles")
    ax1.legend(fontsize=8)

    # Right: Position error over time
    ts = np.array(ts_eval)
    ax2.axvspan(5.0, 6.5, color="red", alpha=0.12, label="NLOS Block (Anchor 3)")
    ax2.axvspan(10.0, 11.2, color="purple", alpha=0.12, label="NLOS Block (Anchor 1)")
    ax2.plot(ts, np.linalg.norm(ls - gt, axis=1), color="0.7", alpha=0.7, linewidth=1.0, label="Raw LS")
    ax2.plot(ts, np.linalg.norm(leg - gt, axis=1), color="tab:orange", linewidth=1.3, label="Legacy EKF")
    ax2.plot(ts, np.linalg.norm(rob - gt, axis=1), color="tab:blue", linewidth=1.3, label="Robust UWB-Only")
    ax2.plot(ts, np.linalg.norm(fus - gt, axis=1), color="tab:red", linewidth=1.8, label="New UWB+IMU EKF")
    ax2.grid(True, alpha=0.3)
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("2D Position Error (m)")
    ax2.set_title("Position Error Over Time")
    ax2.legend(fontsize=8)

    out_png = os.path.join(os.path.dirname(os.path.abspath(__file__)), "benchmark_comparison.png")
    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    print(f"Saved plot: {out_png}")


if __name__ == "__main__":
    run_benchmark()
