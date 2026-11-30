"""
UWB tag tracker: ranges from the tag (board B) -> Kalman filter -> live 2D map.

The tag (uwb_tag in the Dw3000 library examples) prints one line per range:
    DIST 1 1.29 m raw 1.33
The first number is the range after the tag's compensation and IIR filter
(uwb_tag v3.0+); lines without "raw" (older tags) are raw ranges and get
bias_m subtracted here. This script reads those lines from its USB serial port, runs an extended
Kalman filter (state x, y, vx, vy; constant-velocity model) that is updated
with every single range, and draws the anchors, the range circles, the raw
least-squares fixes and the filtered track.

With --imu it also reads the tag's IMU lines (uwb_tag v3.3+; v3.4+ stamps the DIST
lines with the same clock) and runs the IMU + Kalman chain of the course notes:
calibrated IMU -> attitude (gyro + gravity, complementary filter) -> body to world ->
gravity removal -> EKF prediction with the linear acceleration as input, updated by
the raw ranges (compensated here) and by zero-velocity updates while the tag stands
still. The tag's MPU6050 has no magnetometer: imu.yaw0_deg in anchors.json is the
angle from the map x axis to the tag's x axis at start, then the gyro follows yaw.
The UWB-only EKF is drawn in grey for comparison.

Usage:
    python uwb_tracker.py --port COM6                 live, from board B
    python uwb_tracker.py --port COM6 --log run.txt   live, and save the raw lines
    python uwb_tracker.py --replay run.txt            play a saved run back
    python uwb_tracker.py --simulate                  synthetic tag, no hardware
    add --raw to show the unfiltered least-squares fix instead of the EKF
    add --imu to fuse the IMU (works with --port, --replay and --simulate)

Live: press f in the map window to step the tag's round period (25/100/50/20/10/0 ms).

Anchor positions, per-anchor range compensation (scale, bias_m), the tag's IIR
coefficient (iir_alpha) and noise settings: anchors.json.
"""

import argparse
import heapq
import json
import math
import os
import queue
import re
import threading
import time
from collections import deque

import numpy as np

G = 9.80665
# Group 3 present: group 2 is compensated and filtered by the tag (uwb_tag v3.0+), group 3 is
# the raw range. Group 4: tag millis() of the range (uwb_tag v3.4+), the clock of the IMU lines.
DIST_RE = re.compile(r"DIST\s+(\S+)\s+(-?\d+(?:\.\d+)?)\s*m(?:\s+raw\s+(-?\d+(?:\.\d+)?))?(?:\s+t\s+(\d+))?")
# IMU <t_ms> ax ay az (g) gx gy gz (deg/s), uwb_tag v3.3+.
IMU_RE = re.compile(r"\bIMU\s+(\d+)((?:\s+-?\d+(?:\.\d+)?){6})\s*$")
ANCHORS_RE = re.compile(r"anchors:(.*)")
PERIOD_RE = re.compile(r"round period (\d+) ms")
RATE_RE = re.compile(r"RATE period (\d+) ms\s+round ([\d.]+) ms")
SPREAD_RE = re.compile(r"SPREAD (\S+) n \d+\s+([\d.]+) Hz")


def load_config(path):
    with open(path, encoding="utf-8") as f:
        cfg = json.load(f)
    anchors = {}
    for tag, a in cfg["anchors"].items():
        anchors[tag] = {
            "name": a.get("name", tag),
            "pos": np.array([float(a["x"]), float(a["y"])]),
            "bias": float(a.get("bias_m", 0.0)),
            "scale": float(a.get("scale", 1.0)),
        }
    map_size = cfg.get("map_size_m")
    # range_sigma_raw_m: --imu uses the raw ranges (no median/IIR on the tag): std ~0.11 m,
    # plus multipath spikes; 0.3 halved the jitter and the restarts on a real log (walk 2026-11-23).
    # raw_median: median of the last N raw ranges per anchor before the EKF (1 = off); drops
    # single multipath spikes at the cost of ~N/2 frames of lag, far less than the tag's IIR.
    imu = {"yaw0_deg": 0.0, "accel_noise_mps2": 1.0, "bias_walk_mps2": 0.02, "range_sigma_raw_m": 0.3,
           "raw_median": 1}
    imu.update({k: float(v) for k, v in cfg.get("imu", {}).items() if k in imu})
    return (anchors, float(cfg.get("range_sigma_m", 0.12)), float(cfg.get("accel_sigma_mps2", 0.5)),
            float(map_size) if map_size else None, float(cfg.get("iir_alpha", 0.1)), imu)


# ---------------------------------------------------------------------------
# Sources. Each puts events on a queue (t = PC seconds, t_tag = tag seconds):
#   ("D", t, anchor, r_filt, r_raw or None, t_tag or None)   one range
#   ("I", t, t_tag, [ax, ay, az] g, [gx, gy, gz] deg/s)       one IMU sample
# ---------------------------------------------------------------------------

def parse_event(line, t):
    m = DIST_RE.search(line)
    if m:
        raw, tt = m.group(3), m.group(4)
        return ("D", t, m.group(1), float(m.group(2)), float(raw) if raw else None,
                int(tt) / 1000.0 if tt else None)
    m = IMU_RE.search(line)
    if m:
        v = [float(s) for s in m.group(2).split()]
        return ("I", t, int(m.group(1)) / 1000.0, v[:3], v[3:])
    return None

def open_serial(port, baud):
    import serial

    try:
        ser = serial.Serial(port, baud, timeout=0.2)
    except serial.SerialException as e:
        raise SystemExit(f"cannot open {port}: {e}\n(close the Arduino Serial Monitor or any other program using it)")
    ser.dtr = True
    return ser


def send_compensation(ser, anchors, iir_alpha):
    """Give the tag its per-anchor range compensation and IIR coefficient (uwb_tag v3.0+)."""
    for tag, a in anchors.items():
        if tag.isdigit():
            ser.write(f"C{tag} {a['scale']:.4f} {a['bias']:.3f}\n".encode())
            time.sleep(0.02)
    ser.write(f"L{iir_alpha:.3f}\n".encode())


def serial_source(ser, out, anchors, log_path, stop, tag_info, iir_alpha):
    # Line-buffered: this thread is a daemon and may be killed without close().
    log = open(log_path, "a", encoding="utf-8", buffering=1) if log_path else None
    t0 = time.monotonic()
    asked = set()
    buf = b""
    try:
        while not stop.is_set():
            buf += ser.read(256)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                t = time.monotonic() - t0
                if log:
                    log.write(f"{t:.3f} {line}\n")
                ev = parse_event(line, t)
                if ev:
                    out.put(ev)
                    continue
                # Rate report of the tag (uwb_tag v2.1+), shown on the map.
                m = PERIOD_RE.search(line)
                if m:
                    tag_info["period"] = int(m.group(1))
                    tag_info["round"] = None
                    tag_info["hz"] = {}
                    print(f"[serial] {line}")
                    continue
                m = RATE_RE.search(line)
                if m:
                    tag_info["period"] = int(m.group(1))
                    tag_info["round"] = float(m.group(2))
                    continue
                m = SPREAD_RE.search(line)
                if m:
                    tag_info.setdefault("hz", {})[m.group(1)] = float(m.group(2))
                    continue
                m = ANCHORS_RE.search(line)
                if m:
                    # Turn on every anchor in anchors.json that the tag skips
                    # (keys 1..9 toggle the anchor with that ID).
                    enabled = set(m.group(1).split())
                    for tag in anchors:
                        if tag not in enabled and len(tag) == 1 and tag.isdigit() and tag not in asked:
                            ser.write(tag.encode())
                            asked.add(tag)
                            time.sleep(0.05)
                    send_compensation(ser, anchors, iir_alpha)
                    print(f"[serial] {line}")
    finally:
        ser.close()
        if log:
            log.close()


def replay_source(path, out, speed, stop):
    t_start = time.monotonic()
    with open(path, encoding="utf-8") as f:
        for row in f:
            if stop.is_set():
                return
            parts = row.split(" ", 1)
            if len(parts) != 2:
                continue
            try:
                t = float(parts[0])
            except ValueError:
                continue
            ev = parse_event(parts[1], t)
            if not ev:
                continue
            wait = t / speed - (time.monotonic() - t_start)
            if wait > 0:
                time.sleep(wait)
            out.put(ev)


def simulate_events(anchors, sigma, seed=1):
    """Tag lying flat walks a figure-eight inside the anchor area, nose first (so it yaws;
    body x along map x at the start, imu.yaw0_deg = 0), and stops for 4 s once per lap.
    Every anchor ranged each 25 ms frame (the tag sends raw ranges, compensated = filtered
    here), IMU at 100 Hz with a small bias and noise. Yields (event, true position)."""
    rng = np.random.default_rng(seed)
    pts = np.array([a["pos"] for a in anchors.values()])
    centre = pts.mean(axis=0)
    span = max(np.ptp(pts[:, 0]), np.ptp(pts[:, 1]), 1.0) * 0.3
    lap, still = 20.0, 4.0
    w = 2 * math.pi / lap
    acc_bias = np.array([0.01, -0.008, 0.0])  # g, left after calibration
    gyro_bias = np.array([0.1, -0.1, 0.3])  # deg/s, left after the start-up bias

    def heading(s):
        return math.atan2(math.cos(2 * w * s), math.cos(w * s))

    def state(t):
        """Position, world acceleration, yaw (0 at the start), yaw rate."""
        tau = t % (lap + still)
        if tau >= lap:  # standing at the start point
            return centre.copy(), np.zeros(2), 0.0, 0.0
        # Path parameter s(tau): speeds up from and slows down to a stop (s' = 0 at both ends).
        c = 2 * math.pi / lap
        s = tau - math.sin(c * tau) / c
        sd = 1 - math.cos(c * tau)
        sdd = c * math.sin(c * tau)
        p = centre + span * np.array([math.sin(w * s), math.sin(2 * w * s) / 2])
        p1 = span * np.array([w * math.cos(w * s), w * math.cos(2 * w * s)])
        p2 = span * np.array([-w * w * math.sin(w * s), -2 * w * w * math.sin(2 * w * s)])
        h = 1e-4
        rate = math.remainder(heading(s + h) - heading(s - h), 2 * math.pi) / (2 * h) * sd
        return p, p2 * sd * sd + p1 * sdd, math.remainder(heading(s) - heading(0), 2 * math.pi), rate

    k = 0
    while True:
        t = k * 0.005  # 5 ms tick
        p, acc, yaw, rate = state(t)
        if k % 2 == 0:
            c, sn = math.cos(yaw), math.sin(yaw)
            ab = np.array([c * acc[0] + sn * acc[1], -sn * acc[0] + c * acc[1]]) / G  # world -> body
            a = np.array([ab[0], ab[1], 1.0]) + acc_bias + rng.normal(0, 0.004, 3)
            g = gyro_bias + np.array([0, 0, math.degrees(rate)]) + rng.normal(0, 0.05, 3)
            yield ("I", t, t, list(a), list(g)), p
        if k % 5 == 0:
            for tag, an in anchors.items():
                r = np.linalg.norm(p - an["pos"]) + rng.normal(0, sigma)
                if rng.random() < 0.03:
                    r += rng.uniform(0.5, 1.5)  # occasional NLOS-like outlier
                r = max(r, 0.0)
                yield ("D", t, tag, r, (r + an["bias"]) / an["scale"], t), p
        k += 1


def simulate_source(anchors, sigma, out, stop):
    t0 = time.monotonic()
    for ev, _ in simulate_events(anchors, sigma):
        if stop.is_set():
            return
        wait = ev[1] - (time.monotonic() - t0)
        if wait > 0:
            time.sleep(wait)
        out.put(ev)


# ---------------------------------------------------------------------------
# Positioning
# ---------------------------------------------------------------------------

def least_squares_fix(anchor_pos, ranges, guess):
    """Gauss-Newton on sum (|p - a_i| - r_i)^2. Needs 3+ anchors.
    Returns (position, rms range residual) or None."""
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


class RangeEKF:
    """Constant-velocity EKF updated with one range at a time."""

    GATE = 3.0  # reject a range whose innovation is beyond 3 sigma

    def __init__(self, range_sigma, accel_sigma):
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
        q = self.q
        dt2, dt3, dt4 = dt * dt, dt ** 3, dt ** 4
        Q = q * np.array([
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


def _skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def _rot_exp(phi):
    """Rotation matrix of the rotation vector phi (Rodrigues)."""
    phi = np.asarray(phi, dtype=float)
    th = float(np.linalg.norm(phi))
    if th < 1e-9:
        return np.eye(3) + _skew(phi)
    k = _skew(phi / th)
    return np.eye(3) + math.sin(th) * k + (1 - math.cos(th)) * k @ k


class Attitude:
    """Body -> world rotation R (world: map x, map y, z up). The gyro turns R; the
    accelerometer pulls the tilt back toward gravity. This is the complementary filter of
    the notes in vector form (Mahony, P term): the gyro is trusted over ~1/KP s, the gravity
    direction over longer times. While the tag moves the accelerometer also sees the motion
    (a 0.1 g push changes |a| by only 0.5%, so a gate on |a| does not catch it) and would be
    turned into tilt, so the pull is strong only when the caller says the tag stands still.
    Yaw has no reference (the MPU6050 has no magnetometer): it starts at yaw0 and follows the gyro."""

    KP_STILL = 1.0  # rad/s per unit of tilt error, standing still
    KP_MOVING = 0.02  # moving: ~50 s, the gyro alone drifts far less in that time
    ACC_GATE_G = 0.1  # no tilt correction while |a| is further than this from 1 g

    def __init__(self, yaw0_rad):
        self.yaw0 = yaw0_rad
        self.R = None
        self.t = None
        self.w_prev = None

    def reset(self):
        self.R = None

    def update(self, t, a_g, w_dps, still=True):
        """a_g: specific force in g (reads +1 on an up axis at rest), w_dps: rate in deg/s.
        Returns the linear acceleration in the world frame, m/s^2 (gravity removed)."""
        a = np.asarray(a_g, dtype=float)
        n = float(np.linalg.norm(a))
        if self.R is None:
            # Roll and pitch from gravity (notes ch. 6), yaw from the config.
            roll = math.atan2(a[1], a[2])
            pitch = math.atan2(-a[0], math.hypot(a[1], a[2]))
            self.R = _rot_exp([0, 0, self.yaw0]) @ _rot_exp([0, pitch, 0]) @ _rot_exp([roll, 0, 0])
            self.t = t
        else:
            dt = t - self.t
            self.t = t
            w_now = np.radians(np.asarray(w_dps, dtype=float))
            # Trapezoid over the interval: a sample late by a long exchange (35 ms) at the
            # start or end of a fast turn costs degrees with the rectangle rule.
            w = 0.5 * (w_now + self.w_prev) if self.w_prev is not None else w_now
            self.w_prev = w_now
            if 0 < dt < 0.2:
                if n > 1e-3 and abs(n - 1.0) < self.ACC_GATE_G:
                    up_body = self.R[2]  # world z seen in the body frame (R^T e_z)
                    w = w + (self.KP_STILL if still else self.KP_MOVING) * np.cross(a / n, up_body)
                self.R = self.R @ _rot_exp(w * dt)
                u, _, vt = np.linalg.svd(self.R)  # keep R orthonormal
                self.R = u @ vt
        return self.R @ a * G - np.array([0.0, 0.0, G])

    def gravity_residual(self, a_g):
        """|a - gravity expected from the attitude| in g (0 before the first sample). A steady
        push looks like a tilt to the accelerometer alone; without rotation on the gyro, the
        attitude does not tilt, so the push shows here."""
        if self.R is None:
            return 0.0
        return float(np.linalg.norm(np.asarray(a_g, dtype=float) - self.R[2]))

    def euler_deg(self):
        R = self.R
        return (math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(-math.asin(max(-1.0, min(1.0, R[2, 0])))),
                math.degrees(math.atan2(R[1, 0], R[0, 0])))


class ImuEKF:
    """EKF of the notes (state p, v; IMU acceleration as the input u of the prediction),
    with a range (UWB) measurement instead of a GPS position, so H is the range Jacobian.
    State x, y, vx, vy, bx, by: b is the accelerometer bias left after calibration, on the
    body x/y axes (it turns with the tag), m/s^2, random walk; the ranges and the
    zero-velocity updates make it observable. Same interface as RangeEKF so Tracker can drive it."""

    GATE = 3.0
    IMU_STALE_S = 0.2  # older input: predict with u = 0 and the constant-velocity noise
    ZUPT_SIGMA = 0.03  # m/s
    # Skip a zero-velocity update the state disagrees with (chi-square, 2 dof, 99%): slow,
    # smooth motion looks like standing still to the IMU alone.
    ZUPT_GATE = 9.21
    # After this many ranges in a row fail the gate the filter is overconfident (e.g. a long
    # stand-still shrank P, then the tag starts moving): widen P a bit per rejected range.
    INFLATE_AFTER = 3

    def __init__(self, range_sigma, accel_noise, bias_walk, accel_sigma_no_imu):
        self.r_var = range_sigma ** 2
        self.qa = accel_noise ** 2
        self.qb = bias_walk ** 2
        self.qcv = accel_sigma_no_imu ** 2
        self.x = None
        self.P = None
        self.t = None
        self.u = None
        self.u_t = None
        self.M = np.eye(2)  # body x/y -> world x/y of the held sample
        self.rejected_in_row = 0
        self.bias = np.zeros(2)  # kept across restarts

    def init(self, pos, t):
        self.x = np.array([pos[0], pos[1], 0.0, 0.0, self.bias[0], self.bias[1]])
        self.P = np.diag([0.3 ** 2, 0.3 ** 2, 0.5 ** 2, 0.5 ** 2, 0.2 ** 2, 0.2 ** 2])
        self.t = t
        self.rejected_in_row = 0

    def set_input(self, t, u_xy, M):
        """New IMU sample (world linear acceleration x/y, body->world rotation of the x/y
        axes): predict up to it with the previous one (zero-order hold), then hold it."""
        self.predict(t)
        self.u = np.asarray(u_xy, dtype=float)
        self.M = M
        self.u_t = t

    def predict(self, t):
        if self.x is None:
            return
        dt = t - self.t
        if dt <= 0:
            return
        self.t = t
        imu = self.u is not None and t - self.u_t < self.IMU_STALE_S
        F = np.eye(6)
        F[0, 2] = F[1, 3] = dt
        Gm = np.zeros((6, 2))
        Gm[0, 0] = Gm[1, 1] = 0.5 * dt * dt
        Gm[2, 0] = Gm[3, 1] = dt
        if imu:
            # p += v dt + (u - M b) dt^2 / 2,  v += (u - M b) dt  (notes 13.2, F and B)
            F[0:2, 4:6] = -0.5 * dt * dt * self.M
            F[2:4, 4:6] = -dt * self.M
            self.x = F @ self.x + Gm @ self.u
            q = self.qa
        else:
            self.x = F @ self.x
            q = self.qcv
        Q = q * Gm @ Gm.T
        Q[4, 4] += self.qb * dt
        Q[5, 5] += self.qb * dt
        self.P = F @ self.P @ F.T + Q
        self.bias = self.x[4:6].copy()

    def _correct(self, H, y, Rm):
        S = H @ self.P @ H.T + Rm
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(6) - K @ H) @ self.P
        self.bias = self.x[4:6].copy()

    def update(self, anchor, r):
        d = self.x[:2] - anchor
        pred = float(np.linalg.norm(d))
        if pred < 1e-6:
            return False
        H = np.array([[d[0] / pred, d[1] / pred, 0, 0, 0, 0]])
        y = r - pred
        S = float((H @ self.P @ H.T)[0, 0]) + self.r_var
        if y * y / S > self.GATE ** 2:
            self.rejected_in_row += 1
            if self.rejected_in_row >= self.INFLATE_AFTER:
                self.P[0:2, 0:2] += np.eye(2) * 0.05 ** 2
                self.P[2:4, 2:4] += np.eye(2) * 0.1 ** 2
            return False
        self.rejected_in_row = 0
        self._correct(H, np.array([y]), np.array([[self.r_var]]))
        return True

    def zupt(self):
        """Zero-velocity update: the IMU says the tag stands still. Returns True if applied."""
        if self.x is None:
            return False
        H = np.zeros((2, 6))
        H[0, 2] = H[1, 3] = 1
        y = -self.x[2:4]
        Rm = np.eye(2) * self.ZUPT_SIGMA ** 2
        if float(y @ np.linalg.solve(H @ self.P @ H.T + Rm, y)) > self.ZUPT_GATE:
            return False
        self._correct(H, y, Rm)
        return True


class Tracker:
    # A least-squares fix counts as clean when its rms range residual is below this.
    CLEAN_FIX_RMS = 0.25
    # Restart the filter after this many clean fixes in a row disagree with it.
    DIVERGED_FIXES = 4

    def __init__(self, anchors, range_sigma, accel_sigma, raw=False, ekf=None):
        self.anchors = anchors
        self.raw = raw  # no filter: the position is the least-squares fix itself
        self.last_fix = None  # (pos, rms)
        self.range_sigma = range_sigma
        self.ekf = ekf if ekf is not None else RangeEKF(range_sigma, accel_sigma)
        self.disagree = 0
        self.n_restarts = 0
        self.last = {}  # tag -> (t, corrected range)
        self.fixes = deque(maxlen=60)
        self.track = deque(maxlen=300)
        self.n_used = self.n_rejected = self.n_unknown = 0
        self.centre = np.mean([a["pos"] for a in anchors.values()], axis=0)

    def add(self, t, tag, r_raw, compensated=False):
        a = self.anchors.get(tag)
        if a is None:
            self.n_unknown += 1
            return
        r = r_raw if compensated else r_raw - a["bias"]
        self.last[tag] = (t, r)

        # Raw fix from the latest range of every anchor heard in the last 1.5 s.
        fresh = [(self.anchors[k]["pos"], v[1]) for k, v in self.last.items() if t - v[0] < 1.5]
        if self.raw:
            if len(fresh) >= 3:
                guess = self.last_fix[0] if self.last_fix is not None else self.centre
                fix = least_squares_fix(np.array([f[0] for f in fresh]), np.array([f[1] for f in fresh]), guess)
                if fix is not None:
                    self.last_fix = fix
                    self.fixes.append(fix[0])
                    self.track.append(fix[0].copy())
                    self.n_used += 1
            return

        if len(fresh) >= 3:
            guess = self.ekf.x[:2] if self.ekf.x is not None else self.centre
            fix = least_squares_fix(np.array([f[0] for f in fresh]), np.array([f[1] for f in fresh]), guess)
            if fix is not None:
                p, rms = fix
                self.fixes.append(p)
                if self.ekf.x is None:
                    self.ekf.init(p, t)
                elif rms < self.CLEAN_FIX_RMS:
                    # The filter can lock onto a wrong spot and still accept some
                    # ranges there; clean fixes that keep disagreeing reveal it.
                    sigma = math.sqrt(max(np.linalg.eigvalsh(self.ekf.P[:2, :2])))
                    far = np.linalg.norm(p - self.ekf.x[:2]) > max(0.5, 3 * sigma + 2 * self.range_sigma)
                    self.disagree = self.disagree + 1 if far else 0
                if self.ekf.rejected_in_row >= 6 or self.disagree >= self.DIVERGED_FIXES:
                    self.ekf.init(p, t)
                    self.disagree = 0
                    self.n_restarts += 1

        if self.ekf.x is None:
            return
        self.ekf.predict(t)
        if self.ekf.update(a["pos"], r):
            self.n_used += 1
        else:
            self.n_rejected += 1
        self.track.append(self.ekf.x[:2].copy())

    def add_event(self, ev):
        """UWB only: the tag's filtered range, PC time; IMU samples are ignored."""
        if ev[0] == "D":
            _, t, tag, r_filt, r_raw, _ = ev
            self.add(t, tag, r_filt, compensated=r_raw is not None)


class FusionTracker:
    """UWB + IMU (--imu). Runs on the tag clock, so it needs uwb_tag v3.4+ (DIST ... t <ms>);
    older tags fall back to the PC arrival time of the DIST lines.
      IMU sample: Attitude -> world linear acceleration -> EKF prediction (u), and a
                  zero-velocity update while the tag stands still.
      range:      raw range compensated here (scale * raw - bias): the tag's median/IIR/
                  dead band would add lag and correlated noise, which a Kalman filter assumes away.
    Alongside it, `uwb` is today's filter (tag-filtered ranges, constant-velocity EKF) for comparison.
    The tag prints a range after its frame, up to ~25 ms after IMU samples that are newer,
    so events wait LAG seconds and are then processed in time order."""

    LAG = 0.06
    STILL_N = 30  # 0.3 s of IMU samples
    STILL_ACC_G = 0.01  # accel spread (std, norm of the 3 axes) below this ...
    STILL_GYRO_DPS = 2.0  # ... and |w| below this on every sample ...
    STILL_GRAV_G = 0.02  # ... and accel within this of the attitude's gravity -> standing still (to the IMU)
    # Quiet (gyro and accel spread small) this long re-levels the tilt even if the attitude
    # disagrees: without it a tilt error > ~1 deg would never be pulled back (the pull is
    # strong only when still) and the gravity check would never pass again.
    QUIET_N = 100

    def __init__(self, anchors, range_sigma, accel_sigma, imu_cfg):
        self.anchors = anchors
        self.raw = False
        rs_raw = imu_cfg["range_sigma_raw_m"]
        self.ekf_imu = ImuEKF(rs_raw, imu_cfg["accel_noise_mps2"], imu_cfg["bias_walk_mps2"], accel_sigma)
        self.fused = Tracker(anchors, rs_raw, accel_sigma, ekf=self.ekf_imu)
        # With 3 anchors one bad raw range can still give a clean-looking fix; the IMU
        # carries the filter, so ask for more disagreeing fixes before a restart.
        self.fused.DIVERGED_FIXES = 10
        self.uwb = Tracker(anchors, range_sigma, accel_sigma)
        self.raw_median = max(1, int(imu_cfg.get("raw_median", 1)))
        self.raw_hist = {}  # anchor -> last raw_median compensated raw ranges
        self.att = Attitude(math.radians(imu_cfg["yaw0_deg"]))
        self.heap = []
        self.seq = 0
        self.newest = None
        self.offset = None  # min(PC time - tag time) seen on IMU lines
        self.still = deque(maxlen=self.STILL_N)
        self.gyro_bias = np.zeros(3)  # residual gyro bias, learned while standing still
        self.a_lin = np.zeros(3)
        self.stationary = False
        self.quiet_run = 0
        self.n_imu = self.n_zupt = self.n_zupt_skipped = self.n_dist_no_t = self.n_clock_resets = 0

    def __getattr__(self, name):  # the plot reads the fused tracker's fields
        if "fused" not in self.__dict__:
            raise AttributeError(name)
        return getattr(self.__dict__["fused"], name)

    def add_event(self, ev):
        if ev[0] == "I":
            off = ev[1] - ev[2]
            self.offset = off if self.offset is None else min(self.offset, off)
            tt = ev[2]
        else:
            tt = ev[5]
            if tt is None:
                self.n_dist_no_t += 1
                tt = ev[1] - (self.offset or 0.0)
        if self.newest is not None and tt < self.newest - 2.0:
            self._reset_clock()  # tag restarted
        self.newest = tt if self.newest is None else max(self.newest, tt)
        heapq.heappush(self.heap, (tt, self.seq, ev))
        self.seq += 1
        while self.heap and self.heap[0][0] <= self.newest - self.LAG:
            t, _, e = heapq.heappop(self.heap)
            self._process(t, e)

    def _reset_clock(self):
        self.heap.clear()
        self.newest = self.offset = None
        self.ekf_imu.x = self.uwb.ekf.x = None
        self.ekf_imu.u = None
        self.fused.last.clear()
        self.uwb.last.clear()
        self.att.reset()
        self.still.clear()
        self.n_clock_resets += 1

    def _process(self, t, ev):
        if ev[0] == "D":
            _, _, tag, r_filt, r_raw, _ = ev
            a = self.anchors.get(tag)
            r = a["scale"] * r_raw - a["bias"] if (a is not None and r_raw is not None) else r_filt
            if self.raw_median > 1:
                h = self.raw_hist.setdefault(tag, deque(maxlen=self.raw_median))
                h.append(r)
                r = float(np.median(h))
            self.fused.add(t, tag, r, compensated=True)
            self.uwb.add(t, tag, r_filt, compensated=r_raw is not None)
            return
        _, _, _, a, w = ev
        a = np.asarray(a, dtype=float)
        w = np.asarray(w, dtype=float)
        self.n_imu += 1
        self.still.append((a, float(np.linalg.norm(w - self.gyro_bias)), w))
        quiet = (len(self.still) == self.STILL_N
                 and max(s[1] for s in self.still) < self.STILL_GYRO_DPS
                 and float(np.linalg.norm(np.std([s[0] for s in self.still], axis=0))) < self.STILL_ACC_G)
        self.quiet_run = self.quiet_run + 1 if quiet else 0
        self.stationary = quiet and self.att.gravity_residual(
            np.mean([s[0] for s in self.still], axis=0)) < self.STILL_GRAV_G
        # The long-quiet escape only re-levels the tilt; ZUPT and the gyro bias need the
        # gravity check too (a slow, smooth walk can be quiet for a second).
        level = self.stationary or self.quiet_run >= self.QUIET_N
        self.a_lin = self.att.update(t, a, w - self.gyro_bias, still=level)
        self.ekf_imu.set_input(t, self.a_lin[:2], self.att.R[:2, :2])
        if self.stationary and self.ekf_imu.x is not None:
            if self.ekf_imu.zupt():
                self.n_zupt += 1
                # Learn the residual gyro bias (mostly the yaw drift) only when the ranges
                # agree too (a slow straight walk also looks still to the IMU), and from the
                # oldest sample of the window: a smooth start of a turn looks still for a while.
                self.gyro_bias += 0.005 * (self.still[0][2] - self.gyro_bias)
            else:
                self.n_zupt_skipped += 1


# ---------------------------------------------------------------------------
# Plot
# ---------------------------------------------------------------------------

def run_plot(tracker, q, snapshot=None, snapshot_after=15.0, map_size=None, ser=None, tag_info=None, fps=40):
    import matplotlib
    if snapshot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    # 'f' is matplotlib's fullscreen key; here it steps the tag's round period.
    plt.rcParams["keymap.fullscreen"] = [k for k in plt.rcParams["keymap.fullscreen"] if k != "f"]
    tag_info = tag_info if tag_info is not None else {}
    from matplotlib.animation import FuncAnimation
    from matplotlib.patches import Circle, Ellipse

    anchors = tracker.anchors
    pts = np.array([a["pos"] for a in anchors.values()])
    margin = 1.0
    fig, ax = plt.subplots(figsize=(13, 10))
    fig.subplots_adjust(left=0.06, right=0.98, bottom=0.06, top=0.95)
    ax.set_aspect("equal")
    if map_size:  # fixed square view centred on the anchors
        cx, cy = (pts.min(axis=0) + pts.max(axis=0)) / 2
        ax.set_xlim(cx - map_size / 2, cx + map_size / 2)
        ax.set_ylim(cy - map_size / 2, cy + map_size / 2)
    else:
        ax.set_xlim(pts[:, 0].min() - margin, pts[:, 0].max() + margin)
        ax.set_ylim(pts[:, 1].min() - margin, pts[:, 1].max() + margin)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    fusion = isinstance(tracker, FusionTracker)
    ax.set_title("UWB tag: raw least-squares position (no filter)" if tracker.raw
                 else "UWB tag: UWB + IMU EKF (grey: UWB-only EKF)" if fusion else "UWB tag: EKF position")

    colors = ["tab:blue", "tab:green", "tab:purple", "tab:orange", "tab:brown"]
    circles = {}
    for i, (tag, a) in enumerate(anchors.items()):
        c = colors[i % len(colors)]
        ax.plot(*a["pos"], marker="^", markersize=12, color=c, linestyle="none")
        ax.annotate(a["name"], a["pos"], textcoords="offset points", xytext=(8, 8), color=c)
        # Solid, opaque, light colour: dashes and alpha make it slower to blit.
        light = [0.65 + 0.35 * v for v in matplotlib.colors.to_rgb(c)]
        circ = Circle(a["pos"], 0.01, fill=False, edgecolor=light, linewidth=0.8)
        ax.add_patch(circ)
        circles[tag] = circ

    fix_dots, = ax.plot([], [], ".", color="0.6", markersize=4, label="least-squares fix (raw)")
    uwb_trail, = ax.plot([], [], "-", color="0.55", linewidth=1.2, label="UWB-only EKF (tag-filtered ranges)")
    uwb_trail.set_visible(fusion)
    # No alpha on the trail: a translucent 300-point line is the slowest artist to blit.
    trail, = ax.plot([], [], "-", color="#e8807f", linewidth=1.5,
                     label="raw track" if tracker.raw else "UWB + IMU EKF track" if fusion else "EKF track")
    tag_dot, = ax.plot([], [], "o", color="tab:red", markersize=11, label="tag (raw)" if tracker.raw else "tag (EKF)")
    ell = Ellipse((0, 0), 0, 0, fill=False, color="tab:red", alpha=0.6)
    ax.add_patch(ell)
    # Info box: a Tk label over the map when there is a window. A matplotlib text box
    # costs ~70 ms per draw (8x all the other artists), which capped the map at ~6 fps.
    info_label = None
    if not snapshot:
        try:
            import tkinter as tk
            info_label = tk.Label(fig.canvas.get_tk_widget(), text="", font=("Consolas", 9), justify="left",
                                  anchor="nw", bg="white", relief="solid", borderwidth=1, padx=6, pady=4)
            info_label.place(x=70, y=45)
        except Exception:
            info_label = None
    info = ax.text(0.01, 0.99, "", transform=ax.transAxes, va="top", family="monospace", fontsize=9,
                   bbox=dict(boxstyle="round", fc="white", alpha=0.8), visible=info_label is None)
    last_info = {"t": 0.0, "text": None}
    ax.legend(loc="lower right", fontsize=8)

    def on_key(event):
        if event.key == "f" and ser is not None:
            ser.write(b"f")

    fig.canvas.mpl_connect("key_press_event", on_key)

    def drain():
        n = 0
        while True:
            try:
                ev = q.get_nowait()
            except queue.Empty:
                return n
            tracker.add_event(ev)
            n += 1

    def frame(_):
        drain()
        for tag, circ in circles.items():
            if tag in tracker.last:
                circ.set_radius(max(tracker.last[tag][1], 0.01))
        if tracker.fixes:
            f = np.array(tracker.fixes)
            fix_dots.set_data(f[:, 0], f[:, 1])
        if fusion and tracker.uwb.track:
            tr = np.array(tracker.uwb.track)
            uwb_trail.set_data(tr[:, 0], tr[:, 1])
        lines = []
        if tracker.raw:
            if tracker.last_fix is not None:
                tr = np.array(tracker.track)
                trail.set_data(tr[:, 0], tr[:, 1])
                (x, y), rms = tracker.last_fix
                tag_dot.set_data([x], [y])
                lines.append(f"x {x:6.2f} m   y {y:6.2f} m   rms {rms:4.2f} m")
            else:
                lines.append("waiting for ranges from 3 anchors ...")
        elif tracker.ekf.x is not None:
            tr = np.array(tracker.track)
            trail.set_data(tr[:, 0], tr[:, 1])
            x, y = tracker.ekf.x[:2]
            tag_dot.set_data([x], [y])
            # 2-sigma position uncertainty ellipse.
            vals, vecs = np.linalg.eigh(tracker.ekf.P[:2, :2])
            vals = np.maximum(vals, 1e-9)
            ell.set_center((x, y))
            ell.width, ell.height = 4 * np.sqrt(vals)
            ell.angle = math.degrees(math.atan2(vecs[1, 1], vecs[0, 1]))
            speed = float(np.hypot(*tracker.ekf.x[2:4]))
            lines.append(f"x {x:6.2f} m   y {y:6.2f} m   v {speed:4.2f} m/s")
            if fusion:
                if tracker.uwb.ekf.x is not None:
                    ux, uy = tracker.uwb.ekf.x[:2]
                    lines.append(f"UWB-only x {ux:6.2f}  y {uy:6.2f}  (diff {math.hypot(x - ux, y - uy):4.2f} m)")
                bx, by = tracker.ekf.x[4:6]
                lines.append(f"accel bias (body) x {bx:+5.2f} y {by:+5.2f} m/s2")
        if fusion:
            if tracker.att.R is not None:
                r_, p_, y_ = tracker.att.euler_deg()
                al = tracker.a_lin
                lines.append(f"IMU roll {r_:+6.1f} pitch {p_:+6.1f} yaw {y_:+7.1f} deg")
                lines.append(f"a_lin {al[0]:+5.2f} {al[1]:+5.2f} {al[2]:+5.2f} m/s2  {'STILL' if tracker.stationary else 'moving'}")
                lines.append(f"imu {tracker.n_imu}  zupt {tracker.n_zupt} (skipped {tracker.n_zupt_skipped})  gyro bias z {tracker.gyro_bias[2]:+5.2f} dps")
            else:
                lines.append("no IMU lines (uwb_tag v3.3+, IMU on: i)")
            if tracker.n_dist_no_t:
                lines.append(f"DIST without t: {tracker.n_dist_no_t} (flash uwb_tag v3.4)")
        else:
            lines.append("waiting for ranges from 3 anchors ...")
        hz = tag_info.get("hz", {})
        for tag, a in anchors.items():
            rate = f"  {hz[tag]:4.1f} Hz" if tag in hz else ""
            if tag in tracker.last:
                lines.append(f"{a['name']:<16} r {tracker.last[tag][1]:5.2f} m{rate}")
            else:
                lines.append(f"{a['name']:<16} r   --{rate}")
        if "period" in tag_info:
            rnd = tag_info.get("round")
            rnd = f"{rnd:.1f} ms" if rnd is not None else "(measuring, 5 s)"
            lines.append(f"tag period {tag_info['period']} ms  round {rnd}  [f = change]")
        if tracker.raw:
            lines.append(f"fixes {tracker.n_used}")
        else:
            lines.append(f"ranges used {tracker.n_used}  rejected {tracker.n_rejected}  restarts {tracker.n_restarts}")
        text = "\n".join(lines)
        now = time.monotonic()
        if info_label is not None:
            # 5 Hz is enough to read and keeps Tk work off most frames.
            if text != last_info["text"] and now - last_info["t"] > 0.2:
                info_label.config(text=text)
                last_info["t"], last_info["text"] = now, text
            return artists
        info.set_text(text)
        return artists + [info]

    artists = [*circles.values(), fix_dots, uwb_trail, trail, tag_dot, ell]

    if snapshot:
        t_end = time.monotonic() + snapshot_after
        while time.monotonic() < t_end:
            frame(None)
            time.sleep(0.1)
        frame(None)
        fig.savefig(snapshot, dpi=110)
        print(f"saved {snapshot}")
        return
    # blit: redraw only the moving artists over a cached background (~9 ms instead
    # of ~160 ms for the whole maximized figure).
    # The timer waits `interval` after each frame is drawn, not between frame starts,
    # so leave room for the ~30 ms a maximized window takes to draw and blit.
    _anim = FuncAnimation(fig, frame, interval=max(1, int(1000 / fps) - 30), blit=info_label is not None,
                          cache_frame_data=False)
    try:  # maximize once shown: plt.show() deiconifies the Tk window back to normal size
        win = fig.canvas.manager.window
        win.after(300, lambda: win.state("zoomed"))
    except Exception:
        pass
    plt.show()


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="serial port of the initiator, e.g. COM6")
    src.add_argument("--replay", help="log file written with --log")
    src.add_argument("--simulate", action="store_true", help="synthetic tag, no hardware")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--raw", action="store_true", help="show the raw least-squares fix, no EKF")
    ap.add_argument("--imu", action="store_true", help="fuse the tag's IMU lines into the EKF (uwb_tag v3.4+)")
    ap.add_argument("--config", default=os.path.join(here, "anchors.json"))
    ap.add_argument("--log", help="append raw serial lines (with time) to this file")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed factor")
    ap.add_argument("--snapshot", help="no window: run for --seconds, save the plot to this PNG and exit")
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--fps", type=float, default=30.0, help="map redraw rate (default 30)")
    args = ap.parse_args()

    anchors, range_sigma, accel_sigma, map_size, iir_alpha, imu_cfg = load_config(args.config)
    if args.imu and args.raw:
        raise SystemExit("--imu and --raw do not go together")
    q = queue.Queue()
    ser = None
    tag_info = {}
    stop = threading.Event()
    if args.port:
        ser = open_serial(args.port, args.baud)
        target, targs = serial_source, (ser, q, anchors, args.log, stop, tag_info, iir_alpha)
    elif args.replay:
        target, targs = replay_source, (args.replay, q, args.speed, stop)
    else:
        target, targs = simulate_source, (anchors, range_sigma, q, stop)
    threading.Thread(target=target, args=targs, daemon=True).start()

    if args.imu:
        tracker = FusionTracker(anchors, range_sigma, accel_sigma, imu_cfg)
    else:
        tracker = Tracker(anchors, range_sigma, accel_sigma, raw=args.raw)
    try:
        run_plot(tracker, q, snapshot=args.snapshot, snapshot_after=args.seconds, map_size=map_size,
                 ser=ser, tag_info=tag_info, fps=args.fps)
    finally:
        stop.set()


if __name__ == "__main__":
    main()
