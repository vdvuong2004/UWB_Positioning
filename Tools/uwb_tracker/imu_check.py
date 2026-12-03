"""
IMU check of the tag (uwb_tag v3.3+), offline, before the IMU goes into the Kalman filter.
Follows the test steps of the course notes (ch. 10.1 and 15):

  1. sample timing: real dt of the IMU lines (jitter, gaps),
  2. every still segment (>= 2 s): accel magnitude (should be 1 g in any pose), roll/pitch,
     residual gyro bias, and the linear acceleration after attitude -> body to world ->
     gravity removal (should be ~0 in every pose),
  3. every move between two still segments: short dead reckoning. The velocity is
     integrated from the linear acceleration and its drift is removed assuming the tag
     stands still at both ends, then integrated again: compare the distance with a tape.

Record (opens the tag's USB port, sets DTR, writes the lines with PC time like uwb_tracker --log):
    python imu_check.py --port COM6 --seconds 120 still.txt
Analyse a log written by this script or by uwb_tracker.py --log:
    python imu_check.py still.txt

Pose test: lay the tag still for ~10 s on each of its 6 faces (move it between, the moves
are skipped). Move test: still 5 s, push it straight 1-2 m, still 5 s, repeat.
"""

import argparse
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from attitude_filter import GRAVITY as G, AttitudeFilter  # noqa: E402
from uwb_tracker import parse_event  # noqa: E402

WIN = 50  # 0.5 s window of the still detector
STILL_GYRO_DPS = 2.0
STILL_ACC_STD_G = 0.01
STILL_GRAV_G = 0.02  # window mean accel vs gravity expected from the attitude (catches steady pushes)
QUIET_N = 100  # quiet this long counts as still anyway (a tilt error would fail the gravity check)
# "Stopped" for the end of a push: looser than still, a hand resting on the tag after a
# push keeps the gyro at 5-30 dps for seconds while the velocity drift goes on.
STOP_WIN = 30
STOP_ACC_STD_G = 0.03
STOP_GYRO_DPS = 15.0
STOP_ACC_MPS2 = 0.3  # mean horizontal linear acceleration over the window (still braking above)
MIN_STILL_S = 2.0
EDGE_S = 0.3  # trimmed from both ends of a still segment
PASS_MPS2 = 0.05


def record(port, seconds, path):
    import serial

    ser = serial.Serial(port, 115200, timeout=0.2)
    ser.dtr = True
    t0 = time.monotonic()
    n_imu = 0
    buf = b""
    with open(path, "w", encoding="utf-8") as f:
        while time.monotonic() - t0 < seconds:
            buf += ser.read(512)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                f.write(f"{time.monotonic() - t0:.3f} {line}\n")
                if line.startswith("IMU ") and line[4:5].isdigit():
                    n_imu += 1
                    if n_imu % 500 == 0:
                        print(f"  {time.monotonic() - t0:5.0f} s  {n_imu} IMU lines")
    ser.close()
    print(f"saved {path}: {n_imu} IMU lines")
    if n_imu == 0:
        print("no IMU lines: is the IMU on (tag command i) and found at start?")


def load(path):
    t, a, w = [], [], []
    with open(path, encoding="utf-8") as f:
        for row in f:
            parts = row.strip().split(" ", 1)
            line = parts[1] if len(parts) == 2 and parts[0].replace(".", "", 1).isdigit() else row
            ev = parse_event(line, 0.0)
            if ev and ev[0] == "I":
                t.append(ev[2])
                a.append(ev[3])
                w.append(ev[4])
    if not t:
        raise SystemExit(f"{path}: no IMU lines")
    t = np.array(t)
    if np.any(np.diff(t) < -1.0):  # tag restarted during the log: keep the last run
        start = int(np.where(np.diff(t) < -1.0)[0][-1]) + 1
        print(f"tag restarted in the log, using the last {len(t) - start} samples")
        t, a, w = t[start:], a[start:], w[start:]
    return t - t[0], np.array(a), np.array(w), float(t[0])


def segments(mask):
    """(start, end) index pairs of the True runs, end exclusive."""
    out, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = i
        elif not m and start is not None:
            out.append((start, i))
            start = None
    if start is not None:
        out.append((start, len(mask)))
    return out


def analyse(path, yaw0_deg):
    """Prints the checks; returns the samples, still segments and moves for report_figures.py."""
    t, a, w, t0 = load(path)
    n = len(t)
    dt = np.diff(t)
    print(f"{path}: {n} IMU samples over {t[-1]:.1f} s")
    print(f"1. timing: dt mean {dt.mean() * 1000:.2f} ms, median {np.median(dt) * 1000:.1f}, "
          f"max {dt.max() * 1000:.0f} ms, gaps > 20 ms: {int(np.sum(dt > 0.02))} "
          f"({100 * np.sum(dt > 0.02) / len(dt):.1f}%)  -> use the measured dt, not 10 ms")

    # Attitude over the whole log (the gyro carries it through the moves) with the tracker's
    # filter (attitude_filter.AttitudeFilter). Still segments, causal: over the last 0.5 s the
    # gyro is small, the accel steady, and the accel matches the gravity of the attitude.
    still = np.zeros(n, dtype=bool)
    wn = np.linalg.norm(w, axis=1)
    att = AttitudeFilter()
    c, s = math.cos(math.radians(yaw0_deg)), math.sin(math.radians(yaw0_deg))
    rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])  # start frame -> map
    a_lin = np.zeros((n, 3))
    euler = np.zeros((n, 3))
    up_body = None  # world z in the body frame, from the previous sample
    quiet_run = 0
    for i in range(n):
        if i >= WIN:
            sl = slice(i - WIN + 1, i + 1)
            quiet = wn[sl].max() < STILL_GYRO_DPS and np.linalg.norm(a[sl].std(axis=0)) < STILL_ACC_STD_G
            quiet_run = quiet_run + 1 if quiet else 0
            grav = 0.0 if up_body is None else float(np.linalg.norm(a[sl].mean(axis=0) - up_body))
            still[i] = quiet and (quiet_run >= QUIET_N or grav < STILL_GRAV_G)
        out = att.update(1000.0 * t[i], a[i], w[i])
        up_body = out["R"][2]
        a_lin[i] = rz @ out["a_linear0"]
        euler[i] = np.degrees([out["roll"], out["pitch"], out["yaw0"]]) + [0.0, 0.0, yaw0_deg]
    # The detector is causal, so a still run starts WIN samples late: give it those back.
    for s0, s1 in segments(still):
        still[max(0, s0 - WIN):s0] = True

    segs = [s for s in segments(still) if t[s[1] - 1] - t[s[0]] >= MIN_STILL_S]
    print(f"2. still segments (>= {MIN_STILL_S:.0f} s): {len(segs)}")
    print("   #   t(s)   len  |a| err  roll  pitch   gyro bias dps (x y z)   a_lin mean m/s2 (x y z)   std   ok")
    worst = 0.0
    still_rows, move_rows = [], []
    for k, (s0, s1) in enumerate(segs):
        e = int(EDGE_S / 0.01)
        i0, i1 = s0 + e, max(s0 + e + 1, s1 - e)
        am = a[i0:i1].mean(axis=0)
        mag_err = (np.linalg.norm(am) - 1.0) * G
        roll = math.degrees(math.atan2(am[1], am[2]))
        pitch = math.degrees(math.atan2(-am[0], math.hypot(am[1], am[2])))
        gb = w[i0:i1].mean(axis=0)
        lm = a_lin[i0:i1].mean(axis=0)
        ls = np.linalg.norm(a_lin[i0:i1].std(axis=0))
        ok = np.linalg.norm(lm) < PASS_MPS2
        worst = max(worst, float(np.linalg.norm(lm)))
        still_rows.append(dict(t=t[s0] + t0, dur=t[s1 - 1] - t[s0], i0=i0, i1=i1, mag_err=mag_err,
                               gyro_bias=gb, a_lin=lm, a_std=a[i0:i1].std(axis=0), w_std=w[i0:i1].std(axis=0)))
        print(f"  {k + 1:2d} {t[s0]:6.1f} {t[s1 - 1] - t[s0]:5.1f}  {mag_err:+6.3f} {roll:+6.1f} {pitch:+6.1f}"
              f"   {gb[0]:+5.2f} {gb[1]:+5.2f} {gb[2]:+5.2f}         {lm[0]:+6.3f} {lm[1]:+6.3f} {lm[2]:+6.3f}"
              f"   {ls:5.3f}  {'OK' if ok else 'NO'}")
    if segs:
        print(f"   worst |a_lin| at rest {worst:.3f} m/s2 (pass < {PASS_MPS2}). |a| err is the 6-face calibration "
              f"(m/s2): it does not depend on the attitude filter.")
        if worst >= PASS_MPS2:
            print("   NOT OK: check the 6-face calibration (|a| err), axis signs and units before integrating.")

    # 3. Dead reckoning between still segments, zero velocity at both ends. The move ends
    # where the tag stopped (first loose-stop window after the peak speed), not where the
    # next still segment begins: in between, drift would be spread over the whole push.
    stopped = np.zeros(n, dtype=bool)
    for i in range(STOP_WIN, n):
        sl = slice(i - STOP_WIN + 1, i + 1)
        stopped[i] = np.linalg.norm(a[sl].std(axis=0)) < STOP_ACC_STD_G and wn[sl].max() < STOP_GYRO_DPS
    moves = [(segs[k][1] - int(EDGE_S / 0.01), segs[k + 1][0] + int(EDGE_S / 0.01)) for k in range(len(segs) - 1)]
    if moves:
        print("3. moves between still segments (dead reckoning, ends at the stop, velocity drift removed linearly):")
        print("   #   t(s)   len   dx(m)   dy(m)   dist(m)  dz(m)  yaw change  v drift m/s")
    for k, (m0, m1) in enumerate(moves):
        m0, m1 = max(m0, 0), min(m1, n)
        if m1 - m0 < 3:
            continue
        d = np.diff(t[m0:m1], prepend=t[m0])
        speed = np.linalg.norm(np.cumsum(a_lin[m0:m1, :2] * d[:, None], axis=0), axis=1)
        peak = m0 + int(np.argmax(speed))
        # Stopped window and the speed well down from its peak (a smooth push is quiet
        # around its peak speed too, where the acceleration crosses zero).
        slow = speed[peak - m0 + STOP_WIN:] < 0.3 * speed[peak - m0]
        ah = np.convolve(np.linalg.norm(a_lin[:, :2], axis=1), np.ones(STOP_WIN) / STOP_WIN)[:n]  # trailing mean
        after = np.where(stopped[peak + STOP_WIN:m1] & slow & (ah[peak + STOP_WIN:m1] < STOP_ACC_MPS2))[0]
        if after.size:
            m1 = peak + STOP_WIN + int(after[0]) - STOP_WIN + 1
        tt = t[m0:m1]
        d = np.diff(tt, prepend=tt[0])
        v = np.cumsum(a_lin[m0:m1] * d[:, None], axis=0)
        drift = v[-1]  # should be 0: the tag is still again
        v = v - np.outer((tt - tt[0]) / max(tt[-1] - tt[0], 1e-6), drift)
        p = np.cumsum(v * d[:, None], axis=0)
        dyaw = (euler[m1 - 1, 2] - euler[m0, 2] + 180) % 360 - 180
        move_rows.append(dict(t0=tt[0] + t0, t1=tt[-1] + t0, dur=tt[-1] - tt[0], dxy=p[-1, :2].copy(),
                              dist=math.hypot(*p[-1, :2]), v_drift=float(np.linalg.norm(drift[:2]))))
        print(f"  {k + 1:2d} {tt[0]:6.1f} {tt[-1] - tt[0]:5.1f}  {p[-1, 0]:+6.2f}  {p[-1, 1]:+6.2f}   {math.hypot(*p[-1, :2]):6.2f}"
              f"  {p[-1, 2]:+5.2f}   {dyaw:+7.1f} deg   {np.linalg.norm(drift[:2]):5.2f}")
    if moves:
        print("   dx/dy are in the start frame of the tag (yaw0 = 0: x = the tag's x axis at the start).")
    return dict(t=t + t0, a=a, w=w, a_lin=a_lin, still=still, stills=still_rows, moves=move_rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", help="log to analyse (uwb_tracker --log or this script's --log)")
    ap.add_argument("--port", help="record from this port first, e.g. COM6")
    ap.add_argument("--seconds", type=float, default=120.0)
    ap.add_argument("--yaw0", type=float, default=0.0, help="yaw at the start, deg (default 0)")
    args = ap.parse_args()
    path = args.log
    if args.port:
        path = path or time.strftime("imu_%Y%m%d_%H%M%S.txt")
        print(f"recording {args.seconds:.0f} s from {args.port} into {path} ...")
        record(args.port, args.seconds, path)
    if not path:
        ap.error("give a log file or --port")
    analyse(path, args.yaw0)


if __name__ == "__main__":
    main()
