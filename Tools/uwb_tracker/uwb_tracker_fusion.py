"""
UWB + IMU Sensor Fusion Tracker (Live 2D Map / Replay / Simulation).

Drop-in replacement & upgrade for Tools/uwb_tracker/uwb_tracker.py:
  - Parses BOTH `DIST <id> <d_filt> m raw <d_raw>` (40 Hz) AND
    `IMU <t_ms> <ax> <ay> <az> <gx> <gy> <gz>` (100 Hz) from uwb_tag v3.3+
  - Runs 3D Quaternion Attitude Filter -> Gravity Removal -> 8-state UWB+IMU EKF
  - Handles NLOS obstacle blockage via Asymmetric Dynamic-R (no false resets!)
  - Falls back automatically to Robust UWB-only CV mode if IMU is absent
  - Displays estimated heading arrow, velocity, attitude, ZUPT status, and 2-sigma ellipse

Usage:
    python uwb_tracker_fusion.py --port COM6
    python uwb_tracker_fusion.py --port COM6 --log run_imu.txt
    python uwb_tracker_fusion.py --replay run_imu.txt
    python uwb_tracker_fusion.py --simulate
"""

import argparse
import json
import math
import os
import queue
import re
import threading
import time

import numpy as np

from attitude_filter import GRAVITY, euler_to_quat, quat_to_rotmat
from uwb_imu_ekf import FusionTracker, wrap_angle

DIST_RE = re.compile(r"DIST\s+(\S+)\s+(-?\d+(?:\.\d+)?)\s*m(?:\s+raw\s+(-?\d+(?:\.\d+)?))?")
IMU_RE = re.compile(
    r"IMU\s+(\d+)\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s+"
    r"(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)"
)
ANCHORS_RE = re.compile(r"anchors:(.*)")
PERIOD_RE = re.compile(r"round period (\d+) ms")
RATE_RE = re.compile(r"RATE period (\d+) ms\s+round ([\d.]+) ms")
SPREAD_RE = re.compile(r"SPREAD (\S+) n \d+\s+([\d.]+) Hz")
IMU_RATE_RE = re.compile(r"IMU RATE\s+([\d.]+)\s+Hz")


def load_config(path):
    with open(path, encoding="utf-8") as f:
        cfg = json.load(f)
    anchors = {}
    for tag, a in cfg["anchors"].items():
        anchors[tag] = {
            "name": a.get("name", tag),
            "pos": np.array([float(a["x"]), float(a["y"])], dtype=float),
            "bias": float(a.get("bias_m", 0.0)),
            "scale": float(a.get("scale", 1.0)),
        }
    map_size = cfg.get("map_size_m")
    return {
        "anchors": anchors,
        "map_size": float(map_size) if map_size else None,
        "use_raw_range": bool(cfg.get("use_raw_range", True)),
        "iir_alpha": float(cfg.get("iir_alpha", 1.0)),
        "range_sigma": float(cfg.get("range_sigma_m", 0.12)),
        "accel_sigma": float(cfg.get("accel_sigma_mps2", 0.35)),
        "accel_sigma_no_imu": float(cfg.get("accel_sigma_no_imu_mps2", 0.80)),
        "gyro_z_sigma": float(cfg.get("gyro_z_sigma_radps", 0.025)),
        "gyro_bias_rw": float(cfg.get("gyro_bias_rw_radps", 0.0008)),
        "accel_bias_rw": float(cfg.get("accel_bias_rw_mps2", 0.004)),
        "initial_yaw_deg": cfg.get("initial_yaw_deg", None),
        "auto_align_yaw": bool(cfg.get("auto_align_yaw", True)),
    }


def open_serial(port, baud):
    import serial

    try:
        ser = serial.Serial(port, baud, timeout=0.2)
    except serial.SerialException as e:
        raise SystemExit(
            f"Cannot open {port}: {e}\n(Close the Arduino Serial Monitor or other serial program)"
        )
    ser.dtr = True
    return ser


def send_compensation(ser, anchors, iir_alpha):
    """Send per-anchor compensation and IIR coefficient to uwb_tag v3.0+."""
    for tag, a in anchors.items():
        if tag.isdigit():
            ser.write(f"C{tag} {a['scale']:.4f} {a['bias']:.3f}\n".encode())
            time.sleep(0.02)
    ser.write(f"L{iir_alpha:.3f}\n".encode())


def serial_source(ser, out, anchors, log_path, stop, tag_info, iir_alpha):
    log = open(log_path, "a", encoding="utf-8", buffering=1) if log_path else None
    t0 = time.monotonic()
    asked = set()
    buf = b""
    try:
        while not stop.is_set():
            buf += ser.read(512)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                t = time.monotonic() - t0
                if log:
                    log.write(f"{t:.3f} {line}\n")

                m = IMU_RE.search(line)
                if m:
                    t_ms = float(m.group(1))
                    ax, ay, az = float(m.group(2)), float(m.group(3)), float(m.group(4))
                    gx, gy, gz = float(m.group(5)), float(m.group(6)), float(m.group(7))
                    out.put(("imu", t, t_ms, (ax, ay, az), (gx, gy, gz)))
                    continue

                m = DIST_RE.search(line)
                if m:
                    d_filt = float(m.group(2))
                    d_raw = float(m.group(3)) if m.group(3) is not None else None
                    out.put(("range", t, m.group(1), d_filt, d_raw))
                    continue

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

                m = IMU_RATE_RE.search(line)
                if m:
                    tag_info["imu_hz"] = float(m.group(1))
                    continue

                m = ANCHORS_RE.search(line)
                if m:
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

            m_imu = IMU_RE.search(parts[1])
            if m_imu:
                item = (
                    "imu", t, float(m_imu.group(1)),
                    (float(m_imu.group(2)), float(m_imu.group(3)), float(m_imu.group(4))),
                    (float(m_imu.group(5)), float(m_imu.group(6)), float(m_imu.group(7))),
                )
            else:
                m_dist = DIST_RE.search(parts[1])
                if not m_dist:
                    continue
                d_filt = float(m_dist.group(2))
                d_raw = float(m_dist.group(3)) if m_dist.group(3) is not None else None
                item = ("range", t, m_dist.group(1), d_filt, d_raw)

            wait = t / speed - (time.monotonic() - t_start)
            if wait > 0:
                time.sleep(wait)
            out.put(item)


def simulate_source(anchors, sigma, out, stop):
    """
    Synthetic tag walking a figure-eight at 100 Hz IMU + 40 Hz UWB,
    including tilt wobble, arbitrary initial heading, gyro bias, and NLOS obstacle bursts.
    """
    rng = np.random.default_rng(7)
    pts = np.array([a["pos"] for a in anchors.values()])
    centre = pts.mean(axis=0)
    span = max(np.ptp(pts[:, 0]), np.ptp(pts[:, 1]), 1.0) * 0.30
    anchor_keys = list(anchors.keys())

    dt_imu = 0.01  # 100 Hz
    omega_path = 2.0 * math.pi / 18.0
    yaw_offset = math.radians(110.0)  # Arbitrary starting heading
    gyro_bias_dps = np.array([0.15, -0.10, 0.75])
    acc_bias_g = np.array([0.012, -0.008, 0.005])

    def state_at(t_sec):
        if t_sec < 1.0:
            tau, dtau, ddtau = 0.0, 0.0, 0.0
        elif t_sec < 2.2:
            tau = (t_sec - 1.0) ** 2 / (2.0 * 1.2)
            dtau = (t_sec - 1.0) / 1.2
            ddtau = 1.0 / 1.2
        else:
            tau = 0.6 + (t_sec - 2.2)
            dtau = 1.0
            ddtau = 0.0

        w = omega_path * tau
        dw = omega_path * dtau
        ddw = omega_path * ddtau

        lx = span * math.sin(w)
        ly = 0.5 * span * math.sin(2.0 * w)
        dlx = span * math.cos(w)
        dly = span * math.cos(2.0 * w)
        ddlx = -span * math.sin(w)
        ddly = -2.0 * span * math.sin(2.0 * w)

        p = np.array([centre[0] + lx, centre[1] + ly])
        v = np.array([dlx * dw, dly * dw])
        a = np.array([ddlx * (dw ** 2) + dlx * ddw, ddly * (dw ** 2) + dly * ddw])
        yaw = yaw_offset + 0.6 * math.sin(0.5 * w)
        yaw_rate = 0.6 * 0.5 * math.cos(0.5 * w) * dw
        roll = 0.08 * math.sin(1.7 * t_sec)
        pitch = 0.06 * math.cos(1.3 * t_sec)
        return p, v, a, roll, pitch, yaw, yaw_rate

    t = 0.0
    t_wall_0 = time.monotonic()
    step = 0
    q_prev = None
    from attitude_filter import quat_mul
    while not stop.is_set():
        p, _, a_w, roll, pitch, yaw, yaw_rate = state_at(t)
        q_bw = euler_to_quat(roll, pitch, yaw)
        R_bw = quat_to_rotmat(q_bw)

        # Specific force in body frame: R^T * ([ax, ay, 0] + [0, 0, g])
        a_spec_w = np.array([a_w[0], a_w[1], GRAVITY])
        a_body_g = (R_bw.T @ a_spec_w) / GRAVITY + acc_bias_g + rng.normal(0.0, 0.008, 3)

        if q_prev is None:
            w_body = np.zeros(3)
        else:
            q_conj = np.array([q_prev[0], -q_prev[1], -q_prev[2], -q_prev[3]])
            dq = quat_mul(q_conj, q_bw)
            if dq[0] < 0:
                dq = -dq
            v_norm = float(np.linalg.norm(dq[1:]))
            if v_norm > 1e-12:
                ang = 2.0 * math.atan2(v_norm, dq[0])
                w_body = (ang / dt_imu) * (dq[1:] / v_norm)
            else:
                w_body = np.zeros(3)
        q_prev = q_bw
        g_body_dps = np.rad2deg(w_body) + gyro_bias_dps + rng.normal(0.0, 0.2, 3)

        out.put(("imu", t, t * 1000.0, tuple(a_body_g), tuple(g_body_dps)))

        # Emit UWB ranges every 25 ms (~40 Hz -> roughly every 2-3 IMU ticks)
        if step % 3 == 0:
            for tag in anchor_keys:
                a = anchors[tag]
                r_true = float(np.linalg.norm(p - a["pos"]))
                r_meas = (r_true + a["bias"]) / a["scale"] + rng.normal(0.0, sigma)
                # Inject realistic sustained NLOS obstacle burst on anchor 3 (t in [5s, 7s])
                if tag == anchor_keys[-1] and 5.0 <= t <= 7.0:
                    r_meas += 0.95 + rng.uniform(0.0, 0.35)
                elif rng.random() < 0.015:
                    r_meas += rng.uniform(0.5, 1.2)
                out.put(("range", t, tag, max(r_meas, 0.05), max(r_meas, 0.05)))

        step += 1
        t += dt_imu
        target_wall = t_wall_0 + t
        wait = target_wall - time.monotonic()
        if wait > 0:
            time.sleep(wait)


def run_plot(tracker, q, snapshot=None, snapshot_after=15.0, map_size=None, ser=None, tag_info=None, fps=30):
    import matplotlib
    if snapshot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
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
    if map_size:
        cx, cy = (pts.min(axis=0) + pts.max(axis=0)) / 2
        ax.set_xlim(cx - map_size / 2, cx + map_size / 2)
        ax.set_ylim(cy - map_size / 2, cy + map_size / 2)
    else:
        ax.set_xlim(pts[:, 0].min() - margin, pts[:, 0].max() + margin)
        ax.set_ylim(pts[:, 1].min() - margin, pts[:, 1].max() + margin)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("UWB + IMU Sensor Fusion EKF (Adaptive NLOS + ZUPT)")

    colors = ["tab:blue", "tab:green", "tab:purple", "tab:orange", "tab:brown"]
    circles = {}
    for i, (tag, a) in enumerate(anchors.items()):
        c = colors[i % len(colors)]
        ax.plot(*a["pos"], marker="^", markersize=12, color=c, linestyle="none")
        ax.annotate(a["name"], a["pos"], textcoords="offset points", xytext=(8, 8), color=c)
        light = [0.65 + 0.35 * v for v in matplotlib.colors.to_rgb(c)]
        circ = Circle(a["pos"], 0.01, fill=False, edgecolor=light, linewidth=0.8)
        ax.add_patch(circ)
        circles[tag] = circ

    fix_dots, = ax.plot([], [], ".", color="0.65", markersize=4, label="least-squares fix (raw)")
    trail, = ax.plot([], [], "-", color="#e8807f", linewidth=1.8, label="Fusion EKF track")
    tag_dot, = ax.plot([], [], "o", color="tab:red", markersize=11, label="tag (EKF)")
    heading_line, = ax.plot([], [], "-", color="darkred", linewidth=2.5, label="heading (IMU)")
    ell = Ellipse((0, 0), 0, 0, fill=False, color="tab:red", alpha=0.6)
    ax.add_patch(ell)

    info_label = None
    if not snapshot:
        try:
            import tkinter as tk
            info_label = tk.Label(
                fig.canvas.get_tk_widget(), text="", font=("Consolas", 9),
                justify="left", anchor="nw", bg="white", relief="solid",
                borderwidth=1, padx=6, pady=4
            )
            info_label.place(x=70, y=45)
        except Exception:
            info_label = None

    info = ax.text(
        0.01, 0.99, "", transform=ax.transAxes, va="top", family="monospace", fontsize=9,
        bbox=dict(boxstyle="round", fc="white", alpha=0.85), visible=info_label is None
    )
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
                msg = q.get_nowait()
            except queue.Empty:
                return n
            if msg[0] == "imu":
                _, t, t_ms, a_g, g_dps = msg
                tracker.add_imu(t, t_ms, a_g, g_dps)
            elif msg[0] == "range":
                _, t, tag, d_filt, d_raw = msg
                tracker.add_range(t, tag, d_filt, d_raw)
            n += 1

    def frame(_):
        drain()
        for tag, circ in circles.items():
            if tag in tracker.last:
                circ.set_radius(max(tracker.last[tag][1], 0.01))
        if tracker.fixes:
            f = np.array(tracker.fixes)
            fix_dots.set_data(f[:, 0], f[:, 1])

        lines = []
        if tracker.raw_only:
            if tracker.last_fix is not None:
                tr = np.array(tracker.track)
                trail.set_data(tr[:, 0], tr[:, 1])
                (x, y), rms = tracker.last_fix
                tag_dot.set_data([x], [y])
                lines.append(f"x {x:6.2f} m   y {y:6.2f} m   rms {rms:4.2f} m")
            else:
                lines.append("waiting for ranges from 3 anchors ...")
        elif tracker.ekf.is_initialized():
            tr = np.array(tracker.track)
            trail.set_data(tr[:, 0], tr[:, 1])
            x, y = tracker.ekf.x[0], tracker.ekf.x[1]
            tag_dot.set_data([x], [y])

            if tracker.ekf.using_imu:
                yaw = tracker.ekf.get_yaw()
                hx = x + 0.45 * math.cos(yaw)
                hy = y + 0.45 * math.sin(yaw)
                heading_line.set_data([x, hx], [y, hy])
            else:
                heading_line.set_data([], [])

            vals, vecs = np.linalg.eigh(tracker.ekf.P[:2, :2])
            vals = np.maximum(vals, 1e-9)
            ell.set_center((x, y))
            ell.width, ell.height = 4 * np.sqrt(vals)
            ell.angle = math.degrees(math.atan2(vecs[1, 1], vecs[0, 1]))
            speed = float(np.hypot(tracker.ekf.x[2], tracker.ekf.x[3]))
            mode_str = "UWB+IMU" if tracker.ekf.using_imu else "UWB-ONLY"
            zupt_str = "STILL (ZUPT)" if tracker.ekf.is_stationary else "MOVING"
            lines.append(f"mode: {mode_str} | {zupt_str}")
            lines.append(f"x {x:6.2f} m   y {y:6.2f} m   v {speed:4.2f} m/s")
            if tracker.ekf.using_imu:
                r_deg = math.degrees(tracker.ekf.roll)
                p_deg = math.degrees(tracker.ekf.pitch)
                y_deg = math.degrees(tracker.ekf.get_yaw())
                align_str = "aligned" if tracker.ekf.yaw_aligned else "aligning..."
                lines.append(f"att R {r_deg:+5.1f} P {p_deg:+5.1f} Y {y_deg:+6.1f} ({align_str})")
        else:
            lines.append("waiting for ranges from 3 anchors ...")

        hz = tag_info.get("hz", {})
        for tag, a in anchors.items():
            rate = f"  {hz[tag]:4.1f} Hz" if tag in hz else ""
            if tag in tracker.last:
                lines.append(f"{a['name']:<16} r {tracker.last[tag][1]:5.2f} m{rate}")
            else:
                lines.append(f"{a['name']:<16} r   --{rate}")

        if "imu_hz" in tag_info:
            lines.append(f"imu {tag_info['imu_hz']:.1f} Hz  pkts {tracker.n_imu}")
        elif tracker.n_imu > 0:
            lines.append(f"imu pkts {tracker.n_imu}")

        lines.append(f"ranges used {tracker.n_used}  rejected {tracker.n_rejected}  restarts {tracker.n_restarts}")
        text = "\n".join(lines)
        now = time.monotonic()
        if info_label is not None:
            if text != last_info["text"] and now - last_info["t"] > 0.15:
                info_label.config(text=text)
                last_info["t"], last_info["text"] = now, text
            return artists
        info.set_text(text)
        return artists + [info]

    artists = [*circles.values(), fix_dots, trail, tag_dot, heading_line, ell]

    if snapshot:
        t_end = time.monotonic() + snapshot_after
        while time.monotonic() < t_end:
            frame(None)
            time.sleep(0.05)
        frame(None)
        fig.savefig(snapshot, dpi=120)
        print(f"saved {snapshot}")
        return

    _anim = FuncAnimation(
        fig, frame, interval=max(1, int(1000 / fps) - 25),
        blit=info_label is not None, cache_frame_data=False
    )
    try:
        win = fig.canvas.manager.window
        win.after(300, lambda: win.state("zoomed"))
    except Exception:
        pass
    plt.show()


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="serial port of tag, e.g. COM6")
    src.add_argument("--replay", help="replay saved log file")
    src.add_argument("--simulate", action="store_true", help="simulate 100Hz IMU + 40Hz UWB + NLOS")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--raw", action="store_true", help="show raw least-squares only (no EKF)")
    ap.add_argument("--config", default=os.path.join(here, "anchors.json"))
    ap.add_argument("--log", help="log raw serial lines to file")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed multiplier")
    ap.add_argument("--snapshot", help="headless mode: save PNG after --seconds")
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--fps", type=float, default=30.0)
    args = ap.parse_args()

    cfg = load_config(args.config)
    q = queue.Queue()
    ser = None
    tag_info = {}
    stop = threading.Event()

    if args.port:
        ser = open_serial(args.port, args.baud)
        target, targs = serial_source, (ser, q, cfg["anchors"], args.log, stop, tag_info, cfg["iir_alpha"])
    elif args.replay:
        target, targs = replay_source, (args.replay, q, args.speed, stop)
    else:
        target, targs = simulate_source, (cfg["anchors"], cfg["range_sigma"], q, stop)

    threading.Thread(target=target, args=targs, daemon=True).start()

    tracker = FusionTracker(
        anchors=cfg["anchors"],
        range_sigma=cfg["range_sigma"],
        accel_sigma=cfg["accel_sigma"],
        accel_sigma_no_imu=cfg["accel_sigma_no_imu"],
        gyro_z_sigma=cfg["gyro_z_sigma"],
        gyro_bias_rw=cfg["gyro_bias_rw"],
        accel_bias_rw=cfg["accel_bias_rw"],
        initial_yaw_deg=cfg["initial_yaw_deg"],
        auto_align_yaw=cfg["auto_align_yaw"],
        use_raw_range=cfg["use_raw_range"],
        raw_only=args.raw,
    )

    try:
        run_plot(
            tracker, q, snapshot=args.snapshot, snapshot_after=args.seconds,
            map_size=cfg["map_size"], ser=ser, tag_info=tag_info, fps=args.fps
        )
    finally:
        stop.set()


if __name__ == "__main__":
    main()
