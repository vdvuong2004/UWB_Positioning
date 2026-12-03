"""
UWB tag tracker: ranges + IMU from the tag (board B) -> UWB + IMU EKF -> live 2D map.

The tag (uwb_tag in the Dw3000 library examples) prints
    DIST 1 1.29 m raw 1.33 t 81234        one range: tag-filtered, raw, tag millis() (v3.4+)
    IMU 81240 ax ay az gx gy gz           100 Hz, g and deg/s (v3.3+)
This script reads those lines from its USB serial port (or a log, or a simulation) and runs:
    IMU -> attitude (quaternion complementary filter, attitude_filter.py) -> gravity removal
        -> 8-state EKF [x, y, vx, vy, d_yaw, b_ax, b_ay, b_gz] (uwb_imu_ekf.py),
    updated by every raw range (compensated here: scale * raw - bias_m), with NLOS-aware
    weighting, zero-velocity updates while the tag stands still and automatic heading alignment.
Without IMU lines it falls back to a constant-velocity UWB-only EKF.

Usage:
    python uwb_tracker.py --port COM6                 live, from board B
    python uwb_tracker.py --port COM6 --log run.txt   live, and save the raw lines
    python uwb_tracker.py --replay run.txt            play a saved run back
    python uwb_tracker.py --simulate                  synthetic tag, no hardware
    add --raw to show the unfiltered least-squares fix instead of the EKF

Live: press f in the map window to step the tag's round period (25/100/50/20/10/0 ms).

Anchor positions, per-anchor range compensation (scale, bias_m), the tag's IIR
coefficient (iir_alpha) and filter settings: anchors.json.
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

from attitude_filter import GRAVITY, euler_to_quat, quat_mul, quat_to_rotmat
from uwb_imu_ekf import FusionTracker, least_squares_fix  # noqa: F401 (least_squares_fix: calibrate.py)

G = GRAVITY
# Group 3 present: group 2 is compensated and filtered by the tag (uwb_tag v3.0+), group 3 is
# the raw range. Group 4: tag millis() of the range (uwb_tag v3.4+), the clock of the IMU lines.
DIST_RE = re.compile(r"DIST\s+(\S+)\s+(-?\d+(?:\.\d+)?)\s*m(?:\s+raw\s+(-?\d+(?:\.\d+)?))?(?:\s+t\s+(\d+))?")
# IMU <t_ms> ax ay az (g) gx gy gz (deg/s), uwb_tag v3.3+.
IMU_RE = re.compile(r"\bIMU\s+(\d+)((?:\s+-?\d+(?:\.\d+)?){6})\s*$")
ANCHORS_RE = re.compile(r"anchors:(.*)")
PERIOD_RE = re.compile(r"round period (\d+) ms")
RATE_RE = re.compile(r"RATE period (\d+) ms\s+round ([\d.]+) ms")
SPREAD_RE = re.compile(r"SPREAD (\S+) n \d+\s+([\d.]+) Hz")
IMU_RATE_RE = re.compile(r"IMU RATE\s+([\d.]+)\s+Hz")

# Filter settings unless anchors.json overrides them. Tuned on walk_los.txt (2026-12-01):
# gyro_z_sigma 0.002 instead of 0.015 cut the yaw drift, a 5 s outage 165 -> 67 cm.
DEFAULTS = {
    "range_sigma_m": 0.12,
    "accel_sigma_mps2": 0.45,
    "accel_sigma_no_imu_mps2": 0.80,
    "gyro_z_sigma_radps": 0.002,
    "gyro_bias_rw_radps": 0.0005,
    "accel_bias_rw_mps2": 0.0015,
    "initial_yaw_deg": None,
    "auto_align_yaw": True,
    "use_raw_range": True,
    "iir_alpha": 0.1,
    "map_size_m": None,
    "room_m": None,  # {"x": [x0, x1], "y": [y0, y1]}: walls drawn, the view fits the room
}


def load_config(path):
    """anchors.json -> {"anchors": {id: {name, pos, bias, scale}}, plus every key of DEFAULTS}."""
    with open(path, encoding="utf-8") as f:
        raw = json.load(f)
    cfg = dict(DEFAULTS)
    cfg.update({k: v for k, v in raw.items() if k in DEFAULTS})
    cfg["anchors"] = {
        tag: {
            "name": a.get("name", tag),
            "pos": np.array([float(a["x"]), float(a["y"])]),
            "bias": float(a.get("bias_m", 0.0)),
            "scale": float(a.get("scale", 1.0)),
        }
        for tag, a in raw["anchors"].items()
    }
    return cfg


def make_tracker(cfg, raw_only=False):
    return FusionTracker(
        anchors=cfg["anchors"],
        range_sigma=float(cfg["range_sigma_m"]),
        accel_sigma=float(cfg["accel_sigma_mps2"]),
        accel_sigma_no_imu=float(cfg["accel_sigma_no_imu_mps2"]),
        gyro_z_sigma=float(cfg["gyro_z_sigma_radps"]),
        gyro_bias_rw=float(cfg["gyro_bias_rw_radps"]),
        accel_bias_rw=float(cfg["accel_bias_rw_mps2"]),
        initial_yaw_deg=cfg["initial_yaw_deg"],
        auto_align_yaw=bool(cfg["auto_align_yaw"]),
        use_raw_range=bool(cfg["use_raw_range"]),
        raw_only=raw_only,
    )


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
            buf += ser.read(512)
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
                # Rate reports of the tag, shown on the map.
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


def simulate_source(anchors, sigma, out, stop):
    """Synthetic tag on a figure-eight: IMU at 100 Hz, every anchor each 30 ms, tilt wobble,
    unknown start heading, gyro and accel bias, and an NLOS burst on the last anchor at 5-7 s."""
    rng = np.random.default_rng(7)
    pts = np.array([a["pos"] for a in anchors.values()])
    centre = pts.mean(axis=0)
    span = max(np.ptp(pts[:, 0]), np.ptp(pts[:, 1]), 1.0) * 0.30
    anchor_keys = list(anchors.keys())

    dt_imu = 0.01
    omega_path = 2.0 * math.pi / 18.0
    yaw_offset = math.radians(110.0)
    gyro_bias_dps = np.array([0.15, -0.10, 0.75])
    acc_bias_g = np.array([0.012, -0.008, 0.005])

    def state_at(t_sec):
        # Still for 1 s, speeds up over 1.2 s, then a constant path rate.
        if t_sec < 1.0:
            tau, dtau, ddtau = 0.0, 0.0, 0.0
        elif t_sec < 2.2:
            tau = (t_sec - 1.0) ** 2 / (2.0 * 1.2)
            dtau = (t_sec - 1.0) / 1.2
            ddtau = 1.0 / 1.2
        else:
            tau, dtau, ddtau = 0.6 + (t_sec - 2.2), 1.0, 0.0
        w, dw, ddw = omega_path * tau, omega_path * dtau, omega_path * ddtau
        lx, ly = span * math.sin(w), 0.5 * span * math.sin(2.0 * w)
        dlx, dly = span * math.cos(w), span * math.cos(2.0 * w)
        ddlx, ddly = -span * math.sin(w), -2.0 * span * math.sin(2.0 * w)
        p = np.array([centre[0] + lx, centre[1] + ly])
        a = np.array([ddlx * dw ** 2 + dlx * ddw, ddly * dw ** 2 + dly * ddw])
        yaw = yaw_offset + 0.6 * math.sin(0.5 * w)
        roll = 0.08 * math.sin(1.7 * t_sec)
        pitch = 0.06 * math.cos(1.3 * t_sec)
        return p, a, roll, pitch, yaw

    t = 0.0
    t_wall_0 = time.monotonic()
    step = 0
    q_prev = None
    while not stop.is_set():
        p, a_w, roll, pitch, yaw = state_at(t)
        q_bw = euler_to_quat(roll, pitch, yaw)
        R_bw = quat_to_rotmat(q_bw)
        # Specific force in the body frame: R^T ([ax, ay, 0] + [0, 0, g]).
        a_body_g = (R_bw.T @ np.array([a_w[0], a_w[1], G])) / G + acc_bias_g + rng.normal(0.0, 0.008, 3)
        w_body = np.zeros(3)
        if q_prev is not None:
            dq = quat_mul(np.array([q_prev[0], -q_prev[1], -q_prev[2], -q_prev[3]]), q_bw)
            if dq[0] < 0:
                dq = -dq
            v_norm = float(np.linalg.norm(dq[1:]))
            if v_norm > 1e-12:
                w_body = (2.0 * math.atan2(v_norm, dq[0]) / dt_imu) * (dq[1:] / v_norm)
        q_prev = q_bw
        g_body_dps = np.rad2deg(w_body) + gyro_bias_dps + rng.normal(0.0, 0.2, 3)
        out.put(("I", t, t, list(a_body_g), list(g_body_dps)))

        if step % 3 == 0:
            for tag in anchor_keys:
                a = anchors[tag]
                r_true = float(np.linalg.norm(p - a["pos"]))
                r_meas = (r_true + a["bias"]) / a["scale"] + rng.normal(0.0, sigma)  # raw, uncompensated
                if tag == anchor_keys[-1] and 5.0 <= t <= 7.0:
                    r_meas += 0.95 + rng.uniform(0.0, 0.35)
                elif rng.random() < 0.015:
                    r_meas += rng.uniform(0.5, 1.2)
                r_meas = max(r_meas, 0.05)
                out.put(("D", t, tag, r_meas, r_meas, t))

        step += 1
        t += dt_imu
        wait = t_wall_0 + t - time.monotonic()
        if wait > 0:
            time.sleep(wait)


# ---------------------------------------------------------------------------
# Plot
# ---------------------------------------------------------------------------

def run_plot(tracker, q, snapshot=None, snapshot_after=15.0, map_size=None, ser=None, tag_info=None, fps=30,
             room=None):
    import matplotlib
    if snapshot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    # 'f' is matplotlib's fullscreen key; here it steps the tag's round period.
    plt.rcParams["keymap.fullscreen"] = [k for k in plt.rcParams["keymap.fullscreen"] if k != "f"]
    tag_info = tag_info if tag_info is not None else {}
    from matplotlib.animation import FuncAnimation
    from matplotlib.patches import Circle, Ellipse, Rectangle

    anchors = tracker.anchors
    pts = np.array([a["pos"] for a in anchors.values()])
    margin = 1.0
    fig, ax = plt.subplots(figsize=(13, 10))
    # The map on the left, the info box on the right (it covered the map before).
    INFO_X = 0.66
    fig.subplots_adjust(left=0.05, right=INFO_X - 0.02, bottom=0.06, top=0.95)
    ax.set_aspect("equal")
    if room:  # the whole room, walls drawn
        (x0, x1), (y0, y1) = sorted(room["x"]), sorted(room["y"])
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, edgecolor="0.3", linewidth=2.0))
        ax.set_xlim(x0 - 0.3, x1 + 0.3)
        ax.set_ylim(y0 - 0.3, y1 + 0.3)
    elif map_size:  # fixed square view centred on the anchors
        cx, cy = (pts.min(axis=0) + pts.max(axis=0)) / 2
        ax.set_xlim(cx - map_size / 2, cx + map_size / 2)
        ax.set_ylim(cy - map_size / 2, cy + map_size / 2)
    else:
        ax.set_xlim(pts[:, 0].min() - margin, pts[:, 0].max() + margin)
        ax.set_ylim(pts[:, 1].min() - margin, pts[:, 1].max() + margin)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("UWB tag: raw least-squares position (no filter)" if tracker.raw_only
                 else "UWB tag: UWB + IMU EKF (NLOS weighting + ZUPT)")

    colors = ["tab:blue", "tab:green", "tab:purple", "tab:orange", "tab:brown"]
    circles = {}
    for i, (tag, a) in enumerate(anchors.items()):
        c = colors[i % len(colors)]
        ax.plot(*a["pos"], marker="^", markersize=12, color=c, linestyle="none")
        # Label toward the middle of the anchors: anchors sit on the walls, so outward
        # labels run past the room or over the title.
        v = pts.mean(axis=0) - a["pos"]
        sx = 0 if abs(v[0]) < 0.3 else int(np.sign(v[0]))
        sy = 0 if abs(v[1]) < 0.3 else int(np.sign(v[1]))
        ax.annotate(a["name"], a["pos"], textcoords="offset points", xytext=(10 * sx, 12 * sy if sy else 12),
                    color=c, ha={-1: "right", 0: "center", 1: "left"}[sx],
                    va={-1: "top", 0: "bottom", 1: "bottom"}[sy])
        # Solid, opaque, light colour: dashes and alpha make it slower to blit.
        light = [0.65 + 0.35 * v for v in matplotlib.colors.to_rgb(c)]
        circ = Circle(a["pos"], 0.01, fill=False, edgecolor=light, linewidth=0.8)
        ax.add_patch(circ)
        circles[tag] = circ

    fix_dots, = ax.plot([], [], ".", color="0.65", markersize=4, label="least-squares fix (raw)")
    # No alpha on the trail: a translucent 400-point line is the slowest artist to blit.
    trail, = ax.plot([], [], "-", color="#e8807f", linewidth=1.8,
                     label="raw track" if tracker.raw_only else "EKF track")
    tag_dot, = ax.plot([], [], "o", color="tab:red", markersize=11,
                       label="tag (raw)" if tracker.raw_only else "tag (EKF)")
    heading_line, = ax.plot([], [], "-", color="darkred", linewidth=2.5, label="heading (IMU)")
    ell = Ellipse((0, 0), 0, 0, fill=False, color="tab:red", alpha=0.6)
    ax.add_patch(ell)

    # Info box: a Tk label over the map when there is a window. A matplotlib text box
    # costs ~70 ms per draw (8x all the other artists), which capped the map at ~6 fps.
    info_label = None
    if not snapshot:
        try:
            import tkinter as tk
            info_label = tk.Label(fig.canvas.get_tk_widget(), text="", font=("Consolas", 10), justify="left",
                                  anchor="nw", bg="white", relief="solid", borderwidth=1, padx=8, pady=6)
            info_label.place(relx=INFO_X, rely=0.05)
        except Exception:
            info_label = None
    info = fig.text(INFO_X, 0.95, "", va="top", family="monospace", fontsize=9,
                    bbox=dict(boxstyle="round", fc="white", alpha=0.85), visible=info_label is None)
    last_info = {"t": 0.0, "text": None}
    ax.legend(loc="upper left", bbox_to_anchor=(1.02, 0.25), fontsize=9)

    def on_key(event):
        if event.key == "f" and ser is not None:
            ser.write(b"f")

    fig.canvas.mpl_connect("key_press_event", on_key)

    def drain():
        while True:
            try:
                tracker.add_event(q.get_nowait())
            except queue.Empty:
                return

    def frame(_):
        drain()
        ekf = tracker.ekf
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
        elif ekf.is_initialized():
            tr = np.array(tracker.track)
            trail.set_data(tr[:, 0], tr[:, 1])
            x, y = ekf.x[0], ekf.x[1]
            tag_dot.set_data([x], [y])
            if ekf.using_imu:
                yaw = ekf.get_yaw()
                heading_line.set_data([x, x + 0.45 * math.cos(yaw)], [y, y + 0.45 * math.sin(yaw)])
            else:
                heading_line.set_data([], [])
            # 2-sigma position uncertainty ellipse.
            vals, vecs = np.linalg.eigh(ekf.P[:2, :2])
            vals = np.maximum(vals, 1e-9)
            ell.set_center((x, y))
            ell.width, ell.height = 4 * np.sqrt(vals)
            ell.angle = math.degrees(math.atan2(vecs[1, 1], vecs[0, 1]))
            speed = float(np.hypot(ekf.x[2], ekf.x[3]))
            lines.append(f"mode: {'UWB+IMU' if ekf.using_imu else 'UWB-ONLY'} | "
                         f"{'STILL (ZUPT)' if ekf.is_stationary else 'MOVING'}")
            lines.append(f"x {x:6.2f} m   y {y:6.2f} m   v {speed:4.2f} m/s")
            if ekf.using_imu:
                lines.append(f"att R {math.degrees(ekf.roll):+5.1f} P {math.degrees(ekf.pitch):+5.1f} "
                             f"Y {math.degrees(ekf.get_yaw()):+6.1f} ({'aligned' if ekf.yaw_aligned else 'aligning...'})")
        else:
            lines.append("waiting for ranges from 3 anchors ...")

        hz = tag_info.get("hz", {})
        w = max(len(a["name"]) for a in anchors.values())
        for tag, a in anchors.items():
            rate = f"  {hz[tag]:4.1f} Hz" if tag in hz else ""
            if tag in tracker.last:
                lines.append(f"{a['name']:<{w}}  r {tracker.last[tag][1]:5.2f} m{rate}")
            else:
                lines.append(f"{a['name']:<{w}}  r   --{rate}")
        if "imu_hz" in tag_info:
            lines.append(f"imu {tag_info['imu_hz']:.1f} Hz  samples {tracker.n_imu}")
        elif tracker.n_imu:
            lines.append(f"imu samples {tracker.n_imu}")
        else:
            lines.append("no IMU lines (uwb_tag v3.3+, IMU on: i)")
        if "period" in tag_info:
            rnd = tag_info.get("round")
            rnd = f"{rnd:.1f} ms" if rnd is not None else "(measuring, 5 s)"
            lines.append(f"tag period {tag_info['period']} ms  round {rnd}  [f = change]")
        if tracker.raw_only:
            lines.append(f"fixes {tracker.n_used}")
        else:
            lines.append(f"ranges used {tracker.n_used}  rejected {tracker.n_rejected}  "
                         f"restarts {tracker.n_restarts}  zupt {ekf.n_zupt}")
        text = "\n".join(lines)
        now = time.monotonic()
        if info_label is not None:
            # ~6 Hz is enough to read and keeps Tk work off most frames.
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
    # blit: redraw only the moving artists over a cached background. The timer waits
    # `interval` after each frame is drawn, so leave room for the ~25 ms a maximized
    # window takes to draw and blit.
    _anim = FuncAnimation(fig, frame, interval=max(1, int(1000 / fps) - 25), blit=info_label is not None,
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
    src.add_argument("--port", help="serial port of the tag, e.g. COM6")
    src.add_argument("--replay", help="log file written with --log")
    src.add_argument("--simulate", action="store_true", help="synthetic tag, no hardware")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--raw", action="store_true", help="show the raw least-squares fix, no EKF")
    ap.add_argument("--imu", action="store_true", help=argparse.SUPPRESS)  # old flag: the IMU is always used now
    ap.add_argument("--config", default=os.path.join(here, "anchors.json"))
    ap.add_argument("--log", help="append raw serial lines (with time) to this file")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed factor")
    ap.add_argument("--snapshot", help="no window: run for --seconds, save the plot to this PNG and exit")
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--fps", type=float, default=30.0, help="map redraw rate (default 30)")
    args = ap.parse_args()

    cfg = load_config(args.config)
    q = queue.Queue()
    ser = None
    tag_info = {}
    stop = threading.Event()
    if args.port:
        ser = open_serial(args.port, args.baud)
        target, targs = serial_source, (ser, q, cfg["anchors"], args.log, stop, tag_info, float(cfg["iir_alpha"]))
    elif args.replay:
        target, targs = replay_source, (args.replay, q, args.speed, stop)
    else:
        target, targs = simulate_source, (cfg["anchors"], float(cfg["range_sigma_m"]), q, stop)
    threading.Thread(target=target, args=targs, daemon=True).start()

    tracker = make_tracker(cfg, raw_only=args.raw)
    map_size = cfg["map_size_m"]
    try:
        run_plot(tracker, q, snapshot=args.snapshot, snapshot_after=args.seconds,
                 map_size=float(map_size) if map_size else None, ser=ser, tag_info=tag_info, fps=args.fps,
                 room=cfg["room_m"])
    finally:
        stop.set()


if __name__ == "__main__":
    main()
