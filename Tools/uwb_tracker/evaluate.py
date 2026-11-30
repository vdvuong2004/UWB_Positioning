"""
Offline evaluation of a logged run against a known path (for the thesis numbers and plots).

Replays a log written by uwb_tracker.py --log (uwb_tag v3.4+: DIST lines carry the tag time)
through two filters, both on the tag clock:
  UWB-only  today's map: the tag-filtered ranges (median + IIR + dead band), constant-velocity EKF
  UWB+IMU   uwb_tracker --imu: raw ranges, IMU prediction, zero-velocity updates
and reports, for each:
  - the distance from the track to the true path (a polyline in map metres, e.g. the tile
    rectangle the tag was pushed along): mean, rms, 95th percentile, max,
  - the same distance at the stops (corners), where the true position is known best,
  - artificial outages: every --gap-every s the ranges are cut for --gap s (one anchor, then
    all anchors), and the distance to the true path inside the gaps and at their end.
The log's ranges are corrected for the compensation the tag applied when it was recorded
(the "anchor N scale S bias B" lines) and then compensated with anchors.json, so a bias
fitted later applies to old logs too.

    python evaluate.py walk_los.txt --path "-0.6,-0.6 -3.6,-0.6 -3.6,0 -0.6,0 -0.6,-0.6"
    python evaluate.py walk_los.txt --path ... --plot run.png --set range_sigma_raw_m=0.4
A log that holds several runs (--log appends) is split where the PC time restarts;
--session picks one (default: the longest).
"""

import argparse
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import uwb_tracker as U  # noqa: E402

CORNER_R = 0.5  # a stop within this of a path point counts as standing on it
COMP_RE = re.compile(r"anchor (\d+) scale (-?[\d.]+) bias (-?[\d.]+)")


def load_sessions(path):
    """List of sessions; each a list of events (tag-compensation lines become ("C", anchor, scale, bias))."""
    sessions, prev = [], None
    with open(path, encoding="utf-8") as f:
        for row in f:
            parts = row.rstrip("\n").split(" ", 1)
            if len(parts) != 2:
                continue
            try:
                tp = float(parts[0])
            except ValueError:
                continue
            if prev is None or tp < prev - 1.0:
                sessions.append([])
            prev = tp
            m = COMP_RE.search(parts[1])
            if m:
                sessions[-1].append(("C", m.group(1), float(m.group(2)), float(m.group(3))))
                continue
            ev = U.parse_event(parts[1], tp)
            if ev and (ev[0] == "I" or ev[5] is not None):
                sessions[-1].append(ev)
    return sessions


def ev_time(ev):
    return ev[2] if ev[0] == "I" else ev[5]


def path_distance(P, path):
    best = np.full(len(P), np.inf)
    for a, b in zip(path[:-1], path[1:]):
        ab = b - a
        s = np.clip(((P - a) @ ab) / max(float(ab @ ab), 1e-12), 0, 1)
        best = np.minimum(best, np.linalg.norm(P - (a + s[:, None] * ab), axis=1))
    return best


def run(events, anchors, range_sigma, accel_sigma, imu_cfg, drop=None):
    """Returns (fused track, UWB-only track, fused tracker, UWB-only tracker): rows t, x, y, still."""
    ft = U.FusionTracker(anchors, range_sigma, accel_sigma, imu_cfg)
    uw = U.Tracker(anchors, range_sigma, accel_sigma)
    applied = {}  # compensation the tag applied to its filtered ranges
    F, W = [], []
    for ev in events:
        if ev[0] == "C":
            applied[ev[1]] = (ev[2], ev[3])
            continue
        if ev[0] == "D":
            if drop is not None and drop(ev[5], ev[2]):
                continue
            a = anchors.get(ev[2])
            if a is not None:
                sc, bi = applied.get(ev[2], (1.0, 0.0))
                # Filtered value back to the tag's raw scale, then compensated like anchors.json.
                r_f = a["scale"] * (ev[3] + bi) / sc - a["bias"]
                uw.add(ev[5], ev[2], r_f, compensated=True)
        ft.add_event(ev)
        if ev[0] == "I" and ft.ekf.x is not None and uw.ekf.x is not None:
            t = ft.ekf.t
            # UWB-only position at the same time, extrapolated as the map would show it.
            pu = uw.ekf.x[:2] + uw.ekf.x[2:4] * max(t - uw.ekf.t, 0.0)
            F.append((t, ft.ekf.x[0], ft.ekf.x[1], float(ft.stationary)))
            W.append((t, pu[0], pu[1], float(ft.stationary)))
    return np.array(F), np.array(W), ft, uw


def stats(e):
    return (f"mean {100 * e.mean():5.1f}  rms {100 * np.sqrt((e ** 2).mean()):5.1f}  "
            f"95% {100 * np.percentile(e, 95):5.1f}  max {100 * e.max():4.0f} cm")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--path", required=True, help='true path "x,y x,y ..." in metres (repeat the first point to close it)')
    ap.add_argument("--config", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "anchors.json"))
    ap.add_argument("--session", type=int, help="1-based session in the log (default: the longest)")
    ap.add_argument("--set", action="append", default=[], help="override an imu parameter, e.g. raw_median=3")
    ap.add_argument("--gap", type=float, default=2.0, help="artificial outage length, s")
    ap.add_argument("--gap-every", type=float, default=10.0)
    ap.add_argument("--gap-anchor", default="2", help="anchor cut in the one-anchor outages")
    ap.add_argument("--no-gaps", action="store_true")
    ap.add_argument("--plot", help="save track + error plot to this PNG")
    args = ap.parse_args()

    anchors, range_sigma, accel_sigma, _, _, imu_cfg = U.load_config(args.config)
    for kv in args.set:
        k, v = kv.split("=", 1)
        if k not in imu_cfg:
            raise SystemExit(f"unknown imu parameter {k} (have {', '.join(imu_cfg)})")
        imu_cfg[k] = float(v)
    path = np.array([[float(c) for c in p.split(",")] for p in args.path.split()])

    sessions = load_sessions(args.log)
    lens = [len(s) for s in sessions]
    k = (args.session - 1) if args.session else int(np.argmax(lens))
    events = sessions[k]
    times = [ev_time(e) for e in events if e[0] != "C"]
    print(f"{args.log}: {len(sessions)} session(s) {lens}; using #{k + 1}, {times[-1] - times[0]:.0f} s")
    print("anchors.json bias:", {a: v["bias"] for a, v in anchors.items()},
          "| imu:", {a: v for a, v in imu_cfg.items()})

    F, W, ft, uw = run(events, anchors, range_sigma, accel_sigma, imu_cfg)
    print(f"restarts: UWB+IMU {ft.n_restarts}, UWB-only {uw.n_restarts}  "
          f"| zero-velocity updates {ft.n_zupt}, IMU still {100 * F[:, 3].mean():.0f}% of the time")
    print("distance to the true path, whole run:")
    for name, X in (("UWB-only", W), ("UWB+IMU ", F)):
        print(f"  {name}  {stats(path_distance(X[:, 1:3], path))}")
    # At a stop on a corner the true position is the corner itself: full 2D error.
    corners = np.unique(path, axis=0)
    print(f"position error at stops on a corner (IMU still, within {CORNER_R} m of a path point):")
    for name, X in (("UWB-only", W), ("UWB+IMU ", F)):
        m = X[:, 3] > 0
        if m.any():
            d = np.linalg.norm(X[m, None, 1:3] - corners[None], axis=2).min(axis=1)
            d = d[d < CORNER_R]
            if d.size:
                print(f"  {name}  {stats(d)}  ({d.size / 100:.0f} s)")

    if not args.no_gaps:
        t0, t1 = F[0, 0], F[-1, 0]
        gaps = [(s, s + args.gap) for s in np.arange(t0 + 5, t1 - args.gap, args.gap_every)]

        def in_gap(t):
            return any(a <= t < b for a, b in gaps)

        for label, drop in ((f"anchor {args.gap_anchor} cut", lambda t, a: a == args.gap_anchor and in_gap(t)),
                            ("all anchors cut", lambda t, a: in_gap(t))):
            Fg, Wg, _, _ = run(events, anchors, range_sigma, accel_sigma, imu_cfg, drop)
            print(f"{label} {args.gap:.0f} s every {args.gap_every:.0f} s ({len(gaps)} gaps), distance to the true path:")
            for name, X in (("UWB-only", Wg), ("UWB+IMU ", Fg)):
                inside, ends = [], []
                for a, b in gaps:
                    m = (X[:, 0] >= a) & (X[:, 0] < b)
                    if m.sum() < 5:
                        continue
                    e = path_distance(X[m, 1:3], path)
                    inside.append(e)
                    ends.append(e[-1])
                e = np.concatenate(inside)
                print(f"  {name}  in gaps: {stats(e)} | at gap end: mean {100 * np.mean(ends):5.1f} max {100 * np.max(ends):4.0f} cm")

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, axs = plt.subplots(2, 1, figsize=(12, 10), gridspec_kw={"height_ratios": [3, 2]})
        ax = axs[0]
        ax.plot(path[:, 0], path[:, 1], "g--", lw=1.5, label="true path")
        ax.plot(W[:, 1], W[:, 2], color="0.5", lw=1, label="UWB-only EKF")
        ax.plot(F[:, 1], F[:, 2], color="tab:red", lw=1, label="UWB + IMU EKF")
        for a_id, a in anchors.items():
            ax.plot(*a["pos"], "^", ms=11)
            ax.annotate(a["name"], a["pos"], xytext=(5, 5), textcoords="offset points", fontsize=8)
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax = axs[1]
        ax.plot(W[:, 0] - W[0, 0], 100 * path_distance(W[:, 1:3], path), color="0.5", lw=0.8, label="UWB-only")
        ax.plot(F[:, 0] - F[0, 0], 100 * path_distance(F[:, 1:3], path), color="tab:red", lw=0.8, label="UWB + IMU")
        ax.fill_between(F[:, 0] - F[0, 0], 0, 100, where=F[:, 3] > 0, color="green", alpha=0.1, label="IMU still")
        ax.set_ylim(0, 100)
        ax.set_xlabel("t (s)")
        ax.set_ylabel("distance to true path (cm)")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(args.plot, dpi=100)
        print(f"saved {args.plot}")


if __name__ == "__main__":
    main()
