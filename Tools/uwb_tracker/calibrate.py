"""
Range calibration from static recordings at known distances or points.

1. Per tag-anchor pair (the calibration): the tag stands still at a taped distance from one
   anchor (1, 2, ... 6 m on a straight line, LOS), 40 s per distance, one log per distance:
       python uwb_tracker.py --port COM6 --log cal_pair/A1_1m.txt   (close the window to stop)
   CSV next to the logs (file names relative to the CSV), d = horizontal antenna-to-antenna
   distance in m; only that anchor's ranges of each file are used:
       file,anchor,d
       A1_1m.txt,1,1.00
       A1_2m.txt,1,2.00
       python calibrate.py cal_pair/pairs.csv --plot cal_pair --write anchors_cal.json
   (--write saves --config, or --into, with the fitted bias/scale.)

2. At known points of the anchor layout (the check): the tag stands still on tile corners,
   one log per point, CSV "file,x,y" in map metres; --config holds the anchor positions:
       python calibrate.py cal_pts/points.csv --config anchors_cal.json --validate --plot cal_pts
   With --validate the config's bias/scale (from step 1) are what is judged: the "config"
   columns and the plots show them on data they were not fitted on. Without it the points
   are a calibration of their own and the plots show the leave-one-point-out fit.

The raw ranges in the log are uncompensated whatever the tag applied. Per anchor and
distance/point: true distance, mean (without multipath spikes) and std of the raw ranges,
RX level and TX power (the tag's SPREAD lines), error. Per anchor it fits
    bias only:     d = r - bias
    scale + bias:  d = scale * r - bias
and reports the residual rms in-sample and leave-one-out (fit on the other rows, test on
this one: the error to expect at a distance not measured). For point rows it then gives the
2D position error from the mean ranges (least-squares fix) without compensation, with the
config and with the leave-one-out fit.

The bias belongs to the tag-anchor module pair (antenna delays), so keep the same module
on each anchor ID; --into writes the fit into the config of another run (e.g.
anchors_walk.json) so that evaluate.py judges that run with a bias it was not fitted on.
The tracker is 2D: put the anchors at the height of the tag antenna. Otherwise give
--dz (anchor height - tag height, m); the fit is then on the 3D range and the position
check converts the ranges back to horizontal ones.
"""

import argparse
import csv
import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import uwb_tracker as U  # noqa: E402

SPREAD_RE = re.compile(r"SPREAD (\S+) n \d+.*?rx (-?\d+) dBm\s+pwr (\S+)")
MIN_SAMPLES = 50  # an (anchor, row) with fewer raw ranges is left out
SCALE_GAIN_M = 0.01  # scale + bias must lower the leave-one-out rms by this to be recommended


def load_log(path, skip, tail):
    """Raw ranges per anchor of the last session in the log (--log appends), without the
    first `skip` and last `tail` seconds; plus the RX levels and TX powers it reported."""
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
            sessions[-1].append((tp, parts[1]))
    if not sessions:
        raise SystemExit(f"{path}: no timed lines (record it with uwb_tracker.py --log)")
    lines = sessions[-1]
    t0, t1 = lines[0][0] + skip, lines[-1][0] - tail
    raw, rx, pwr = {}, {}, {}
    for tp, line in lines:
        if not t0 <= tp <= t1:
            continue
        m = SPREAD_RE.search(line)
        if m:
            rx.setdefault(m.group(1), []).append(int(m.group(2)))
            pwr.setdefault(m.group(1), []).append(m.group(3))
            continue
        ev = U.parse_event(line, tp)
        if ev and ev[0] == "D" and ev[4] is not None:
            raw.setdefault(ev[2], []).append(ev[4])
    return ({a: np.array(v) for a, v in raw.items()}, rx, pwr, len(sessions), t1 - t0)


def robust_mean(v):
    """(Mean, std) without multipath spikes (beyond 3 sigma of the median, sigma from the MAD).
    Not the median: the tag prints whole cm, so a median moves in 1 cm steps."""
    med = np.median(v)
    sigma = 1.4826 * np.median(np.abs(v - med))
    keep = np.abs(v - med) <= 3 * max(sigma, 0.01)
    return float(v[keep].mean()), float(v[keep].std())


def fit(d, r, model):
    """(scale, bias) of d = scale * r - bias, least squares."""
    if model == "bias":
        return 1.0, float(np.mean(r - d))
    s, b = np.linalg.lstsq(np.column_stack([r, -np.ones_like(r)]), d, rcond=None)[0]
    return float(s), float(b)


def loo(d, r, model):
    """Leave-one-out (scale, bias) for each row, or None where too few rows remain."""
    need = 1 if model == "bias" else 2
    out = []
    for i in range(len(d)):
        keep = np.arange(len(d)) != i
        out.append(fit(d[keep], r[keep], model) if keep.sum() >= need else None)
    return out


def rms(e):
    return float(np.sqrt(np.mean(np.square(e)))) if len(e) else float("nan")


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", help="file,anchor,d (pairs) or file,x,y (points); files relative to the CSV")
    ap.add_argument("--config", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "anchors.json"),
                    help="anchor names/positions; its bias/scale are reported as 'config'")
    ap.add_argument("--validate", action="store_true",
                    help="the config holds the calibration: plot its compensation, not a fit on this data")
    ap.add_argument("--model", choices=("auto", "bias"), default="auto",
                    help="bias: never recommend a scale (calibrated distances too short to trust one)")
    ap.add_argument("--min-rx", type=float, metavar="DBM",
                    help="leave out rows whose mean RX level is below this (receiver near its sensitivity)")
    ap.add_argument("--dz", type=float, default=0.0, help="anchor height - tag antenna height, m")
    ap.add_argument("--skip", type=float, default=3.0, help="seconds dropped at the start of each log")
    ap.add_argument("--tail", type=float, default=1.0, help="seconds dropped at the end of each log")
    ap.add_argument("--plot", metavar="DIR", help="save cal_ranges.png (and cal_positions.png for points) here")
    ap.add_argument("--write", metavar="JSON", help="save --config (or --into) with the recommended bias/scale")
    ap.add_argument("--into", metavar="JSON", help="config whose anchors get the fit in --write (default --config)")
    args = ap.parse_args()

    anchors = U.load_config(args.config)["anchors"]
    base = os.path.dirname(os.path.abspath(args.csv))
    with open(args.csv, encoding="utf-8-sig", newline="") as f:
        table = [r for r in csv.DictReader(f) if (r.get("file") or "").strip()]
    if not table:
        raise SystemExit(f"{args.csv}: no rows (header file,anchor,d or file,x,y)")

    # One entry per CSV row: a pair row (anchor, d) or a point row (x, y).
    rows, cache = [], {}
    for row in table:
        path = os.path.join(base, row["file"].strip())
        if not os.path.exists(path):
            print(f"{row['file'].strip()}: not recorded yet, skipped")
            continue
        if path not in cache:
            cache[path] = load_log(path, args.skip, args.tail)
        raw, rx, pwr, n_sess, dur = cache[path]
        name = os.path.splitext(os.path.basename(path))[0]
        note = f", {n_sess} sessions in the file: used the last" if n_sess > 1 else ""
        counts = "  ".join(f"A{a} {len(v)}" for a, v in sorted(raw.items()))
        if (row.get("anchor") or "").strip():
            a_id, d = row["anchor"].strip(), float(row["d"])
            anchors.setdefault(a_id, {"name": f"anchor {a_id}", "pos": None, "bias": 0.0, "scale": 1.0})
            rows.append({"name": name, "anchor": a_id, "d": d, "p": None, "raw": raw, "rx": rx, "pwr": pwr})
            print(f"{name}: anchor {a_id} at {d:.2f} m  {dur:.0f} s  {counts}{note}")
        else:
            p = np.array([float(row["x"]), float(row["y"])])
            rows.append({"name": name, "anchor": None, "d": None, "p": p, "raw": raw, "rx": rx, "pwr": pwr})
            print(f"{name}: ({p[0]:+.2f}, {p[1]:+.2f})  {dur:.0f} s  {counts}{note}")
    unknown = sorted({a for r in rows if r["p"] is not None for a in r["raw"]} - set(anchors))
    if unknown:
        print(f"anchors {', '.join(unknown)} are not in {args.config}: left out")

    # ---- ranges per anchor ----------------------------------------------------------
    result = {}  # anchor -> dict
    for a_id, an in sorted(anchors.items()):
        lines = []  # k (row index), name, true, range, mean, std, n, rx, pwr
        for k, row in enumerate(rows):
            if row["anchor"] is not None:
                if row["anchor"] != a_id:
                    continue
                true = float(np.hypot(row["d"], args.dz))
            elif an["pos"] is not None:
                true = float(np.hypot(np.linalg.norm(row["p"] - an["pos"]), args.dz))
            else:
                continue
            v = row["raw"].get(a_id)
            if v is None or len(v) < MIN_SAMPLES:
                continue
            pw = row["pwr"].get(a_id, ["?"])
            rxl = float(np.mean(row["rx"][a_id])) if a_id in row["rx"] else float("nan")
            if args.min_rx is not None and rxl < args.min_rx:
                print(f"{row['name']}: anchor {a_id} RX {rxl:.0f} dBm < {args.min_rx:.0f}: left out")
                continue
            m, sd = robust_mean(v)
            lines.append((k, row["name"], true, m, float(v.mean()), float(v.std()), len(v),
                          rxl, max(set(pw), key=pw.count), sd))
        if not lines:
            continue
        lines.sort(key=lambda x: x[2])
        d = np.array([x[2] for x in lines])
        r = np.array([x[3] for x in lines])
        print(f"\nanchor {a_id} ({an['name']}), {len(lines)} rows; range = raw mean without spikes (3 MAD sigma)")
        print("  row          true m   range m  mean m  std cm      n  rx dBm  pwr   error cm")
        for k, name, true, rng, mean, std, n, rxl, pw, _ in lines:
            print(f"  {name:<12} {true:6.3f}  {rng:8.3f}  {mean:6.3f}  {100 * std:6.1f}  {n:5d}  {rxl:6.0f}  {pw:>3}  "
                  f"{100 * (rng - true):+8.1f}")
        res = {"lines": lines, "d": d, "r": r}
        print(f"  {'model':<13} {'scale':>7} {'bias cm':>8} {'rms cm':>8} {'leave-one-out rms cm':>21}")
        print(f"  {'none':<13} {1.0:7.4f} {0.0:+8.1f} {100 * rms(r - d):8.1f} {100 * rms(r - d):21.1f}")
        print(f"  {'config':<13} {an['scale']:7.4f} {100 * an['bias']:+8.1f} "
              f"{100 * rms(an['scale'] * r - an['bias'] - d):8.1f} {'-':>21}")
        for model in ("bias", "scale+bias"):
            if model == "scale+bias" and (len(lines) < 3 or np.ptp(d) < 1.0):
                print(f"  {model:<13} needs 3+ rows spread over 1 m or more")
                continue
            s, b = fit(d, r, model)
            lo = loo(d, r, model)
            e_lo = np.array([sb[0] * r[i] - sb[1] - d[i] for i, sb in enumerate(lo) if sb is not None])
            res[model] = {"scale": s, "bias": b, "rms": rms(s * r - b - d), "loo_rms": rms(e_lo), "loo": lo}
            print(f"  {model:<13} {s:7.4f} {100 * b:+8.1f} {100 * rms(s * r - b - d):8.1f} {100 * rms(e_lo):21.1f}")
        sb = res.get("scale+bias")
        use = ("scale+bias" if args.model == "auto" and sb and sb["loo_rms"] < res["bias"]["loo_rms"] - SCALE_GAIN_M
               and 0.9 < sb["scale"] < 1.1 else "bias")
        res["use"] = use
        print(f"  -> recommended: {use}  scale {res[use]['scale']:.4f}  bias_m {res[use]['bias']:+.3f}"
              + ("" if use == "scale+bias" or not sb else "  (--model bias)" if args.model == "bias"
                 else "  (scale + bias does not lower the leave-one-out error enough)"))
        result[a_id] = res

    if not result:
        raise SystemExit(f"no anchor has {MIN_SAMPLES}+ ranges in any row")
    if args.validate:
        print("\n--validate: judge the 'config' rows above; the fits are only for comparison.")

    # ---- 2D position at each point row ----------------------------------------------
    hows = ("none", "config", "leave-one-out fit")
    fixes = {h: [] for h in hows}
    ids = [a for a in sorted(result) if anchors[a]["pos"] is not None]
    if any(row["p"] is not None for row in rows) and len(ids) >= 3:
        pos = np.array([anchors[a]["pos"] for a in ids])
        centre = pos.mean(axis=0)

        def horiz(x):
            return np.sqrt(np.maximum(x ** 2 - args.dz ** 2, 0.0))

        def comp_range(a_id, k, how):
            rs = result[a_id]
            idx = [x[0] for x in rs["lines"]]
            if k not in idx:
                return None
            j = idx.index(k)
            r = rs["r"][j]
            if how == "none":
                return r
            if how == "config":
                return anchors[a_id]["scale"] * r - anchors[a_id]["bias"]
            sb = rs[rs["use"]]["loo"][j] or (rs[rs["use"]]["scale"], rs[rs["use"]]["bias"])
            return sb[0] * r - sb[1]

        print("\n2D position from the mean ranges (least-squares fix), error in cm:")
        print(f"  {'point':<12} {'x':>6} {'y':>6}  " + "  ".join(f"{h:>17}" for h in hows))
        for k, row in enumerate(rows):
            if row["p"] is None:
                continue
            name, p = row["name"], row["p"]
            rr = {h: [comp_range(a, k, h) for a in ids] for h in hows}
            have = [i for i, v in enumerate(rr["none"]) if v is not None]
            if len(have) < 3:
                print(f"  {name:<12} {p[0]:6.2f} {p[1]:6.2f}  fewer than 3 anchors")
                continue
            cells = []
            for h in hows:
                sol = U.least_squares_fix(pos[have], horiz(np.array([rr[h][i] for i in have])), centre)
                e = float(np.linalg.norm(sol[0] - p)) if sol else float("nan")
                fixes[h].append((name, p, sol[0] if sol else None, e))
                cells.append(f"{100 * e:17.1f}")
            print(f"  {name:<12} {p[0]:6.2f} {p[1]:6.2f}  " + "  ".join(cells))
        if fixes["none"]:
            print(f"  {'mean':<26}  " + "  ".join(f"{100 * np.nanmean([f[3] for f in fixes[h]]):17.1f}" for h in hows))
            print(f"  {'rms':<26}  " + "  ".join(
                f"{100 * np.sqrt(np.nanmean([f[3] ** 2 for f in fixes[h]])):17.1f}" for h in hows))

    if args.write:
        target = args.into or args.config
        with open(target, encoding="utf-8") as f:
            cfg = json.load(f)
        for a_id, rs in result.items():
            if a_id not in cfg["anchors"]:
                print(f"anchor {a_id} is not in {target}: not written")
                continue
            sb = rs[rs["use"]]
            cfg["anchors"][a_id]["bias_m"] = round(sb["bias"], 3)
            if rs["use"] == "scale+bias":
                cfg["anchors"][a_id]["scale"] = round(sb["scale"], 4)
            else:
                cfg["anchors"][a_id].pop("scale", None)
        with open(args.write, "w", encoding="utf-8") as f:
            json.dump(cfg, f, ensure_ascii=False, indent=2)
            f.write("\n")
        print(f"\nsaved {args.write}")

    if args.plot:
        plot(args.plot, anchors, result, fixes, rows, args.validate)


def plot(out, anchors, result, fixes, rows, validate):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # Same look as report_figures.py (dataviz reference palette, light mode, for paper).
    colors = {"1": "#257de0", "2": "#f47230", "3": "#00b894", "4": "#8b5cf6"}
    plt.rcParams.update({
        "font.size": 10, "axes.edgecolor": "#999999", "axes.labelcolor": "#191919", "xtick.color": "#666666",
        "ytick.color": "#666666", "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.8,
        "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "savefig.dpi": 150,
        "lines.linewidth": 1.4, "axes.axisbelow": True,
    })
    os.makedirs(out, exist_ok=True)
    saved = []

    fig, axs = plt.subplots(1, 2, figsize=(10, 4), sharey=True)
    for i, (a_id, rs) in enumerate(sorted(result.items())):
        c = colors.get(a_id, "#666666")
        d, r = rs["d"], rs["r"]
        dx = 0.05 * (i - (len(result) - 1) / 2)  # pair runs share the distances: keep the markers apart
        std = np.array([x[9] for x in rs["lines"]])  # without the spikes, like the mean
        name = anchors[a_id]["name"]
        label = f"Anchor {a_id} ({name.split('(')[-1].rstrip(')')})" if "(" in name else f"Anchor {a_id}"
        axs[0].errorbar(d + dx, 100 * (r - d), yerr=100 * std, fmt="o", ms=7, capsize=3, lw=1.2, color=c, label=label)
        if validate:
            s, b = anchors[a_id]["scale"], anchors[a_id]["bias"]
            after = s * r - b - d
        else:
            s, b = rs[rs["use"]]["scale"], rs[rs["use"]]["bias"]
            after = np.array([x[0] * r[i] - x[1] - d[i] if x else np.nan for i, x in enumerate(rs[rs["use"]]["loo"])])
        xx = np.linspace(d.min() - 0.2, d.max() + 0.2, 2)
        # Raw error the model predicts at true distance x: r - x with x = s*r - b.
        axs[0].plot(xx, 100 * ((xx + b) / s - xx), "--", color=c, lw=1)
        axs[1].plot(d + dx, 100 * after, "o", ms=7, color=c, label=label)
    for ax in axs:
        ax.axhline(0, color="#999999", lw=0.8)
        ax.set_xlabel("Khoảng cách thật (m)")
    axs[0].set_ylabel("Sai số khoảng cách (cm)")
    axs[0].set_title("Trước bù (thanh = ±1 độ lệch chuẩn không tính gai, nét đứt = mô hình bù)", fontsize=9)
    axs[1].set_title("Sau bù bằng hệ số hiệu chuẩn cặp (dữ liệu độc lập)" if validate
                     else "Sau bù, kiểm tra chéo bỏ-một-điểm", fontsize=9)
    axs[0].legend(fontsize=8)
    fig.tight_layout()
    saved.append(os.path.join(out, "cal_ranges.png"))
    fig.savefig(saved[-1])
    plt.close(fig)

    if fixes["none"]:
        fig, ax = plt.subplots(figsize=(6.5, 5))
        for a_id in sorted(result):
            if anchors[a_id]["pos"] is not None:
                ax.plot(*anchors[a_id]["pos"], "^", ms=10, color="#666666", zorder=4)
                ax.annotate(f"Anchor {a_id}", anchors[a_id]["pos"], xytext=(6, 6), textcoords="offset points",
                            fontsize=9)
        P = np.array([row["p"] for row in rows if row["p"] is not None])
        ax.plot(P[:, 0], P[:, 1], "+", ms=12, mew=2, color="#191919", label="Vị trí thật", zorder=5)
        after = ("config", "Sau bù (hệ số hiệu chuẩn cặp)") if validate else ("leave-one-out fit", "Sau bù (bỏ-một-điểm)")
        for h, c, lab in (("none", "#999999", "Chưa bù"), (after[0], "#257de0", after[1])):
            Q = np.array([f[2] for f in fixes[h] if f[2] is not None])
            if len(Q):
                ax.plot(Q[:, 0], Q[:, 1], "o", ms=7, color=c, label=lab, zorder=4)
            for _, p, q, _ in fixes[h]:
                if q is not None:
                    ax.plot([p[0], q[0]], [p[1], q[1]], "-", color=c, lw=1)
        ax.set_aspect("equal")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.legend(fontsize=8, loc="best")
        fig.tight_layout()
        saved.append(os.path.join(out, "cal_positions.png"))
        fig.savefig(saved[-1])
        plt.close(fig)
    print("saved " + ", ".join(saved))


if __name__ == "__main__":
    main()
