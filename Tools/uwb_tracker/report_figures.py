"""
Figures and tables for the thesis from the logged runs (no hardware needed).

    python report_figures.py            -> report/*.png + report/results.md
    python report_figures.py --out DIR  -> DIR/*.png + DIR/results.md

Uses walk_los.txt (cart pushed around the floor-tile rectangle, longest session) for the
UWB and fusion results and pose.txt for the IMU at rest. The true path is the rectangle
(the cart followed the tile lines), so position errors are distances to it, and the
2D error at a corner stop is the distance to that corner.
"""

import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import evaluate as E  # noqa: E402
import imu_check as C  # noqa: E402
import uwb_tracker as U  # noqa: E402

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

OUT = sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else os.path.join(HERE, "report")
WALK = os.path.join(HERE, "walk_los.txt")
POSE = os.path.join(HERE, "pose.txt")
PATH = np.array([[-0.6, -0.6], [-3.6, -0.6], [-3.6, 0.0], [-0.6, 0.0], [-0.6, -0.6]])
GAP, GAP_EVERY, GAP_ANCHOR = 2.0, 10.0, "2"

# Reference palette (dataviz skill), light mode: the figures go on white paper.
UWB_C, FUS_C, TRUE_C = "#257de0", "#f47230", "#191919"
ANCHOR_C = {"1": "#257de0", "2": "#f47230", "3": "#00b894"}
GRID = "#e6e6e6"
plt.rcParams.update({
    "font.size": 10, "axes.edgecolor": "#999999", "axes.labelcolor": "#191919", "xtick.color": "#666666",
    "ytick.color": "#666666", "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
    "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "savefig.dpi": 150,
    "lines.linewidth": 1.4, "axes.axisbelow": True,
})

STATS_RE = re.compile(r"STATS\s+(.*?)\s+rounds")
SPREAD_RE = re.compile(r"SPREAD (\S+) n \d+\s+([\d.]+) Hz\s+mean (\d+) cm\s+std (\d+) cm\s+filt std (\d+) cm.*rx (-?\d+) dBm\s+pwr (\S+)")

md = []


def say(s=""):
    print(s)
    md.append(s)


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, name))
    plt.close(fig)
    print(f"  -> {os.path.join(OUT, name)}")


def stats_row(e):
    e = np.asarray(e)
    return f"{100 * e.mean():.1f} | {100 * np.sqrt((e ** 2).mean()):.1f} | {100 * np.percentile(e, 95):.1f} | {100 * e.max():.0f}"


def status_lines(path, session):
    """STATS / SPREAD lines of one session (split like evaluate.load_sessions)."""
    out, prev, k = [], None, -1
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
                k += 1
            prev = tp
            if k == session and ("STATS" in parts[1] or "SPREAD" in parts[1]):
                out.append(parts[1])
    return out


def interp_pos(X, t):
    return np.array([np.interp(t, X[:, 0], X[:, 1]), np.interp(t, X[:, 0], X[:, 2])])


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")  # Windows console is cp1252
    os.makedirs(OUT, exist_ok=True)
    cfg = U.load_config(os.path.join(HERE, "anchors_walk.json"))
    anchors = cfg["anchors"]
    sessions = E.load_sessions(WALK)
    k = int(np.argmax([len(s) for s in sessions]))
    events = sessions[k]
    times = [E.ev_time(e) for e in events if e[0] != "C"]
    t_lo, t_hi = min(times), max(times)
    corners = np.unique(PATH[:-1], axis=0)

    say("# Kết quả thực nghiệm (tạo bởi report_figures.py)")
    say()
    say(f"Log: `walk_los.txt` phiên {k + 1} ({t_hi - t_lo:.0f} s, xe đẩy theo hình chữ nhật mạch gạch "
        f"3.0 × 0.6 m, có tầm nhìn thẳng tới 3 anchor) và `pose.txt` (IMU, {len(C.load(POSE)[0])} mẫu).")
    say("Bias khoảng cách trong `anchors_walk.json` (A1 0.17 m, A3 0.03 m) được fit trên chính log này, "
        "nên sai số dưới đây là sau hiệu chuẩn.")
    say()

    # ---- 1. Tracks -------------------------------------------------------------------
    print("1. tracks")
    F, W, ft, uw = E.run(events, cfg)
    eW, eF = E.path_distance(W[:, 1:3], PATH), E.path_distance(F[:, 1:3], PATH)
    tt = F[:, 0] - F[0, 0]

    fig, ax = plt.subplots(figsize=(8, 5.2))
    ax.plot(PATH[:, 0], PATH[:, 1], "--", color=TRUE_C, lw=1.6, label="Quỹ đạo thật", zorder=3)
    ax.plot(W[:, 1], W[:, 2], color=UWB_C, lw=1, alpha=0.85, label="EKF chỉ UWB")
    ax.plot(F[:, 1], F[:, 2], color=FUS_C, lw=1, alpha=0.85, label="EKF UWB + IMU")
    for a_id, a in anchors.items():
        ax.plot(*a["pos"], "^", ms=10, color="#666666", zorder=4)
        ax.annotate(f"Anchor {a_id}", a["pos"], xytext=(6, 6), textcoords="offset points", fontsize=9)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.legend(loc="upper right", fontsize=9)
    save(fig, "fig1_quy_dao.png")

    fig, axs = plt.subplots(1, 2, figsize=(11, 3.8), gridspec_kw={"width_ratios": [2.2, 1]})
    ax = axs[0]
    ax.fill_between(tt, 0, 80, where=F[:, 3] > 0, color="#00b894", alpha=0.12, lw=0, label="Tag đứng yên (IMU)")
    ax.plot(tt, 100 * eW, color=UWB_C, lw=0.9, label="Chỉ UWB")
    ax.plot(tt, 100 * eF, color=FUS_C, lw=0.9, label="UWB + IMU")
    ax.set_ylim(0, 80)
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylabel("Khoảng cách tới quỹ đạo thật (cm)")
    ax.legend(fontsize=8, loc="upper right", ncol=3)
    ax = axs[1]
    for e, c, lab in ((eW, UWB_C, "Chỉ UWB"), (eF, FUS_C, "UWB + IMU")):
        s = np.sort(100 * e)
        ax.plot(s, np.arange(1, len(s) + 1) / len(s), color=c, label=lab)
    ax.axhline(0.95, color="#999999", lw=0.8, ls=":")
    ax.set_xlim(0, 60)
    ax.set_xlabel("Sai số (cm)")
    ax.set_ylabel("Tỉ lệ tích lũy (CDF)")
    ax.legend(fontsize=8, loc="lower right")
    save(fig, "fig2_sai_so.png")

    say("## 1. Sai số định vị (khoảng cách tới quỹ đạo thật, cm)")
    say()
    say("| Bộ lọc | Trung bình | RMS | 95% | Max |")
    say("|---|---|---|---|---|")
    say(f"| EKF chỉ UWB | {stats_row(eW)} |")
    say(f"| EKF UWB + IMU | {stats_row(eF)} |")
    say()
    rows = []
    for name, X in (("EKF chỉ UWB", W), ("EKF UWB + IMU", F)):
        m = X[:, 3] > 0
        d = np.linalg.norm(X[m, None, 1:3] - corners[None], axis=2).min(axis=1)
        d = d[d < E.CORNER_R]
        rows.append(f"| {name} | {stats_row(d)} |")
    say(f"Sai số 2D khi dừng ở góc (vị trí thật biết chính xác, {d.size / 100:.0f} s dữ liệu):")
    say()
    say("| Bộ lọc | Trung bình | RMS | 95% | Max |")
    say("|---|---|---|---|---|")
    for r in rows:
        say(r)
    say()
    say(f"Khởi động lại bộ lọc (mất bám): chỉ UWB {uw.n_restarts} lần, UWB + IMU {ft.n_restarts} lần. "
        f"Cập nhật vận tốc 0 (ZUPT): {ft.ekf.n_zupt}. Tag đứng yên {100 * F[:, 3].mean():.0f}% thời gian.")
    say()

    # ---- 2. Artificial outages ------------------------------------------------------
    print("2. outages")
    gaps = [(s, s + GAP) for s in np.arange(F[0, 0] + 5, F[-1, 0] - GAP, GAP_EVERY)]

    def in_gap(t):
        return any(a <= t < b for a, b in gaps)

    res = {}
    for label, drop in ((f"Mất anchor {GAP_ANCHOR}", lambda t, a: a == GAP_ANCHOR and in_gap(t)),
                        ("Mất cả 3 anchor", lambda t, a: in_gap(t))):
        Fg, Wg, _, _ = E.run(events, cfg, drop)
        for name, X in (("Chỉ UWB", Wg), ("UWB + IMU", Fg)):
            inside, ends = [], []
            for a, b in gaps:
                m = (X[:, 0] >= a) & (X[:, 0] < b)
                if m.sum() >= 5:
                    e = E.path_distance(X[m, 1:3], PATH)
                    inside.append(e)
                    ends.append(e[-1])
            res[(label, name)] = (np.concatenate(inside), np.array(ends))
    labels = [f"Mất anchor {GAP_ANCHOR}", "Mất cả 3 anchor"]
    fig, axs = plt.subplots(1, 2, figsize=(9, 3.4))
    for ax, (metric, fn) in zip(axs, (("Trung bình trong lúc mất (cm)", lambda r: 100 * r[0].mean()),
                                      ("95% trong lúc mất (cm)", lambda r: 100 * np.percentile(r[0], 95)))):
        x = np.arange(len(labels))
        for j, (name, c) in enumerate((("Chỉ UWB", UWB_C), ("UWB + IMU", FUS_C))):
            v = [fn(res[(lab, name)]) for lab in labels]
            bars = ax.bar(x + (j - 0.5) * 0.36, v, 0.34, color=c, label=name, edgecolor="white", linewidth=2)
            for b, val in zip(bars, v):
                ax.annotate(f"{val:.0f}", (b.get_x() + b.get_width() / 2, val), xytext=(0, 2),
                            textcoords="offset points", ha="center", fontsize=8, color="#191919")
        ax.set_xticks(x, labels)
        ax.set_ylabel(metric)
        ax.grid(axis="x", visible=False)
    axs[0].legend(fontsize=8)
    save(fig, "fig3_mat_tin_hieu.png")

    say(f"## 2. Mất tín hiệu UWB nhân tạo ({GAP:.0f} s mỗi {GAP_EVERY:.0f} s, {len(gaps)} lần, cm)")
    say()
    say("| Trường hợp | Bộ lọc | TB trong lúc mất | RMS | 95% | Max | TB lúc kết thúc |")
    say("|---|---|---|---|---|---|---|")
    for lab in labels:
        for name in ("Chỉ UWB", "UWB + IMU"):
            e, ends = res[(lab, name)]
            say(f"| {lab} | {name} | {stats_row(e)} | {100 * ends.mean():.1f} |")
    say()

    # ---- 3. Ranges at the corner stops ----------------------------------------------
    print("3. ranges")
    per = {}  # (corner idx, anchor) -> raw, filtered
    for ev in events:
        if ev[0] != "D" or ev[4] is None:
            continue
        i = int(np.clip(np.searchsorted(F[:, 0], ev[5]), 0, len(F) - 1))
        if F[i, 3] <= 0:
            continue
        p = F[i, 1:3]
        dc = np.linalg.norm(corners - p, axis=1)
        if dc.min() < E.CORNER_R:
            per.setdefault((int(dc.argmin()), ev[2]), ([], []))
            per[(int(dc.argmin()), ev[2])][0].append(ev[4])
            per[(int(dc.argmin()), ev[2])][1].append(ev[3])
    say("## 3. Khoảng cách UWB khi tag đứng yên ở góc (khoảng cách thô, chưa bù)")
    say()
    say("| Anchor | Góc (x, y) | Khoảng cách thật (m) | TB đo (m) | Sai số (cm) | Độ lệch chuẩn thô (cm) | Độ lệch chuẩn sau lọc trên tag (cm) | Số mẫu |")
    say("|---|---|---|---|---|---|---|---|")
    fig, ax = plt.subplots(figsize=(7, 4))
    err_by_anchor = {}
    for (ci, a_id), (raw, filt) in sorted(per.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        if len(raw) < 20 or a_id not in anchors:
            continue
        raw, filt = np.array(raw), np.array(filt)
        true = float(np.linalg.norm(corners[ci] - np.array(anchors[a_id]["pos"])))
        err = raw.mean() - true
        err_by_anchor.setdefault(a_id, []).append((true, err, raw.std()))
        say(f"| {a_id} | ({corners[ci][0]:.1f}, {corners[ci][1]:.1f}) | {true:.2f} | {raw.mean():.2f} | "
            f"{100 * err:+.1f} | {100 * raw.std():.1f} | {100 * filt.std():.1f} | {len(raw)} |")
    for a_id, rows_a in sorted(err_by_anchor.items()):
        r = np.array(rows_a)
        ax.errorbar(r[:, 0], 100 * r[:, 1], yerr=100 * r[:, 2], fmt="o", ms=7, capsize=3, lw=1.2,
                    color=ANCHOR_C.get(a_id, "#666666"), label=f"Anchor {a_id} ({anchors[a_id]['name'].split('(')[-1].rstrip(')')})")
    ax.axhline(0, color="#999999", lw=0.8)
    ax.set_xlabel("Khoảng cách thật (m)")
    ax.set_ylabel("Sai số khoảng cách thô (cm)\n(thanh = ±1 độ lệch chuẩn)")
    ax.legend(fontsize=8)
    save(fig, "fig4_sai_so_khoang_cach.png")
    say()
    say("Sai số trung bình theo anchor (= bias cần bù): " + ", ".join(
        f"anchor {a}: {100 * np.mean([e for _, e, _ in r]):+.1f} cm" for a, r in sorted(err_by_anchor.items())))
    say()

    # Raw vs tag-filtered ranges, a 30 s slice.
    t_mid = t_lo + 0.45 * (t_hi - t_lo)
    fig, axs = plt.subplots(len(anchors), 1, figsize=(10, 6.5), sharex=True)
    for ax, a_id in zip(axs, sorted(anchors)):
        d = np.array([(ev[5], ev[4], ev[3]) for ev in events if ev[0] == "D" and ev[2] == a_id
                      and ev[4] is not None and t_mid <= ev[5] < t_mid + 30])
        if d.size:
            ax.plot(d[:, 0] - t_mid, d[:, 1], ".", ms=2.5, color="#9c9c9c", label="Thô")
            ax.plot(d[:, 0] - t_mid, d[:, 2], color=ANCHOR_C.get(a_id, UWB_C), lw=1.4,
                    label="Sau median-5 + IIR + vùng chết 2 cm")
        ax.set_ylabel(f"Anchor {a_id} (m)")
    axs[0].legend(fontsize=8, loc="upper right", ncol=2)
    axs[-1].set_xlabel("Thời gian (s)")
    save(fig, "fig5_loc_khoang_cach.png")

    # Link: replies / polls and RX level over the session.
    lines = status_lines(WALK, k)
    st = [dict((m[0], tuple(int(v) for v in m[1].split("/")))
               for m in re.findall(r"(\d+) (\d+/\d+)", STATS_RE.search(x).group(1))) for x in lines if STATS_RE.search(x)]
    spread = {}
    for x in lines:
        m = SPREAD_RE.search(x)
        if m:
            spread.setdefault(m.group(1), []).append((float(m.group(2)), int(m.group(4)), int(m.group(5)), int(m.group(6)), m.group(7)))
    say(f"## 4. Liên kết vô tuyến trong phiên ({len(st)} cửa sổ thống kê 5 s)")
    say()
    say("| Anchor | Tỉ lệ phản hồi | Tần số đo (Hz) | Mức thu RX TB (dBm) | Công suất phát hay dùng |")
    say("|---|---|---|---|---|")
    for a_id in sorted(anchors):
        if len(st) < 2 or a_id not in st[0]:
            continue
        rep = (st[-1][a_id][0] - st[0][a_id][0]) % 65536
        pol = (st[-1][a_id][1] - st[0][a_id][1]) % 65536
        sp = spread.get(a_id, [])
        pw = max(set(s[4] for s in sp), key=[s[4] for s in sp].count) if sp else "-"
        say(f"| {a_id} | {100 * rep / max(pol, 1):.1f}% ({rep}/{pol}) | {np.mean([s[0] for s in sp]):.1f} | "
            f"{np.mean([s[3] for s in sp]):.0f} | 0x{pw} |")
    say()

    # ---- 4. IMU at rest (pose.txt) --------------------------------------------------
    print("4. IMU")
    r = C.analyse(POSE, 0.0)
    t = r["t"]
    dt = np.diff(t) * 1000
    fig, ax = plt.subplots(figsize=(7, 3.4))
    ax.hist(np.clip(dt, 0, 40), bins=np.arange(0, 41, 1), color=UWB_C, edgecolor="white", linewidth=1)
    ax.set_yscale("log")
    ax.set_xlabel("Khoảng cách giữa hai mẫu IMU (ms, > 40 gộp vào 40)")
    ax.set_ylabel("Số mẫu (thang log)")
    ax.grid(axis="x", visible=False)
    save(fig, "fig6_imu_timing.png")

    S = r["stills"]
    say("## 5. IMU khi đứng yên (`pose.txt`)")
    say()
    say(f"Lấy mẫu: Δt trung bình {dt.mean():.2f} ms, trung vị {np.median(dt):.1f} ms, lớn nhất {dt.max():.0f} ms, "
        f"{int(np.sum(dt > 20))} lần > 20 ms ({100 * np.mean(dt > 20):.2f}%). IMU được đọc xen giữa các lần đo UWB, "
        "nên bộ lọc dùng Δt đo được chứ không giả định 10 ms.")
    say()
    a_std = np.mean([s["a_std"] for s in S], axis=0) * 1000
    w_std = np.mean([s["w_std"] for s in S], axis=0)
    gb = np.array([s["gyro_bias"] for s in S])
    al = np.array([np.linalg.norm(s["a_lin"]) for s in S])
    say(f"{len(S)} đoạn đứng yên ≥ 2 s:")
    say()
    say("| Đại lượng | x | y | z |")
    say("|---|---|---|---|")
    say(f"| Nhiễu gia tốc, độ lệch chuẩn (mg) | {a_std[0]:.1f} | {a_std[1]:.1f} | {a_std[2]:.1f} |")
    say(f"| Nhiễu gyro, độ lệch chuẩn (°/s) | {w_std[0]:.3f} | {w_std[1]:.3f} | {w_std[2]:.3f} |")
    say(f"| Bias gyro còn lại sau bù lúc khởi động, TB (°/s) | {gb[:, 0].mean():+.3f} | {gb[:, 1].mean():+.3f} | {gb[:, 2].mean():+.3f} |")
    say()
    say(f"Sai số |a| so với 1 g: {min(s['mag_err'] for s in S):+.3f} … {max(s['mag_err'] for s in S):+.3f} m/s². "
        f"Gia tốc tuyến tính sau khi trừ trọng lực: trung bình {al.mean():.3f} m/s², lớn nhất {al.max():.3f} m/s² "
        f"(ngưỡng đạt < 0.05: {int(np.sum(al < 0.05))}/{len(al)} đoạn).")
    say()

    # Pure double integration on the longest still segment: what an IMU alone does.
    s = max(S, key=lambda x: x["dur"])
    i0, i1 = s["i0"], s["i1"]
    ts = t[i0:i1] - t[i0]
    d = np.diff(ts, prepend=0.0)
    v = np.cumsum(r["a_lin"][i0:i1, :2] * d[:, None], axis=0)
    p = np.cumsum(v * d[:, None], axis=0)
    drift = np.linalg.norm(p, axis=1)
    fig, ax = plt.subplots(figsize=(7, 3.6))
    ax.plot(ts, 100 * drift, color=FUS_C, label="Tích phân kép gia tốc khi tag đứng yên")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylabel("Vị trí trôi (cm)")
    ax.legend(fontsize=8, loc="upper left")
    save(fig, "fig7_imu_troi.png")
    # Not a clean b*t^2/2: the residual acceleration is not constant over the segment.
    say(f"Tích phân kép thuần IMU trong đoạn đứng yên dài nhất ({s['dur']:.0f} s): vị trí trôi "
        f"{100 * drift[np.searchsorted(ts, 1.0)]:.1f} cm sau 1 s, {100 * drift[np.searchsorted(ts, 5.0)]:.0f} cm sau 5 s, "
        f"{100 * drift[-1]:.0f} cm sau {ts[-1]:.0f} s: gia tốc dư trung bình chỉ "
        f"{np.linalg.norm(r['a_lin'][i0:i1, :2], axis=1).mean():.3f} m/s² nhưng sai số vị trí tăng theo bình phương thời gian.")
    say()

    # ---- 5. IMU dead reckoning along the rectangle ---------------------------------
    print("5. dead reckoning")
    rw = C.analyse(WALK, 0.0)
    mv = []
    for m in rw["moves"]:
        if not (t_lo <= m["t0"] and m["t1"] <= t_hi):
            continue
        c0 = np.linalg.norm(corners - interp_pos(F, m["t0"]), axis=1)
        c1 = np.linalg.norm(corners - interp_pos(F, m["t1"]), axis=1)
        if c0.min() > E.CORNER_R or c1.min() > E.CORNER_R or c0.argmin() == c1.argmin():
            continue
        # The cart only ran along the edges: a long move is a 3.0 m edge even when the stop
        # position was nearer the diagonal corner.
        true = 3.0 if np.linalg.norm(corners[c0.argmin()] - corners[c1.argmin()]) > 1.5 else 0.6
        mv.append((m["dur"], true, m["dist"], m["v_drift"]))
    say("## 6. Dead reckoning chỉ bằng IMU giữa hai lần dừng (vận tốc = 0 ở hai đầu)")
    say()
    say("| Lần | Thời gian đẩy (s) | Cạnh thật (m) | IMU tính được (m) | Sai số (m) | Vận tốc trôi ở cuối (m/s) |")
    say("|---|---|---|---|---|---|")
    for j, (du, tr, di, vd) in enumerate(mv):
        say(f"| {j + 1} | {du:.1f} | {tr:.2f} | {di:.2f} | {di - tr:+.2f} | {vd:.2f} |")
    say()
    if mv:
        a = np.array(mv)
        fig, ax = plt.subplots(figsize=(7, 3.8))
        for tr, c, lab in ((0.6, UWB_C, "Cạnh 0.6 m"), (3.0, FUS_C, "Cạnh 3.0 m")):
            m = np.isclose(a[:, 1], tr, atol=0.1)
            ax.plot(a[m, 0], np.abs(a[m, 2] - a[m, 1]), "o", ms=8, color=c, label=lab,
                    markeredgecolor="white", markeredgewidth=1.5)
        ax.set_yscale("log")
        ax.set_xlabel("Thời gian đẩy (s)")
        ax.set_ylabel("|Sai số quãng đường| (m, thang log)")
        ax.legend(fontsize=8)
        save(fig, "fig8_dead_reckoning.png")

    # ---- 6. Anchor geometry ----------------------------------------------------------
    print("6. HDOP")
    P = np.array([anchors[a]["pos"] for a in sorted(anchors)])
    xs = np.linspace(P[:, 0].min() - 1.5, P[:, 0].max() + 1.5, 240)
    ys = np.linspace(P[:, 1].min() - 2.0, P[:, 1].max() + 1.0, 200)
    H = np.full((len(ys), len(xs)), np.nan)
    for iy, y in enumerate(ys):
        for ix, x in enumerate(xs):
            u = np.array([x, y]) - P
            n = np.linalg.norm(u, axis=1)
            if n.min() < 0.05:
                continue
            u = u / n[:, None]
            try:
                H[iy, ix] = math.sqrt(np.trace(np.linalg.inv(u.T @ u)))
            except np.linalg.LinAlgError:
                pass
    fig, ax = plt.subplots(figsize=(8, 5))
    lv = [1.0, 1.1, 1.2, 1.35, 1.5, 1.75, 2.0, 2.5, 3.0, 5.0]
    cs = ax.contourf(xs, ys, np.clip(H, 1.0, 4.99), levels=lv, cmap="Blues")
    ax.contour(xs, ys, H, levels=lv, colors="white", linewidths=0.6)
    fig.colorbar(cs, ax=ax, label="HDOP (thấp = hình học tốt)")
    ax.plot(PATH[:, 0], PATH[:, 1], "--", color=TRUE_C, lw=1.6, label="Quỹ đạo thử")
    ax.plot(P[:, 0], P[:, 1], "^", ms=11, color=FUS_C, markeredgecolor="white", label="Anchor")
    ax.set_aspect("equal")
    ax.grid(False)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.legend(fontsize=8, loc="lower right")
    save(fig, "fig9_hdop.png")
    hp = [H[np.argmin(abs(ys - y)), np.argmin(abs(xs - x))] for x, y in corners]
    say(f"## 7. Hình học anchor: HDOP tại các góc quỹ đạo {', '.join(f'{h:.2f}' for h in hp)} "
        "(sai số vị trí ≈ HDOP × sai số khoảng cách).")
    say()

    with open(os.path.join(OUT, "results.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(md) + "\n")
    print(f"  -> {os.path.join(OUT, 'results.md')}")


if __name__ == "__main__":
    main()
