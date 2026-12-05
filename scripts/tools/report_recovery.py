"""Recovery from large initial errors (logs/runs/eval_final_recovery.sh): per start (distance sideways + heading error)
and controller, the mean settling time over the paths that settle and how many settle (metrics.settling_time: the
position error below 1 cm and the heading error below 5 deg, held for 2 s; a lost run never settles). A second table
describes how each controller settles: the position and the heading settling time separately (each band alone, held
for 2 s) and how far the robot first moves away beyond its initial distance. Figure (--fig_dir): one panel per
distance, the settling time against the heading error.

    python scripts/tools/report_recovery.py --eval_dir logs/eval/final_recovery --controllers "ltv=LTV-MPC" "rl=RL" \
        --out logs/eval/final_recovery_table.md
"""

import argparse
import glob
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
import metrics  # noqa: E402
from report_accuracy import INK2, MARKER, STYLE, SURF, setup_axes  # noqa: E402

POS_TOL, YAW_TOL, HOLD = 0.01, np.radians(5.0), 2.0


def held(ok, t):
    """First time from which ok holds for HOLD seconds (NaN if never)."""
    n = max(int(round(HOLD / (t[1] - t[0]))), 1)
    for i in range(len(ok) - n + 1):
        if ok[i : i + n].all():
            return float(t[i])
    return np.nan


def runs(eval_dir, ctl, d, a):
    out = []
    for f in sorted(glob.glob(os.path.join(eval_dir, f"{ctl}_y{d:03d}_psi{a:03d}", "*.csv"))):
        lg = metrics.load_log(f)
        lost = lg["failed"].max() > 0
        m = metrics.window(lg)
        t = lg["t"][m]
        e = np.hypot(lg["x"] - lg["x_ref"], lg["y"] - lg["y_ref"])
        h = np.abs(metrics.wrap(lg["yaw"] - lg["yaw_ref"]))[m]
        ts = np.nan if lost else metrics.settling_time(lg, pos_tol=POS_TOL, yaw_tol=YAW_TOL, hold=HOLD)[0]
        out.append(dict(ts=ts, t_pos=held(e[m] < POS_TOL, t), t_psi=held(h < YAW_TOL, t), away=1e3 * (e.max() - e[0])))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--eval_dir", required=True)
    ap.add_argument("--controllers", nargs="+", required=True, metavar="DIR=LABEL")
    ap.add_argument("--distances", nargs="+", type=int, default=[30, 100], help="[cm]")
    ap.add_argument("--angles", nargs="+", type=int, default=[45, 90, 135, 170], help="[deg]")
    ap.add_argument("--out", default=None)
    ap.add_argument("--fig_dir", default=None, help="recovery.{png,pdf}: the settling time against the heading error")
    args = ap.parse_args()
    ctls = [c.split("=", 1) for c in args.controllers]
    res = {(c, d, a): runs(args.eval_dir, c, d, a) for c, _ in ctls for d in args.distances for a in args.angles}
    lines = ["# Visszatérés nagy kezdeti hibából", "",
             "Beállási idő: az első pillanat, amelytől a pozícióhiba 1 cm, az irányhiba 5° alatt marad legalább 2 s-ig "
             "(metrics.settling_time); átlag a beállt pályákon, zárójelben a beállt pályák száma. Megfigyelési zajjal, "
             "0.1 m/s, az eltolás a referenciára merőlegesen balra.", "",
             "| kezdeti hiba | " + " | ".join(lbl for _, lbl in ctls) + " |", "|---|" + "---|" * len(ctls)]
    for d in args.distances:
        for a in args.angles:
            cells = []
            for c, _ in ctls:
                r = res[(c, d, a)]
                ts = [x["ts"] for x in r if np.isfinite(x["ts"])]
                cells.append((f"{np.mean(ts):.2f} s" if ts else "–") + f" ({len(ts)}/{len(r)})")
            lines.append(f"| {d} cm, {a}° | " + " | ".join(cells) + " |")
    lines += ["", "## A beállás módja", "",
              "Pozíció- és irány-beállás külön (csak a saját sáv, 2 s-ig), átlag a pályákon; eltávolodás: a legnagyobb "
              "távolság a kezdeti fölött, a pályák maximuma.", "",
              "| kezdeti hiba | " + " | ".join(f"{lbl}: pozíció / irány [s], eltávolodás [mm]" for _, lbl in ctls) + " |",
              "|---|" + "---|" * len(ctls)]
    for d in args.distances:
        for a in args.angles:
            cells = []
            for c, _ in ctls:
                r = res[(c, d, a)]
                tp, tq = ([x[k] for x in r if np.isfinite(x[k])] for k in ("t_pos", "t_psi"))
                cells.append((f"{np.mean(tp):.2f}" if tp else "–") + " / " + (f"{np.mean(tq):.2f}" if tq else "–")
                             + f", {max(x['away'] for x in r):.0f}" if r else "–")
            lines.append(f"| {d} cm, {a}° | " + " | ".join(cells) + " |")
    text = "\n".join(lines) + "\n"
    print(text)
    if args.out:
        with open(args.out, "w") as f:
            f.write(text)
    if args.fig_dir:
        figure(res, ctls, args.distances, args.angles, args.fig_dir)


def figure(res, ctls, distances, angles, fig_dir):
    """One panel per distance: the settling time against the heading error, the mean over the settled paths (x, not
    connected: only these angles were run), the bar from the fastest to the slowest path; k/n next to the point when
    not every path settles."""
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.labelcolor": INK2,
                         "figure.facecolor": SURF, "legend.frameon": False})
    fig, axs = plt.subplots(1, len(distances), figsize=(10, 4), sharey=True)
    dodge = 0.04 * (angles[-1] - angles[0])
    for ax, d in zip(np.atleast_1d(axs), distances):
        setup_axes(ax)
        for k, (c, lbl) in enumerate(ctls):
            color = STYLE.get(c, (INK2, "-"))[0]
            x = np.array(angles) + (k - (len(ctls) - 1) / 2) * dodge
            ts = [np.array([r["ts"] for r in res[(c, d, a)]]) for a in angles]
            ok = [t[np.isfinite(t)] for t in ts]
            mean = np.array([t.mean() if len(t) else np.nan for t in ok])
            lo = np.array([t.min() if len(t) else np.nan for t in ok])
            hi = np.array([t.max() if len(t) else np.nan for t in ok])
            ax.vlines(x, lo, hi, color=color, lw=2, alpha=0.45)
            # only the measured angles: no line between them
            ax.plot(x, mean, color=color, ls="none", marker=MARKER.get(c, "x"), ms=9, mew=2.2, label=lbl)
            for xi, m, t, o in zip(x, mean, ts, ok):
                if len(o) < len(t):
                    ax.annotate(f"{len(o)}/{len(t)}", (xi, m if np.isfinite(m) else 0), xytext=(5, 0),
                                textcoords="offset points", color=INK2, fontsize=8, va="center")
        ax.set_xticks(angles)
        ax.set_xticklabels([f"{a}°" for a in angles])
        ax.set_xlabel("initial heading error")
        ax.set_title(f"{d} cm initial offset", color=INK2, fontsize=11, loc="left")
    np.atleast_1d(axs)[0].set_ylim(bottom=0)  # after every panel: the shared axis autoscales to all of them
    np.atleast_1d(axs)[0].set_ylabel("settling time [s]")
    np.atleast_1d(axs)[-1].legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), labelcolor=INK2)
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(fig_dir, f"recovery.{ext}"), dpi=200)
    plt.close(fig)


if __name__ == "__main__":
    main()
