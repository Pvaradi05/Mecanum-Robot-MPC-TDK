"""Robustness to model errors (logs/runs/eval_final_robustness.sh): the RMSE and the maximum of the position error per
controller, body mass scale and roller friction coefficient (one changed at a time), computed as in the accuracy
evaluation (tools/report_accuracy.py run_series: until the end of the reference motion, without the samples within 1 s
after a corner); the RMSE averaged over the ten test paths, the maximum the largest over them. Runs that end lost are
listed below the tables. Figure: two panels (mass, friction), the RMSE per controller, the RL's training range shaded.

    python scripts/tools/report_robustness.py --eval_dir logs/eval/final_robustness --controllers "ltv=LTV-MPC" "rl=RL" \
        --out logs/eval/final_robustness_table.md --fig_dir logs/eval/final_robustness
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
from report_accuracy import INK2, MARKER, STYLE, SURF, run_series, setup_axes  # noqa: E402

MASS = (0.6, 0.8, 1.0, 1.2, 1.4)
FRICTION = (0.3, 0.5, 0.7, 0.9, 1.1)
NOMINAL_MU = 0.9
RL_RANGE = {"mass": (0.8, 1.2), "friction": (0.5, 1.1)}


def cond_dir(ctl, kind, v):
    """The nominal case is one run for both sweeps."""
    if (kind == "mass" and v == 1.0) or (kind == "friction" and v == NOMINAL_MU):
        return f"{ctl}_nominal"
    return f"{ctl}_{kind}{int(round(100 * v)):03d}"


def position(eval_dir, d, corner_s):
    rmse, mx, lost = [], [], []
    for f in sorted(glob.glob(os.path.join(eval_dir, d, "*.csv"))):
        lg = metrics.load_log(f)
        e = run_series(lg, corner_s)[0]["pos"]
        rmse.append(np.sqrt(np.mean(e ** 2)))
        mx.append(e.max())
        if lg["failed"].max() > 0:
            lost.append(os.path.basename(f)[:-4])
    return (np.mean(rmse), max(mx), lost) if rmse else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--eval_dir", required=True)
    ap.add_argument("--controllers", nargs="+", required=True, metavar="DIR=LABEL")
    ap.add_argument("--corner_s", type=float, default=1.0)
    ap.add_argument("--out", default=None)
    ap.add_argument("--fig_dir", default=None)
    args = ap.parse_args()
    ctls = [c.split("=", 1) for c in args.controllers]
    res = {(c, k, v): position(args.eval_dir, cond_dir(c, k, v), args.corner_s)
           for c, _ in ctls for k, vals in (("mass", MASS), ("friction", FRICTION)) for v in vals}
    lines = ["# Robusztusság modellhibára", "",
             "A pályán indulva, megfigyelési zajjal, 0.1 m/s, a 10 tesztpálya; egyszerre egy paraméter változik, a másik "
             "névleges (tömegskála 1.0, súrlódás 0.9). Cellák: pozícióhiba RMSE (a pályák átlaga) / max (a legnagyobb) "
             f"[mm], a referencia mozgásának végéig, a sarkok utáni {args.corner_s:g} s nélkül. Az MPC-k modellje "
             "névleges marad.", ""]
    lost = []
    for kind, vals, head in (("mass", MASS, "testtömeg-skála"), ("friction", FRICTION, "súrlódási tényező")):
        lines += [f"## {head}", "", f"| {head} | " + " | ".join(lbl for _, lbl in ctls) + " |", "|---|" + "---|" * len(ctls)]
        for v in vals:
            cells = []
            for c, lbl in ctls:
                r = res[(c, kind, v)]
                cells.append(f"{r[0]:.2f} / {r[1]:.2f}" if r else "–")
                if r and r[2]:
                    lost.append(f"{lbl}, {head} {v:g}: {', '.join(r[2])}")
            lines.append(f"| {v:g} | " + " | ".join(cells) + " |")
        lines.append("")
    if lost:
        lines += ["Elveszett futások:", ""] + [f"- {x}" for x in lost] + [""]
    text = "\n".join(lines) + "\n"
    print(text)
    if args.out:
        with open(args.out, "w") as f:
            f.write(text)
    if args.fig_dir:
        figure(res, ctls, args.fig_dir)


def figure(res, ctls, fig_dir):
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.labelcolor": INK2,
                         "figure.facecolor": SURF, "legend.frameon": False})
    fig, axs = plt.subplots(1, 2, figsize=(10, 4), sharey=True)
    for ax, (kind, vals, xlabel) in zip(axs, (("mass", MASS, "body mass scale"),
                                              ("friction", FRICTION, "roller friction coefficient"))):
        setup_axes(ax)
        lo, hi = RL_RANGE[kind]
        ax.axvspan(lo, hi, color="#2a78d6", alpha=0.08, lw=0)
        ax.text((lo + hi) / 2, 0.02, "RL training range", color=INK2, fontsize=8, ha="center", va="bottom",
                transform=ax.get_xaxis_transform())
        for c, lbl in ctls:
            y = [res[(c, kind, v)][0] if res[(c, kind, v)] else np.nan for v in vals]
            ax.plot(vals, y, color=STYLE.get(c, (INK2, "-"))[0], ls="none", marker=MARKER.get(c, "x"), ms=9, mew=2.2,
                    label=lbl)
        ax.set_xticks(vals)
        ax.set_xlabel(xlabel)
    axs[0].set_ylim(0, 1.06 * axs[0].get_ylim()[1])  # once, the axis is shared; room for the top markers
    axs[0].set_ylabel("position error RMSE [mm]")
    axs[-1].legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), labelcolor=INK2)
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(fig_dir, f"robustness.{ext}"), dpi=200)
    plt.close(fig)


if __name__ == "__main__":
    main()
