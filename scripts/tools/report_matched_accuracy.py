"""Accuracy and torques of the RL with the NMPC's weight ratios (torque_matched_seed0) against the NMPC, at 0.10 and
0.12 m/s on five paths (logs/runs/eval_matched_accuracy.sh), with the metrics of tools/report_accuracy.py: the position
error split along the reference velocity into the along-path error (lag, positive = behind the reference point) and the
cross-path error (deviation, positive = left), samples until the end of the reference motion, without the 1 s after a
corner and the standing reference; the torques are the commanded wheel torques of the same samples.

Figures: tangent_normal.{png,pdf} (Hungarian, as the presentation's slides: the RMSE of the along- and the cross-path
error against the reference speed, the mean of the five paths), torque_cdf / torque_pdf (as the final evaluation's). Table: per path the RMSE, mean and maximum of both components and the torque statistics.

    python scripts/tools/report_matched_accuracy.py --eval_dir logs/eval/matched_accuracy \
        --fig_dir logs/eval/matched_accuracy --out logs/eval/matched_accuracy_table.md
"""

import argparse
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
import metrics  # noqa: E402
import report_accuracy as ra  # noqa: E402

ra.SPEEDS = (("100", 0.10), ("120", 0.12))
PATHS = {"shapes_circle": "circle", "shapes_figure8": "figure eight", "shapes_sharp_square": "sharp square",
         "corners_straight_turn": "straight + turn", "dynamic_rose": "rose"}
CTLS = [("nmpc", "NMPC"), ("rl", "RL (NMPC-súlyarányok)")]


def series(eval_dir, ctl, sp, corner_s):
    """{path: {lag, dev, pos, head}} signed samples [mm, deg] of the kept steps."""
    out = {}
    for p in PATHS:
        f = os.path.join(eval_dir, f"{ctl}_s{sp}", p + ".csv")
        if os.path.exists(f):
            ser, _ = ra.run_series(metrics.load_log(f), corner_s)
            out[p] = {k: ser[k] for k in ("lag", "dev", "pos", "head")}
    return out


def tangent_normal(raw, fig_dir):
    """The RMSE of the along-path (lag) and the cross-path (deviation) error against the reference speed, the mean of
    the five paths' RMSE, one marker per controller and speed (Hungarian labels, as the presentation's slides)."""
    panels = (("lag", "Lemaradás"), ("dev", "Keresztirányú eltérés"))
    speeds = [v for _, v in ra.SPEEDS]
    fig, axs = plt.subplots(1, len(panels), figsize=(9, 3.8))
    for ax, (key, title) in zip(axs, panels):
        ra.setup_axes(ax)
        for c, lbl in CTLS:
            y = [np.mean([np.sqrt(np.mean(raw[(c, sp)][p][key] ** 2)) for p in PATHS]) for sp, _ in ra.SPEEDS]
            ax.plot(speeds, y, ls="none", marker="x", ms=11, mew=2.6, color=ra.STYLE[c][0], label=lbl)
        ax.set_title(title, color=ra.INK, fontsize=12, fontweight="bold")
        ax.set_xticks(speeds)
        ax.set_xticklabels([f"{v:.2f}" for v in speeds])
        ax.set_xlim(speeds[0] - 0.006, speeds[-1] + 0.006)
        ax.set_ylim(0, 1.12 * ax.get_ylim()[1])
        ax.set_xlabel("Referenciasebesség [m/s]")
        ax.set_ylabel("RMSE [mm]")
    axs[-1].legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), labelcolor=ra.INK2)
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(fig_dir, f"tangent_normal.{ext}"), dpi=200)
    plt.close(fig)


def table(raw, data, path):
    def f(x, d=2):
        return f"{x:.{d}f}"

    out = ["# Az NMPC-arányú RL és az NMPC pontossága és nyomatéka", "",
           "`logs/runs/eval_matched_accuracy.sh`, `tools/report_matched_accuracy.py`: a 2. végső kiértékelés protokollja "
           "(a pályán indulva, megfigyelési zajjal, fix irány), 0.10 és 0.12 m/s, öt pálya; az RL a `torque_matched_seed0` "
           "(a jutalom helyi súlyarányai az NMPC Q/R-jéé), az NMPC futásai a végső kiértékelésből. A pozícióhiba a "
           "referenciasebesség irányában felbontva: pálya menti (lag, + = lemarad) és merőleges (deviation, + = balra); "
           "a sarkok utáni 1 s és az álló referencia nélkül.", ""]
    for sp, v in ra.SPEEDS:
        out += [f"## {v:.2f} m/s", "",
                "| pálya | szabályzó | pozíció RMSE [mm] | lag RMSE [mm] | lag átlag [mm] | lag max [mm] | deviation RMSE "
                "[mm] | deviation átlag [mm] | deviation max [mm] | irány RMSE [°] |",
                "|---|---|---|---|---|---|---|---|---|---|"]
        for p, name in list(PATHS.items()) + [("_mean", "**átlag (5 pálya)**")]:
            for c, lbl in CTLS:
                if p == "_mean":
                    vals = [raw[(c, sp)][q] for q in PATHS]
                    rm = lambda k: np.mean([np.sqrt(np.mean(d[k] ** 2)) for d in vals])  # noqa: E731
                    mean = lambda k: np.mean([np.mean(d[k]) for d in vals])  # noqa: E731
                    mx = lambda k: max(np.abs(d[k]).max() for d in vals)  # noqa: E731
                else:
                    d = raw[(c, sp)][p]
                    rm = lambda k: np.sqrt(np.mean(d[k] ** 2))  # noqa: E731
                    mean = lambda k: np.mean(d[k])  # noqa: E731
                    mx = lambda k: np.abs(d[k]).max()  # noqa: E731
                out.append(f"| {name} | {lbl} | {f(rm('pos'))} | {f(rm('lag'))} | {f(mean('lag'))} | {f(mx('lag'))} | "
                           f"{f(rm('dev'))} | {f(mean('dev'))} | {f(mx('dev'))} | {f(rm('head'), 3)} |")
        out.append("")
    out += ["## Nyomaték (a négy kerék abszolút nyomatéka, az öt pálya mintái együtt)", "",
            "| sebesség | szabályzó | medián [mNm] | 95. pc [mNm] | 99. pc [mNm] | max [mNm] | motorgörbe korlátoz "
            "[% lépés] | kerék > 8.06 rad/s [% lépés] |", "|---|---|---|---|---|---|---|---|"]
    for sp, v in ra.SPEEDS:
        for c, lbl in CTLS:
            d = data[(c, sp)]
            q = 1e3 * np.percentile(d["u"], [50, 95, 99])
            out.append(f"| {v:.2f} m/s | {lbl} | {q[0]:.1f} | {q[1]:.1f} | {q[2]:.1f} | {1e3 * d['u'].max():.1f} | "
                       f"{100 * d['lim'].mean():.1f} | {100 * d['over'].mean():.1f} |")
    out.append("")
    with open(path, "w") as fh:
        fh.write("\n".join(out))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--eval_dir", required=True)
    ap.add_argument("--fig_dir", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--corner_s", type=float, default=1.0)
    args = ap.parse_args()
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.labelcolor": ra.INK2,
                         "figure.facecolor": ra.SURF, "legend.frameon": False})
    data = {(c, sp): ra.load(args.eval_dir, c, sp, args.corner_s) for c, _ in CTLS for sp, _ in ra.SPEEDS}
    raw = {(c, sp): series(args.eval_dir, c, sp, args.corner_s) for c, _ in CTLS for sp, _ in ra.SPEEDS}
    missing = [(c, sp, p) for (c, sp), d in raw.items() for p in PATHS if p not in d]
    if missing:
        raise SystemExit(f"missing runs: {missing}")
    os.makedirs(args.fig_dir, exist_ok=True)
    tangent_normal(raw, args.fig_dir)
    ra.torque_cdf(data, CTLS, args.fig_dir)
    ra.torque_pdf(data, CTLS, args.fig_dir)
    table(raw, data, args.out)
    print(f"figures -> {args.fig_dir}/{{tangent_normal,torque_cdf,torque_pdf}}.{{png,pdf}}, table -> {args.out}")


if __name__ == "__main__":
    main()
