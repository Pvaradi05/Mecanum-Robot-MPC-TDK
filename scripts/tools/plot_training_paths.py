"""Thesis figure: one example of each training path family (gen_training_trajectories.py --kind smooth / tight /
polygon), side by side, each panel on its own scale (equal aspect), the start (dot) and the direction of travel
(arrow), the length and the lap time at 0.1 m/s in the title.

    python scripts/tools/plot_training_paths.py --out thesis_media/figures/training_paths
"""

import argparse
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
from report_accuracy import INK, INK2, SURF, setup_axes  # noqa: E402

REFS = os.path.join(os.path.dirname(__file__), "..", "..", "source", "mecanum_tracking_ws", "mecanum_tracking_ws",
                    "tasks", "manager_based", "mecanum_tracking", "refs")
DEFAULT = ("smooth=train_own/train_000_fixed", "tight=train_own_sharp/sharp_018_tight_fixed",
           "polygon=train_own_sharp/sharp_008_polygon_fixed")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--paths", nargs="+", default=list(DEFAULT), metavar="LABEL=SET/FILE", help="refs/SET/FILE.csv")
    ap.add_argument("--out", required=True, help="output path without extension (.png and .pdf)")
    args = ap.parse_args()

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.labelcolor": INK2,
                         "figure.facecolor": SURF})
    fig, axs = plt.subplots(1, len(args.paths), figsize=(10, 3.8))
    for ax, spec in zip(np.atleast_1d(axs), args.paths):
        label, name = spec.split("=", 1)
        t = np.loadtxt(os.path.join(REFS, name + ".csv"), delimiter=",", skiprows=1)
        x, y = t[:, 1], t[:, 2]
        setup_axes(ax)
        ax.plot(x, y, color=INK, lw=1.8)
        ax.plot(x[0], y[0], "o", color=INK, ms=6)
        k = max(len(x) // 15, 2)  # arrow a bit after the start: the direction of travel
        ax.annotate("", xy=(x[k], y[k]), xytext=(x[k // 2], y[k // 2]),
                    arrowprops=dict(arrowstyle="-|>", color=INK, lw=1.2, mutation_scale=14))
        ax.set_aspect("equal", adjustable="datalim")
        ax.margins(0.08)
        length = np.sum(np.hypot(np.diff(x), np.diff(y)))
        ax.set_title(f"{label}: {length:.1f} m, {t[-1, 0]:.0f} s", color=INK2, fontsize=11, loc="left")
        ax.set_xlabel("x [m]")
    np.atleast_1d(axs)[0].set_ylabel("y [m]")
    fig.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    for ext in ("png", "pdf"):
        fig.savefig(f"{args.out}.{ext}", dpi=200)
    plt.close(fig)
    print(f"[paths] {args.out}.{{png,pdf}}")


if __name__ == "__main__":
    main()
