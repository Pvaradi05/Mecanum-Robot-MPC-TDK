"""Thesis figure: the position reward terms of a training run over the iterations (TensorBoard Episode_Reward/<term>:
Isaac Lab's episode sum of weight * kernel * dt over the envs that ended in the iteration, divided by the maximum episode
length in s; with weight 1 it is the kernel's time average for a full-length episode, at most 1). The colours are the
ones of plot_pos_kernels.py.

    python scripts/tools/plot_training_rewards.py \
        --run logs/rsl_rl/mecanum_tracking_torque/2026-10-31_14-06-12_torque_turn_seed0 \
        --out thesis_media/figures/training_rewards
"""

import argparse
import glob
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
from plot_pos_kernels import RAMP, sigma_label  # noqa: E402
from report_accuracy import INK2, SURF, setup_axes  # noqa: E402

TERMS = (("track_pos_coarse", 0.25), ("track_pos_fine", 0.05), ("track_pos_precise", 0.007))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", required=True, help="rsl_rl run folder with the events.out.tfevents file")
    ap.add_argument("--out", required=True, help="output path without extension (.png and .pdf)")
    args = ap.parse_args()
    ea = EventAccumulator(glob.glob(os.path.join(args.run, "events.out.tfevents.*"))[0], size_guidance={"scalars": 0})
    ea.Reload()

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.labelcolor": INK2,
                         "figure.facecolor": SURF, "legend.frameon": False})
    fig, ax = plt.subplots(figsize=(8, 3.8))
    setup_axes(ax)
    for (name, std), color in zip(TERMS, RAMP):
        s = ea.Scalars(f"Episode_Reward/{name}")
        ax.plot([e.step for e in s], [e.value for e in s], color=color, lw=2, label=f"{name}, σ = {sigma_label(std)}")
    ax.set_xlim(0, max(e.step for e in s))
    ax.set_ylim(0, 1.05)
    ax.set_xlabel("training iteration")
    ax.set_ylabel("episode reward per second")
    ax.legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), labelcolor=INK2)
    fig.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    for ext in ("png", "pdf"):
        fig.savefig(f"{args.out}.{ext}", dpi=200)
    plt.close(fig)
    print(f"[rewards] {args.out}.{{png,pdf}}")


if __name__ == "__main__":
    main()
