"""Figure of the position reward kernels of a policy (thesis, fig:pos_kernels): exp(-e^2 / std^2) of every
track_pos_exp term in the run's params/env.yaml, over the whole range (cm) and zoomed in (mm).

    python scripts/tools/plot_pos_kernels.py \
        --run logs/rsl_rl/mecanum_tracking_torque/2026-10-31_14-06-12_torque_turn_seed0 --fig_dir thesis_media/figures
"""

import argparse
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
from report_accuracy import INK2, SURF, setup_axes  # noqa: E402

RAMP = ("#86b6ef", "#2a78d6", "#104281")  # blue ramp steps 250 / 450 / 650 (ordinal): the wider kernel the lighter


def sigma_label(std):
    return f"{std * 100:g} cm" if std >= 0.01 else f"{std * 1000:g} mm"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", required=True, help="rsl_rl run folder with params/env.yaml")
    ap.add_argument("--fig_dir", required=True)
    args = ap.parse_args()
    with open(os.path.join(args.run, "params", "env.yaml")) as f:
        rewards = yaml.unsafe_load(f)["rewards"]
    kernels = sorted(((k, v["params"]["std"]) for k, v in rewards.items()
                      if v and v["func"].endswith(":track_pos_exp")), key=lambda kv: -kv[1])
    assert len(kernels) <= len(RAMP), kernels

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.labelcolor": INK2,
                         "figure.facecolor": SURF, "legend.frameon": False})
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.8), sharey=True)
    for ax, (e_max, unit, scale, title) in zip(axs, ((0.6, "cm", 100, "full range"), (0.03, "mm", 1000, "zoom"))):
        setup_axes(ax)
        e = np.linspace(0.0, e_max, 1000)
        for (name, std), color in zip(kernels, RAMP):
            ax.plot(e * scale, np.exp(-(e**2) / std**2), color=color, lw=2, label=f"{name}, σ = {sigma_label(std)}")
        ax.set_xlim(0, e_max * scale)
        ax.set_xlabel(f"position error [{unit}]")
        ax.set_title(title, color=INK2, fontsize=11, loc="left")
    axs[0].set_ylim(0, 1.05)
    axs[0].set_ylabel("reward")
    axs[-1].legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), labelcolor=INK2)
    fig.tight_layout()
    os.makedirs(args.fig_dir, exist_ok=True)
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(args.fig_dir, f"pos_kernels.{ext}"), dpi=200)
    plt.close(fig)
    print(f"[kernels] {kernels} -> {args.fig_dir}/pos_kernels.{{png,pdf}}")


if __name__ == "__main__":
    main()
