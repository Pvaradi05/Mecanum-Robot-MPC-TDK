"""Shared helpers of the thesis experiments (HANDOFF_steps1-3.md): paths, run metadata, output folders, figure style.

Pure numpy / matplotlib: importable without Isaac Lab. The model code is the controllers' own (mpc/ package), imported
from the source tree, never reimplemented here.
"""
from __future__ import annotations

import datetime
import json
import os
import platform
import subprocess
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
PKG = os.path.join(ROOT, "source", "mecanum_tracking_ws", "mecanum_tracking_ws")
REFS = os.path.join(PKG, "tasks", "manager_based", "mecanum_tracking", "refs")
URDF = os.path.join(ROOT, "assets", "robots", "own_mecanum", "robot_measured.urdf")
RESULTS = os.path.join(ROOT, "results", "thesis")

if PKG not in sys.path:
    sys.path.insert(0, PKG)

# ---------------------------------------------------------------------------------------------------------------------
# figure style (handoff rule 6): A4 text width, no titles, SI labels "quantity in unit", light grid, Okabe-Ito palette
# ---------------------------------------------------------------------------------------------------------------------
CM = 1 / 2.54
FULL_W = 15.0 * CM
HALF_W = 7.5 * CM
OKABE_ITO = {"blue": "#0072B2", "orange": "#E69F00", "green": "#009E73", "vermillion": "#D55E00",
             "sky": "#56B4E9", "purple": "#CC79A7", "yellow": "#F0E442", "black": "#000000", "grey": "#7F7F7F"}
WHEEL_COLORS = [OKABE_ITO[c] for c in ("blue", "orange", "green", "vermillion")]
"""Wheels 1 (front-left), 2 (front-right), 3 (rear-left), 4 (rear-right): the same colour in every figure."""
MOTION_COLORS = {"forward": OKABE_ITO["blue"], "lateral": OKABE_ITO["vermillion"], "diagonal": OKABE_ITO["green"],
                 "rotation": OKABE_ITO["purple"]}
MODEL_COLORS = {"isaac": OKABE_ITO["black"], "model": OKABE_ITO["blue"], "model_rr": OKABE_ITO["orange"],
                "isaac_kin": OKABE_ITO["grey"], "command": OKABE_ITO["vermillion"]}


def setup_matplotlib():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({
        "font.size": 8, "axes.labelsize": 8, "xtick.labelsize": 8, "ytick.labelsize": 8, "legend.fontsize": 8,
        "font.family": "serif", "mathtext.fontset": "cm", "axes.grid": True, "grid.alpha": 0.3,
        "grid.linewidth": 0.5, "lines.linewidth": 1.0, "axes.linewidth": 0.6, "legend.frameon": False,
        "pdf.fonttype": 42, "ps.fonttype": 42, "savefig.dpi": 200, "figure.constrained_layout.use": True,
    })
    return plt


def save_fig(fig, out_dir, name):
    """<name>.pdf (vector) and <name>.png (preview) in out_dir."""
    os.makedirs(out_dir, exist_ok=True)
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(out_dir, f"{name}.{ext}"))
    return os.path.join(out_dir, f"{name}.pdf")


# ---------------------------------------------------------------------------------------------------------------------
# runs: never overwrite (rule 5), record commit / versions / hardware (rule 8)
# ---------------------------------------------------------------------------------------------------------------------
def run_dir(task: str, tag: str | None = None) -> str:
    """results/thesis/<task>/runs/<timestamp>[_tag]/ (new, never an existing one)."""
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    d = os.path.join(RESULTS, task, "runs", stamp + (f"_{tag}" if tag else ""))
    os.makedirs(d, exist_ok=False)
    return d


def git_info() -> dict:
    def g(*a):
        try:
            return subprocess.check_output(["git", "-C", ROOT, *a], stderr=subprocess.DEVNULL).decode().strip()
        except Exception:
            return None

    return {"commit": g("rev-parse", "HEAD"), "branch": g("rev-parse", "--abbrev-ref", "HEAD"),
            "dirty": bool(g("status", "--porcelain", "--untracked-files=no"))}


def run_metadata(extra: dict | None = None) -> dict:
    import importlib.metadata as md

    vers = {}
    for p in ("isaaclab", "isaacsim", "torch", "numpy", "scipy", "matplotlib", "quadprog", "acados_template"):
        try:
            vers[p] = md.version(p)
        except Exception:
            vers[p] = None
    cpu = None
    try:
        with open("/proc/cpuinfo") as f:
            cpu = next(line.split(":", 1)[1].strip() for line in f if line.startswith("model name"))
    except Exception:
        pass
    gpu = None
    try:
        import torch

        if torch.cuda.is_available():
            gpu = torch.cuda.get_device_name(0)
    except Exception:
        pass
    meta = {"time": datetime.datetime.now().isoformat(timespec="seconds"), "argv": sys.argv, "git": git_info(),
            "versions": vers, "python": platform.python_version(), "host": platform.node(), "cpu": cpu,
            "cpu_count": os.cpu_count(), "gpu": gpu}
    if extra:
        meta.update(extra)
    return meta


def write_json(path, obj):
    def conv(o):
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, (np.floating, np.integer)):
            return o.item()
        raise TypeError(type(o))

    with open(path, "w") as f:
        json.dump(obj, f, indent=2, default=conv)


def load_table(path):
    """A reference table (mpc/tables.py columns t, X, Y, theta, vx, vy, omega, tau_1..4) -> dict of arrays."""
    with open(path) as f:
        header = f.readline().strip().split(",")
    d = np.loadtxt(path, delimiter=",", skiprows=1)
    return {h: d[:, i] for i, h in enumerate(header)}
