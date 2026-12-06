"""Recovery video: several controllers from the same large initial error, side by side (raw Isaac frames of
play_shapes.py --raw_dir --start_offset), with live plots of all runs below: the distance from the reference point and
the heading error, the settling bands and each run's settling moment (tools/metrics.py settling_time: 1 cm and 5 deg
held for 2 s, from the clip's own log). A title card first, the last frame held at the end; with several --shape one
such episode per shape, one after the other. Pure numpy / matplotlib / imageio, no Isaac Lab.

Frame j of <raw>/<shape>.mp4 shows the state of row j of <raw>/<shape>.csv (eval_tracking.py's log format).

    python scripts/tools/compose_recovery_video.py --raw logs/videos/raw/recovery/ltv logs/videos/raw/recovery/nmpc \
        logs/videos/raw/recovery/rl --who "LTV-MPC=linearizált" "NMPC=nemlineáris" "RL=±180°-on tanítva" \
        --title "Visszatérés 100 cm-ről, 120°-os irányhibával" --out logs/videos/recovery_100cm_120deg.mp4
"""

import argparse
import os
import sys

import imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
import metrics  # noqa: E402
from compose_offset_video import (AXIS, GRID, INK, INK2, LEGEND, MUTED, SURF, errors, hex_rgb, overlay,  # noqa: E402
                                  title_card)

# categorical slots 1-3 of the dataviz reference palette, dark steps, in slot order (validated as adjacent pairs);
# the entity keeps its color across the videos: RL = slot 1 (blue), LTV-MPC = slot 2 (orange), NMPC = slot 3 (aqua)
COLORS = {"RL": "#3987e5", "LTV-MPC": "#d95926", "NMPC": "#199e70", "OF-NMPC": "#8e44ad"}
POS_TOL, YAW_TOL = 1.0, 5.0  # [cm], [deg]


class Plots:
    """The distance and heading-error plots; draw(j) shows rows 0..j of every run."""

    def __init__(self, logs, names, settle, width, height, t_total):
        plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 13, "axes.edgecolor": AXIS,
                             "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
                             "axes.facecolor": SURF, "figure.facecolor": SURF, "legend.frameon": False,
                             "legend.labelcolor": INK2})
        self.t, self.names, self.settle = logs[0]["t"], names, settle
        self.err = [errors(log) for log in logs]
        self.fig = plt.figure(figsize=(width / 100, height / 100), dpi=100)
        self.t_txt = self.fig.text(0.965, 0.95, "", color=INK, fontsize=22, fontweight="bold", va="top", ha="right")
        self.sub = self.fig.text(0.035, 0.95, "", color=INK, fontsize=16, fontweight="bold", va="top")
        self.fig.text(0.035, 0.865, f"beállás: a pozícióhiba < {POS_TOL:g} cm és az irányhiba < {YAW_TOL:g}° marad "
                      "legalább 2 s-ig (pont a görbén)", color=MUTED, fontsize=12, va="top")
        self.ax, self.lines, self.dots = [], [], []
        self.specs = [("Távolság a referenciaponttól", "cm", POS_TOL, f"{POS_TOL:g} cm"),
                      ("Irányhiba", "fok", YAW_TOL, f"{YAW_TOL:g}°")]
        for k, (name, unit, tol, tol_lbl) in enumerate(self.specs):
            ax = self.fig.add_axes([0.06 + k * 0.49, 0.13, 0.42, 0.58])
            ax.set_xlim(0, t_total)
            ax.set_ylim(0, 1.08 * max(err[k].max() for err in self.err))
            ax.grid(True, color=GRID, lw=0.8)
            ax.tick_params(length=0)
            for side in ("top", "right"):
                ax.spines[side].set_visible(False)
            ax.set_xlabel("idő [s]")
            ax.set_ylabel(unit)
            ax.set_title(name, color=INK2, fontsize=14, loc="left")
            ax.axhline(tol, color=MUTED, lw=1.2, ls=(0, (4, 3)))
            ax.text(t_total, tol, f" {tol_lbl}", color=MUTED, fontsize=11, va="bottom", ha="right")
            ln = [ax.plot([], [], color=COLORS[n], lw=2, label=n)[0] for n in names]
            ax.legend(handles=ln, ncol=len(names), **LEGEND)
            self.dots.append([ax.plot([], [], "o", ms=9, color=COLORS[n], mec=SURF, mew=2, zorder=5)[0] for n in names])
            self.ax.append(ax)
            self.lines.append(ln)
        self.cursor = [ax.axvline(0.0, color=MUTED, lw=1) for ax in self.ax]

    def draw(self, j):
        t = self.t[: j + 1]
        self.t_txt.set_text(f"t = {self.t[j]:4.2f} s")
        dt = self.t[1] - self.t[0]
        for k in range(2):
            for i in range(len(self.names)):
                self.lines[k][i].set_data(t, self.err[i][k][: j + 1])
                js = int(round(self.settle[i] / dt)) if np.isfinite(self.settle[i]) else None
                if js is not None and js <= j:
                    self.dots[k][i].set_data([self.t[js]], [self.err[i][k][js]])
            self.cursor[k].set_xdata([self.t[j]])
        self.sub.set_text("beállás:  " + "  ·  ".join(
            f"{n} {self.settle[i]:.2f} s" if self.t[j] >= self.settle[i] else f"{n} —" for i, n in enumerate(self.names)))
        self.fig.canvas.draw()
        return np.asarray(self.fig.canvas.buffer_rgba())[..., :3].copy()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--raw", nargs="+", required=True, help="play_shapes.py --raw_dir of each controller")
    ap.add_argument("--who", nargs="+", required=True, metavar="NAME=DESCRIPTION", help="one per --raw, NAME in COLORS")
    ap.add_argument("--shape", nargs="+", default=["circle"], help="several: one episode per shape, in this order")
    ap.add_argument("--title", required=True)
    ap.add_argument("--subtitle", nargs="+", default=[""], help="one per --shape, or one for all; '|' breaks lines")
    ap.add_argument("--out", required=True)
    ap.add_argument("--title_s", type=float, default=2.5)
    ap.add_argument("--hold_s", type=float, default=3.0)
    ap.add_argument("--plot_height", type=int, default=420)
    args = ap.parse_args()

    whos = [w.split("=", 1) for w in args.who]
    names = [n for n, _ in whos]
    subtitles = args.subtitle if len(args.subtitle) == len(args.shape) else args.subtitle[:1] * len(args.shape)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    writer = None
    for shape, subtitle in zip(args.shape, subtitles):  # one episode per shape: title card, the run, the last frame held
        logs = [metrics.load_log(os.path.join(r, f"{shape}.csv")) for r in args.raw]
        readers = [imageio.get_reader(os.path.join(r, f"{shape}.mp4")) for r in args.raw]
        n = min(min(rd.count_frames() for rd in readers), min(len(log["t"]) for log in logs))
        settle = [metrics.settling_time(log, pos_tol=POS_TOL / 100, yaw_tol=np.radians(YAW_TOL))[0] for log in logs]
        dt = logs[0]["t"][1] - logs[0]["t"][0]
        fps = 1.0 / dt
        errs = [errors(log) for log in logs]
        width = sum(rd.get_meta_data()["size"][0] for rd in readers)
        plots = Plots(logs, names, settle, width, args.plot_height, (n - 1) * dt)
        writer = writer or imageio.get_writer(args.out, fps=fps, codec="libx264", quality=8, macro_block_size=8)
        for j, raw in zip(range(n), zip(*readers)):
            top = np.concatenate([overlay(raw[i], whos[i], hex_rgb(COLORS[names[i]]), (errs[i][0][j], errs[i][1][j]),
                                          legend=(i == 0)) for i in range(len(raw))], axis=1)
            frame = np.concatenate([top, plots.draw(j)], axis=0)
            if j == 0:
                card = title_card(frame, [(args.title, 0, (255, 255, 255))]
                                  + [(s, 1, (225, 225, 220)) for s in subtitle.split("|") if s])
                for _ in range(round(args.title_s * fps)):
                    writer.append_data(card)
            writer.append_data(frame)
        for _ in range(round(args.hold_s * fps)):
            writer.append_data(frame)
        plt.close(plots.fig)
        for rd in readers:
            rd.close()
        print(f"[compose] {shape}: {n} frames; settling " + ", ".join(f"{w} {s:.2f} s" for w, s in zip(names, settle)))
    writer.close()
    print(f"[compose] {args.out}")


if __name__ == "__main__":
    main()
