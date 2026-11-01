"""Accuracy video: several controllers on the same path, starting on it, side by side (raw Isaac frames of
play_shapes.py --raw_dir, the travelled path painted over the reference). Below each a zoom at true scale: +-zoom_mm
around the current reference point, the reference, the travelled path, the robot and the reference point, with the
position error split into lag and cross-track as in tools/report_accuracy.py. At the bottom the position error of all
runs over time and the running RMSE as in the accuracy evaluation (report_accuracy.run_series: until the end of the
reference motion, without the samples within --corner_s after a corner). One episode per shape: a title card, the run,
the last frame held. Pure numpy / matplotlib / imageio, no Isaac Lab.

Frame j of <raw>/<shape>.mp4 shows the state of row j of <raw>/<shape>.csv (eval_tracking.py's log format).

    python scripts/tools/compose_accuracy_video.py --raw logs/videos/raw/accuracy_s120/ltv \
        logs/videos/raw/accuracy_s120/nmpc logs/videos/raw/accuracy_s120/rl --who "LTV-MPC=linearizált" \
        "NMPC=nemlineáris" "RL=tanított" --shape shapes_figure8 dynamic_rose --title "Pályakövetés, 0.12 m/s" \
        --out logs/videos/accuracy_s120.mp4
"""

import argparse
import os
import sys

import imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
import metrics  # noqa: E402
from compose_offset_video import AXIS, GRID, INK, INK2, LEGEND, MUTED, SURF, errors, hex_rgb, overlay, title_card  # noqa: E402
from compose_recovery_video import COLORS  # noqa: E402
from report_accuracy import run_series  # noqa: E402

# the colors of the painted scene (the overlay legend): reference, travelled path, current reference point
REF_C, TRAIL_C, POINT_C = "#1ed741", "#ff5a00", "#e61919"


def path_errors(log):
    """Lag (robot behind: +) and cross-track (left of the path: +) error [mm] per row, along the reference velocity
    as in report_accuracy.run_series; NaN where the reference stands still."""
    vx, vy = log["vx_ref"], log["vy_ref"]
    phi = np.arctan2(vy, vx)
    c, s = np.cos(phi), np.sin(phi)
    ex, ey = log["x"] - log["x_ref"], log["y"] - log["y_ref"]
    lag, dev = -(c * ex + s * ey) * 1e3, (-s * ex + c * ey) * 1e3
    still = np.hypot(vx, vy) <= 1e-3
    lag[still] = dev[still] = np.nan
    return lag, dev


class Below:
    """The zooms (one per run) and the position-error plot under the camera frames; draw(j) shows rows 0..j."""

    def __init__(self, logs, names, width, height, zoom_mm, corner_s):
        plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 13, "axes.edgecolor": AXIS,
                             "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
                             "axes.facecolor": SURF, "figure.facecolor": SURF, "legend.frameon": False,
                             "legend.labelcolor": INK2})
        self.logs, self.names, self.t = logs, names, logs[0]["t"]
        self.e = [1e3 * np.hypot(lg["x"] - lg["x_ref"], lg["y"] - lg["y_ref"]) for lg in logs]
        self.split = [path_errors(lg) for lg in logs]
        masks = [run_series(lg, corner_s)[1] for lg in logs]
        self.cum = [(np.cumsum(np.where(m, e ** 2, 0.0)), np.cumsum(m)) for e, m in zip(self.e, masks)]
        self.corner_s = corner_s
        fx, fy = (lambda x: x / width), (lambda y: y / height)
        self.fig = plt.figure(figsize=(width / 100, height / 100), dpi=100)

        # zooms: world axes as the camera (x right, y away), true scale, ticks in mm from the reference point
        self.fig.text(fx(30), fy(height - 10), f"Nagyítás, valós lépték: ±{zoom_mm:g} mm a referenciapont körül",
                      color=INK, fontsize=16, fontweight="bold", va="top")
        self.t_txt = self.fig.text(fx(width - 30), fy(height - 10), "", color=INK, fontsize=22, fontweight="bold",
                                   va="top", ha="right")
        handles = [Line2D([], [], color=REF_C, lw=3), Line2D([], [], color=TRAIL_C, lw=2),
                   Line2D([], [], ls="", marker="o", ms=9, color=TRAIL_C, mec=INK, mew=1.5),
                   Line2D([], [], ls="", marker="o", ms=9, color=POINT_C)]
        self.fig.legend(handles, ["referencia pálya", "megtett út", "robot", "aktuális ref. pont"], ncol=4,
                        loc="upper left", bbox_to_anchor=(fx(24), fy(height - 36)), fontsize=12, handlelength=1.6)
        n = len(logs)
        self.h = zoom_mm / 1e3
        self.zoom, self.trail, self.robot, self.point, self.ztxt, self.hx = [], [], [], [], [], []
        for i, (lg, name) in enumerate(zip(logs, names)):
            x0, w, y0, h = i * width / n + 55, width / n - 85, 350, 250
            ax = self.fig.add_axes([fx(x0), fy(y0), fx(w), fy(h)])
            ax.grid(True, color=GRID, lw=0.8)
            ax.tick_params(length=0, labelsize=10)
            ax.set_title(name, color=INK2, fontsize=13, fontweight="bold", loc="left", pad=6)
            self.ztxt.append(ax.text(1.0, 1.0, "", color=INK, fontsize=12, ha="right", va="bottom",
                                     transform=ax.transAxes))
            ax.plot(lg["x_ref"], lg["y_ref"], color=REF_C, lw=3, solid_capstyle="round")
            self.trail.append(ax.plot([], [], color=TRAIL_C, lw=2)[0])
            self.robot.append(ax.plot([], [], "o", ms=10, color=TRAIL_C, mec=INK, mew=1.5, zorder=5)[0])
            self.point.append(ax.plot([], [], "o", ms=9, color=POINT_C, zorder=6)[0])
            self.zoom.append(ax)
            self.hx.append(self.h * w / h)

        # position error over time, with the samples the RMSE leaves out shaded
        self.head = self.fig.text(fx(30), fy(303), "", color=INK, fontsize=14, fontweight="bold", va="top")
        ax = self.fig.add_axes([fx(70), fy(48), fx(width - 110), fy(200)])
        ax.set_xlim(0, self.t[-1])
        ax.set_ylim(0, 1.15 * max(e.max() for e in self.e))
        ax.grid(True, color=GRID, lw=0.8)
        ax.tick_params(length=0)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        ax.set_xlabel("idő [s]")
        ax.set_ylabel("mm")
        ax.fill_between(self.t, 0, 1, where=~masks[0], transform=ax.get_xaxis_transform(), color=MUTED, alpha=0.15,
                        lw=0, step="mid")
        self.lines = [ax.plot([], [], color=COLORS[nm], lw=2, label=nm)[0] for nm in names]
        ax.legend(handles=self.lines, ncol=n, **LEGEND)
        self.cursor = ax.axvline(0.0, color=MUTED, lw=1)

    def draw(self, j):
        self.t_txt.set_text(f"t = {self.t[j]:5.2f} s")
        offs = np.arange(-50, 51, 5)
        for i, lg in enumerate(self.logs):
            ax, cx, cy = self.zoom[i], lg["x_ref"][j], lg["y_ref"][j]
            ox, oy = offs[np.abs(offs) <= 1e3 * self.hx[i]], offs[np.abs(offs) <= 1e3 * self.h]
            ax.set_xlim(cx - self.hx[i], cx + self.hx[i])
            ax.set_ylim(cy - self.h, cy + self.h)
            ax.set_xticks(cx + ox / 1e3, [f"{v:d}" for v in ox])
            ax.set_yticks(cy + oy / 1e3, [f"{v:d}" for v in oy])
            self.trail[i].set_data(lg["x"][: j + 1], lg["y"][: j + 1])
            self.robot[i].set_data([lg["x"][j]], [lg["y"][j]])
            self.point[i].set_data([cx], [cy])
            lag, dev = self.split[i][0][j], self.split[i][1][j]
            self.ztxt[i].set_text(f"{self.e[i][j]:.1f} mm" + (f"  (lemaradás {lag:+.1f} · oldalirányú {dev:+.1f})"
                                                                if np.isfinite(lag) else ""))
            self.lines[i].set_data(self.t[: j + 1], self.e[i][: j + 1])
        rmse = [np.sqrt(s[j] / k[j]) if k[j] else np.nan for s, k in self.cum]
        self.head.set_text(f"Pozícióhiba · RMSE eddig (szürke: kihagyva, a sarkok utáni {self.corner_s:g} s):  "
                           + "  ·  ".join(f"{nm} {r:.2f} mm" if np.isfinite(r) else f"{nm} —"
                                          for nm, r in zip(self.names, rmse)))
        self.cursor.set_xdata([self.t[j]])
        self.fig.canvas.draw()
        return np.asarray(self.fig.canvas.buffer_rgba())[..., :3].copy()

    def final_rmse(self):
        return [np.sqrt(s[-1] / k[-1]) for s, k in self.cum]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--raw", nargs="+", required=True, help="play_shapes.py --raw_dir of each controller")
    ap.add_argument("--who", nargs="+", required=True, metavar="NAME=DESCRIPTION", help="one per --raw, NAME in COLORS")
    ap.add_argument("--shape", nargs="+", required=True, help="one episode per shape, in this order")
    ap.add_argument("--title", required=True)
    ap.add_argument("--subtitle", nargs="+", default=[""], help="one per --shape, or one for all; '|' breaks lines")
    ap.add_argument("--out", required=True)
    ap.add_argument("--zoom_mm", type=float, default=10.0, help="half height of the zooms [mm]")
    ap.add_argument("--corner_s", type=float, default=1.0)
    ap.add_argument("--title_s", type=float, default=2.5)
    ap.add_argument("--hold_s", type=float, default=2.0)
    ap.add_argument("--below_height", type=int, default=704)
    args = ap.parse_args()

    whos = [w.split("=", 1) for w in args.who]
    names = [n for n, _ in whos]
    subtitles = args.subtitle if len(args.subtitle) == len(args.shape) else args.subtitle[:1] * len(args.shape)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    writer = None
    for shape, subtitle in zip(args.shape, subtitles):
        logs = [metrics.load_log(os.path.join(r, f"{shape}.csv")) for r in args.raw]
        readers = [imageio.get_reader(os.path.join(r, f"{shape}.mp4")) for r in args.raw]
        n = min(min(rd.count_frames() for rd in readers), min(len(log["t"]) for log in logs))
        logs = [{k: v[:n] for k, v in log.items()} for log in logs]
        fps = 1.0 / (logs[0]["t"][1] - logs[0]["t"][0])
        errs = [errors(log) for log in logs]
        width = sum(rd.get_meta_data()["size"][0] for rd in readers)
        below = Below(logs, names, width, args.below_height, args.zoom_mm, args.corner_s)
        writer = writer or imageio.get_writer(args.out, fps=fps, codec="libx264", quality=8, macro_block_size=8)
        for j, raw in zip(range(n), zip(*readers)):
            top = np.concatenate([overlay(raw[i], whos[i], hex_rgb(COLORS[names[i]]), (errs[i][0][j], errs[i][1][j]),
                                          legend=(i == 0), mm=True) for i in range(len(raw))], axis=1)
            frame = np.concatenate([top, below.draw(j)], axis=0)
            if j == 0:
                card = title_card(frame, [(args.title, 0, (255, 255, 255))]
                                  + [(s, 1, (225, 225, 220)) for s in subtitle.split("|") if s])
                for _ in range(round(args.title_s * fps)):
                    writer.append_data(card)
            writer.append_data(frame)
        for _ in range(round(args.hold_s * fps)):
            writer.append_data(frame)
        plt.close(below.fig)
        for rd in readers:
            rd.close()
        print(f"[compose] {shape}: {n} frames; position RMSE " + ", ".join(
            f"{w} {r:.2f} mm" for w, r in zip(names, below.final_rmse())))
    writer.close()
    print(f"[compose] {args.out}")


if __name__ == "__main__":
    main()
