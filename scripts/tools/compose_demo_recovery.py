"""Presentation demo: several controllers recovering from the same large initial error, ONE AFTER THE OTHER (raw Isaac
frames of play_shapes.py --raw_dir --start_offset, e.g. with --robot_color and --heading_arrows), each with a short still
of its start, then the run at --speed until --after_s past its settling (or --show_s seconds), its last frame held.
Overlay: the controller, the live distance from the reference point and heading error, the settling moment
(tools/metrics.py settling_time: 1 cm and 5 deg held for 2 s, from the clip's own log), a legend. Pure numpy / PIL /
imageio, no Isaac Lab.

Frame j of <raw>/<shape>.mp4 shows the state of row j of <raw>/<shape>.csv (eval_tracking.py's log format).

    python scripts/tools/compose_demo_recovery.py --raw $RAW/rl $RAW/nmpc $RAW/ltv --shape figure8 \
        --who "RL=megerősítéses tanulás" "NMPC=nemlineáris prediktív szabályozó" "LTV-MPC=linearizált prediktív szabályozó" \
        --title "Visszatérés 100 cm-ről, 135°-os irányhibával" --out logs/videos/demo_recovery_100cm_135deg.mp4
"""

import argparse
import os
import sys

import imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(__file__))
import metrics  # noqa: E402

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
# the controllers keep their colours of the thesis videos (tools/compose_recovery_video.py)
COLORS = {"RL": (57, 135, 229), "LTV-MPC": (217, 89, 38), "NMPC": (25, 158, 112), "OF-NMPC": (142, 68, 173)}
POS_TOL, YAW_TOL, HOLD = 0.01, 5.0, 2.0  # [m], [deg], [s]
LEGEND = [("arrow", (242, 242, 242), "a robot iránya"), ("arrow", (230, 30, 30), "a referencia iránya"),
          ("line", (30, 215, 100), "referenciapálya"), ("line", (255, 140, 0), "megtett út")]


class Overlay:
    def __init__(self, h):
        self.h = h
        self.big = ImageFont.truetype(FONT_BOLD, h // 15)
        self.mid = ImageFont.truetype(FONT, h // 34)
        self.num = ImageFont.truetype(FONT_BOLD, h // 30)
        self.small = ImageFont.truetype(FONT, h // 42)
        self.pad = h // 54

    def box(self, draw, xy, alpha=150):
        draw.rounded_rectangle(xy, radius=self.pad, fill=(0, 0, 0, alpha))

    def __call__(self, frame, name, sub, rows, done, k_of_n, title):
        img = Image.fromarray(frame)
        d = ImageDraw.Draw(img, "RGBA")
        p, w_img = self.pad, img.width
        color = COLORS.get(name, (240, 240, 240))
        # top left: the controller and the live errors
        lines = [(r, self.num) for r in rows]
        w = max([d.textlength(name, font=self.big), d.textlength(sub, font=self.mid)]
                + [d.textlength(r, font=f) for r, f in lines] + ([d.textlength(done, font=self.num)] if done else []))
        y_end = 2 * p + self.big.size + p + self.mid.size + p + len(lines) * (self.num.size + p // 2) \
            + ((self.num.size + p // 2) if done else 0) + p
        self.box(d, (p, p, 4 * p + w + p, y_end))
        d.rectangle((p, p + p, p + p // 2, y_end - p), fill=color)
        x = 3 * p
        d.text((x, 2 * p - self.big.size // 8), name, font=self.big, fill=color)
        y = 2 * p + self.big.size + p
        d.text((x, y), sub, font=self.mid, fill=(225, 225, 225))
        y += self.mid.size + p
        for r, f in lines:
            d.text((x, y), r, font=f, fill=(245, 245, 245))
            y += f.size + p // 2
        if done:
            d.text((x, y), done, font=self.num, fill=(120, 230, 140))
        # top right: which run
        tw = d.textlength(k_of_n, font=self.num)
        self.box(d, (w_img - 4 * p - tw, p, w_img - p, 3 * p + self.num.size))
        d.text((w_img - 2.5 * p - tw, 2 * p - 2), k_of_n, font=self.num, fill=(245, 245, 245))
        # bottom left: the scenario
        tw = d.textlength(title, font=self.mid)
        self.box(d, (p, self.h - 3 * p - self.mid.size, 3 * p + tw, self.h - p))
        d.text((2 * p, self.h - 2 * p - self.mid.size), title, font=self.mid, fill=(240, 240, 240))
        # bottom right: legend
        sw = 3 * self.small.size
        lw = max(d.textlength(t, font=self.small) for _, _, t in LEGEND)
        x0 = w_img - p - (3 * p + sw + lw)
        y0 = self.h - p - (2 * p + len(LEGEND) * (self.small.size + p // 2))
        self.box(d, (x0, y0, w_img - p, self.h - p), alpha=130)
        y = y0 + p
        for kind, c, t in LEGEND:
            yc = y + self.small.size // 2 + 1
            if kind == "arrow":
                d.line((x0 + p, yc, x0 + p + sw - self.small.size // 2, yc), fill=c, width=max(self.small.size // 4, 2))
                d.polygon([(x0 + p + sw, yc), (x0 + p + sw - self.small.size // 1.6, yc - self.small.size // 2.4),
                           (x0 + p + sw - self.small.size // 1.6, yc + self.small.size // 2.4)], fill=c)
            else:
                d.line((x0 + p, yc, x0 + p + sw, yc), fill=c, width=max(self.small.size // 5, 2))
            d.text((x0 + 2 * p + sw, y), t, font=self.small, fill=(235, 235, 235))
            y += self.small.size + p // 2
        return np.asarray(img)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--raw", nargs="+", required=True, help="play_shapes.py --raw_dir folders, in the order shown")
    ap.add_argument("--shape", default="figure8")
    ap.add_argument("--who", nargs="+", required=True, metavar="NAME=SUBTITLE", help="one per --raw")
    ap.add_argument("--title", required=True, help="the scenario, bottom left (the speed-up is appended)")
    ap.add_argument("--after_s", type=float, default=1.2, help="each run is shown until this long after it settled [s]")
    ap.add_argument("--show_s", type=float, default=None,
                    help="simulated seconds shown per controller instead (also the cap of a run that never settles)")
    ap.add_argument("--hold_s", type=float, default=0.5, help="the last frame of each run held [s of video]")
    ap.add_argument("--speed", type=float, default=1.5, help="playback speed")
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--still_s", type=float, default=0.6, help="still of the start before each run [s of video]")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    if len(args.who) != len(args.raw):
        ap.error("one --who per --raw")

    writer, ov = None, None
    title = f"{args.title}  ·  {args.speed:g}× gyorsítva"
    for n, (raw, who) in enumerate(zip(args.raw, args.who)):
        name, sub = who.split("=", 1)
        log = metrics.load_log(os.path.join(raw, f"{args.shape}.csv"))
        dt = log["t"][1] - log["t"][0]
        e = 100 * np.hypot(log["x"] - log["x_ref"], log["y"] - log["y_ref"])
        de = np.degrees(np.abs(metrics.wrap(log["yaw"] - log["yaw_ref"])))
        t_set = metrics.settling_time(log, POS_TOL, np.radians(YAW_TOL), HOLD)[0]
        lost = bool(np.max(log["failed"]) > 0)
        print(f"[demo-recovery] {name}: settled at {t_set:.2f} s (1 cm, 5 deg, 2 s), lost {lost}, "
              f"start {e[0]:.1f} cm / {de[0]:.1f} deg, max distance {e.max():.1f} cm")
        frames = imageio.get_reader(os.path.join(raw, f"{args.shape}.mp4"))
        n_frames = min(frames.count_frames(), len(e))
        if writer is None:
            h = frames.get_data(0).shape[0]
            ov = Overlay(h)
            os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
            writer = imageio.get_writer(args.out, fps=args.fps, codec="libx264", quality=9, macro_block_size=8)
        step = args.speed / (args.fps * dt)  # rows per output frame
        show = args.show_s if args.show_s or not np.isfinite(t_set) else t_set + args.after_s
        show = min(show or (n_frames - 1) * dt, (n_frames - 1) * dt)
        n_out = int(round(show * args.fps / args.speed))
        for k in range(-round(args.still_s * args.fps), n_out + 1 + round(args.hold_s * args.fps)):
            k = min(k, n_out)
            j = min(int(round(max(k, 0) * step)), n_frames - 1)
            t = j * dt
            rows = [f"távolság: {e[j]:5.1f} cm", f"irányhiba: {de[j]:5.1f}°", f"t = {t:4.1f} s"]
            done = f"beállt: {t_set:.1f} s" if np.isfinite(t_set) and t >= t_set else ""
            writer.append_data(ov(frames.get_data(j), name, sub, rows, done, f"{n + 1}/{len(args.raw)}", title))
    writer.close()
    print(f"[demo-recovery] video -> {args.out}")


if __name__ == "__main__":
    main()
