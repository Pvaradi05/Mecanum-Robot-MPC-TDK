"""Tracking accuracy and torques (logs/runs/eval_final_accuracy.sh): per reference speed, path type and controller.

Position error split by the direction of the reference velocity into the lag (along the path, positive = behind the
reference point) and the deviation (perpendicular, positive = left of the path): e^2 = e_lag^2 + e_dev^2 at every
step. The velocity error is split the same way. For the total errors, the components, the heading error and the yaw
rate error: the RMSE, the standard deviation over time and the maximum of the absolute value. Samples until the end of
the reference motion (metrics.window), without those within --corner_s after a corner (the direction of the reference
velocity turns by more than 30 deg between two control steps; there the split is undefined) and those where the
reference stands (< 1 mm/s). Per type: the RMSE and the standard deviation averaged over its paths, the maximum the
largest over them.

Torques: the absolute commanded torques of all wheels and steps (same samples), one empirical CDF per controller and
speed (figure), with the reference torques of the paths as a dashed baseline and lines at the traction limit of a
wheel (0.14 Nm) and the torque limit (1.95 Nm); the median, 95th / 99th percentile and maximum, the share of steps in
which the motor curve limited the commanded torque of a wheel and the share in which a wheel ran above the no-load
speed (8.06 rad/s).

    python scripts/tools/report_accuracy.py --eval_dir logs/eval/final_accuracy --controllers "ltv=LTV-MPC" "rl=RL" \
        --out logs/eval/final_accuracy_table.md --fig_dir logs/eval/final_accuracy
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

TYPES = {"sima": ("shapes_circle", "shapes_figure8", "shapes_rounded_square", "corners_smooth"),
         "sarkos": ("shapes_sharp_square", "corners_sharp_square", "corners_straight_turn"),
         "szűk": ("dynamic_circle_small", "dynamic_rose", "dynamic_slalom")}
SPEEDS = (("050", 0.05), ("100", 0.10), ("120", 0.12))
SERIES = (("pos", "pozíció teljes", "mm"), ("lag", "lag", "mm"), ("dev", "deviation", "mm"),
          ("vel", "sebesség teljes", "mm/s"), ("vlag", "sebesség pálya menti", "mm/s"),
          ("vdev", "sebesség merőleges", "mm/s"), ("head", "irány", "°"), ("yaw", "ψ̇", "°/s"))
TRACTION, U_MAX, OMEGA_MAX = 0.14, 1.95, 8.06
FIG_TYPES = {"sima": "smooth", "sarkos": "sharp corners", "szűk": "tight"}  # the figures are for the thesis (English)
# light chart tokens and categorical slots 1-3 of the dataviz reference palette (light steps, in slot order); the
# entity keeps its color across the figures and videos: RL blue, LTV-MPC orange, NMPC aqua; the LTV-MPC with the
# NMPC's weights is the LTV-MPC (orange), dashed
SURF, INK, INK2, MUTED, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#8a8984", "#e6e5e1"
STYLE = {"rl": ("#2a78d6", "-"), "ltv": ("#eb6834", "-"), "nmpc": ("#1baf7a", "-"), "ltv_nmpcw": ("#eb6834", "--")}
MARKER = {"ltv": "+", "ltv_nmpcw": "1"}
"""Marker of the measured points (no line between them: nothing was run in between); x unless listed. The LTV-MPC
+, as it often lies on the NMPC (x): together they read as an asterisk."""


def run_series(lg, corner_s):
    """{series: values over the kept samples} and the kept mask of one run."""
    t = lg["t"]
    vr = np.c_[lg["vx_ref"], lg["vy_ref"]]
    sp = np.hypot(vr[:, 0], vr[:, 1])
    phi = np.arctan2(vr[:, 1], vr[:, 0])
    turn = np.abs(metrics.wrap(np.diff(phi))) > np.radians(30.0)
    corners = np.where(turn & (sp[1:] > 1e-3) & (sp[:-1] > 1e-3))[0] + 1
    near = np.zeros(len(t), dtype=bool)
    for c in corners:
        near |= (t >= t[c]) & (t < t[c] + corner_s)
    m = metrics.window(lg) & ~near & (sp > 1e-3)
    c, s = np.cos(phi), np.sin(phi)
    ex, ey = lg["x"] - lg["x_ref"], lg["y"] - lg["y_ref"]
    evx, evy = lg["vx"] - lg["vx_ref"], lg["vy"] - lg["vy_ref"]
    out = dict(pos=np.hypot(ex, ey) * 1e3, lag=-(c * ex + s * ey) * 1e3, dev=(-s * ex + c * ey) * 1e3,
               vel=np.hypot(evx, evy) * 1e3, vlag=(c * evx + s * evy) * 1e3, vdev=(-s * evx + c * evy) * 1e3,
               head=np.degrees(metrics.wrap(lg["yaw"] - lg["yaw_ref"])), yaw=np.degrees(lg["wz"] - lg["wz_ref"]))
    return {k: v[m] for k, v in out.items()}, m


def stats(x):
    return np.sqrt(np.mean(x ** 2)), np.std(x), np.abs(x).max()


def load(eval_dir, ctl, sp, corner_s):
    """Per path: series stats; pooled: |u|, motor-limited and overspeed flags, and the reference |u_ref| samples."""
    per_path, u_all, lim, over, uref = {}, [], [], [], []
    for f in sorted(glob.glob(os.path.join(eval_dir, f"{ctl}_s{sp}", "*.csv"))):
        name = os.path.basename(f)[:-4]
        lg = metrics.load_log(f)
        ser, m = run_series(lg, corner_s)
        per_path[name] = {k: stats(v) for k, v in ser.items()}
        u = np.stack([lg[f"u_{j}"] for j in range(4)], 1)[m]
        tau = np.stack([lg[f"tau_{j}"] for j in range(4)], 1)[m]
        w = np.stack([lg[f"w_{j}"] for j in range(4)], 1)[m]
        u_all.append(u.ravel())
        lim.append((np.abs(tau - u) > 1e-4).any(1))
        over.append((np.abs(w) > OMEGA_MAX).any(1))
        r = np.genfromtxt(os.path.join(eval_dir, f"refs_s{sp}", name + ".csv"), delimiter=",", names=True)
        uref.append(np.stack([np.interp(lg["t"][m], r["t"], r[f"tau_{j + 1}"]) for j in range(4)], 1).ravel())
    if not per_path:
        return None
    us, urefs = np.concatenate(u_all), np.concatenate(uref)
    return dict(paths=per_path, u=np.abs(us), us=us, lim=np.concatenate(lim), over=np.concatenate(over),
                uref=np.abs(urefs), urefs=urefs)


def type_stats(d, names, key):
    v = [d["paths"][n][key] for n in names if n in d["paths"]]
    return np.mean([x[0] for x in v]), np.mean([x[1] for x in v]), max(x[2] for x in v)


LATEX_TYPES = {"sima": "Smooth", "sarkos": "Sharp corners", "szűk": "Tight"}
LATEX_DIGITS = {"pos": 2, "lag": 2, "dev": 2, "vel": 1, "vlag": 1, "vdev": 1, "head": 2, "yaw": 1}


def latex(data, ctls, path, corner_s):
    """The tables as a standalone LaTeX document (booktabs), for the thesis attachment: per speed the position error,
    the velocity error and the heading / yaw rate error (RMSE, SD, max of each part), the total position RMSE over the
    speeds and the torques."""
    ctls = [(c, lbl) for c, lbl in ctls if any(data[(c, sp)] is not None for sp, _ in SPEEDS)]

    def table(caption, label, colspec, header, body):
        return ["\\begin{table}[htbp]", "  \\centering", "  \\small", f"  \\caption{{{caption}}}",
                f"  \\label{{{label}}}", f"  \\begin{{tabular}}{{{colspec}}}", "    \\toprule", *header, "    \\midrule",
                *body, "    \\bottomrule", "  \\end{tabular}", "\\end{table}", ""]

    def stats_table(sp, v, keys, heads, caption, label):
        n = len(keys)
        header = ["    & & " + " & ".join(f"\\multicolumn{{3}}{{c}}{{{h}}}" for h in heads) + " \\\\",
                  "    " + " ".join(f"\\cmidrule(lr){{{3 + 3 * i}-{5 + 3 * i}}}" for i in range(n)),
                  "    Path type & Controller & " + " & ".join(["RMSE & SD & max"] * n) + " \\\\"]
        body = []
        for t, (typ, names) in enumerate(TYPES.items()):
            if t:
                body.append("    \\midrule")
            for k, (c, lbl) in enumerate(ctls):
                d = data[(c, sp)]
                cells = [f"{x:.{LATEX_DIGITS[key]}f}" for key in keys for x in type_stats(d, names, key)]
                body.append(f"    {LATEX_TYPES[typ] if k == 0 else '':<13} & {lbl:<7} & " + " & ".join(cells) + " \\\\")
        return table(caption, label, "ll" + "c" * 3 * n, header, body)

    common = ("RMSE and SD (standard deviation over time) are averaged over the paths of a type, the maximum of the "
              "absolute value is the largest over them.")
    out = ["\\documentclass[a4paper,11pt]{article}", "\\usepackage[T1]{fontenc}", "\\usepackage[utf8]{inputenc}",
           "\\usepackage{lmodern}", "\\usepackage[margin=2cm]{geometry}", "\\usepackage{booktabs}", "",
           "\\title{Appendix: Detailed results of the tracking accuracy evaluation}", "\\date{}", "",
           "\\begin{document}", "\\maketitle", "", "\\section{Setup and metrics}",
           "The three controllers start on the reference and track ten test paths at 0.05, 0.10 and 0.12~m/s with a "
           "fixed heading and with observation noise. The paths are grouped into three types: smooth (circle, "
           "figure-eight, rounded square, cosine-shaped curve), sharp corners (two squares with sharp corners, a "
           "straight line with a sharp $135^\\circ$ turn) and tight (small circle, rose, slalom). The position error "
           "is split by the direction of the reference velocity into the lag (along the path, positive when the "
           "robot is behind the reference point) and the deviation (perpendicular to the path); the velocity error "
           "is split the same way. The samples run until the end of the reference motion, without the first "
           f"{corner_s:g}~s after each sharp corner, where the direction of the reference velocity jumps and the split "
           "is undefined, and without the samples where the reference stands still. " + common, ""]

    out += ["\\section{Position error}", ""]
    body = []
    for t, (typ, names) in enumerate(TYPES.items()):
        if t:
            body.append("    \\midrule")
        for k, (c, lbl) in enumerate(ctls):
            cells = [f"{type_stats(data[(c, sp)], names, 'pos')[0]:.2f}" for sp, _ in SPEEDS]
            body.append(f"    {LATEX_TYPES[typ] if k == 0 else '':<13} & {lbl:<7} & " + " & ".join(cells) + " \\\\")
    out += table("RMSE of the total position error [mm] at the three reference speeds.", "tab:app_pos_speed",
                 "ll" + "c" * len(SPEEDS),
                 ["    & & \\multicolumn{" + str(len(SPEEDS)) + "}{c}{Reference speed [m/s]} \\\\",
                  f"    \\cmidrule(lr){{3-{2 + len(SPEEDS)}}}",
                  "    Path type & Controller & " + " & ".join(f"{v:.2f}" for _, v in SPEEDS) + " \\\\"], body)
    for sp, v in SPEEDS:
        out += stats_table(sp, v, ("pos", "lag", "dev"), ("Total", "Lag", "Deviation"),
                           f"Position error [mm] at {v:.2f}~m/s: the total error and its lag and deviation components. "
                           + common, f"tab:app_pos_{sp}")
    out += ["\\section{Velocity error}", ""]
    for sp, v in SPEEDS:
        out += stats_table(sp, v, ("vel", "vlag", "vdev"), ("Total", "Along the path", "Across the path"),
                           f"Velocity error [mm/s] at {v:.2f}~m/s: the total error and its components along and "
                           "across the path. " + common, f"tab:app_vel_{sp}")
    out += ["\\section{Heading and yaw rate error}", ""]
    for sp, v in SPEEDS:
        out += stats_table(sp, v, ("head", "yaw"), ("Heading error [$^\\circ$]", "Yaw rate error [$^\\circ$/s]"),
                           f"Heading error and yaw rate error at {v:.2f}~m/s. " + common, f"tab:app_head_{sp}")

    out += ["\\section{Wheel torques}", ""]
    body = []
    for t, (sp, v) in enumerate(SPEEDS):
        if t:
            body.append("    \\midrule")
        rows = [(lbl, data[(c, sp)]) for c, lbl in ctls if data[(c, sp)] is not None]
        for k, (lbl, d) in enumerate(rows):
            q = 1e3 * np.percentile(d["u"], [50, 95, 99, 100])
            speed = f"{v:.2f}~m/s" if k == 0 else ""
            body.append(f"    {speed:<9} & {lbl:<9} & " + " & ".join(f"{x:.1f}" for x in q)
                        + f" & {100 * d['lim'].mean():.1f} & {100 * d['over'].mean():.1f} \\\\")
        q = 1e3 * np.percentile(rows[0][1]["uref"], [50, 95, 99, 100])
        body.append(f"    {'':<9} & reference & " + " & ".join(f"{x:.1f}" for x in q) + " & -- & -- \\\\")
    out += table("Absolute wheel torques over all wheels and steps: median, 95th and 99th percentile and maximum [mNm]; "
                 "the share of the steps in which the motor curve limited the commanded torque of a wheel, and in which "
                 f"a wheel ran above the no-load speed of the motors ({OMEGA_MAX}~rad/s) [\\%]. The last row of each "
                 "speed gives the reference torques.", "tab:app_torques", "llcccccc",
                 ["    Speed & Controller & Median & 95\\,\\% & 99\\,\\% & max & Motor-limited & Above no-load \\\\"],
                 body)
    out += ["\\end{document}"]
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--eval_dir", required=True)
    ap.add_argument("--controllers", nargs="+", required=True, metavar="DIR=LABEL")
    ap.add_argument("--corner_s", type=float, default=1.0, help="samples dropped after a corner [s]")
    ap.add_argument("--out", default=None)
    ap.add_argument("--fig_dir", default=None)
    ap.add_argument("--latex", default=None, help="the tables as a standalone LaTeX document (thesis attachment)")
    args = ap.parse_args()
    ctls = [c.split("=", 1) for c in args.controllers]
    data = {(c, sp): load(args.eval_dir, c, sp, args.corner_s) for c, _ in ctls for sp, _ in SPEEDS}

    lines = ["# Követési pontosság és nyomatékok", "",
             "A pályán indulva, megfigyelési zajjal, fix irány. Cellák: RMSE / időbeli szórás / max |·|; RMSE és "
             "szórás a típus pályáinak átlaga, max a legnagyobb közülük. Lag: a pálya mentén (+ = a referenciapont "
             f"mögött), deviation: merőlegesen; a referencia mozgásának végéig, a sarkok utáni {args.corner_s:g} s és "
             "az álló referencia (< 1 mm/s) nélkül.", ""]
    groups = (("Pozícióhiba [mm]", ("pos", "lag", "dev")),
              ("Sebesség- és irányhiba", ("vel", "vlag", "vdev", "head", "yaw")))
    for sp, v in SPEEDS:
        for title, keys in groups:
            lines += [f"## {v:.2f} m/s · {title}", "",
                      "| típus | irányító | " + " | ".join(f"{n} [{u}]" for k, n, u in SERIES if k in keys) + " |",
                      "|---|---|" + "---|" * len(keys)]
            for typ, names in TYPES.items():
                for c, lbl in ctls:
                    d = data[(c, sp)]
                    if d is None:
                        continue
                    cells = [" / ".join(f"{x:.2f}" for x in type_stats(d, names, k)) for k in keys]
                    lines.append(f"| {typ} | {lbl} | " + " | ".join(cells) + " |")
            lines.append("")
    lines += ["## Nyomatékok (minden kerék, minden lépés, a fenti mintákon)", "",
              "| sebesség | irányító | |u| medián / 95. / 99. pc / max [mNm] | motorgörbe korlátozott [% lépés] | "
              f"kerék > {OMEGA_MAX} rad/s [% lépés] |", "|---|---|---|---|---|"]
    for sp, v in SPEEDS:
        for c, lbl in ctls:
            d = data[(c, sp)]
            if d is None:
                continue
            q = 1e3 * np.percentile(d["u"], [50, 95, 99, 100])
            lines.append(f"| {v:.2f} m/s | {lbl} | " + " / ".join(f"{x:.1f}" for x in q)
                         + f" | {100 * d['lim'].mean():.2f} | {100 * d['over'].mean():.2f} |")
        d = next((data[(c, sp)] for c, _ in ctls if data[(c, sp)] is not None), None)
        if d is not None:
            q = 1e3 * np.percentile(d["uref"], [50, 95, 99, 100])
            lines.append(f"| {v:.2f} m/s | referencianyomaték | " + " / ".join(f"{x:.1f}" for x in q) + " | – | – |")
    text = "\n".join(lines) + "\n"
    print(text)
    if args.out:
        with open(args.out, "w") as f:
            f.write(text)
    if args.fig_dir:
        figures(data, ctls, args.fig_dir)
    if args.latex:
        latex(data, ctls, args.latex, args.corner_s)


def setup_axes(ax):
    ax.set_facecolor(SURF)
    ax.grid(True, color=GRID, lw=0.8)
    ax.tick_params(length=0, colors=INK2)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(MUTED)


def figures(data, ctls, fig_dir):
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.labelcolor": INK2,
                         "figure.facecolor": SURF, "legend.frameon": False})
    # one grid per kind of error: the pose (position split along / across the path, heading) and its rate (velocity
    # split the same way, yaw rate); rows = error, columns = path type, x = reference speed
    grids = {"accuracy_pose": (("lag", "lag RMSE [mm]"), ("dev", "deviation RMSE [mm]"),
                               ("head", "heading error RMSE [°]")),
             "accuracy_velocity": (("vlag", "along-path velocity\nerror RMSE [mm/s]"),
                                   ("vdev", "cross-path velocity\nerror RMSE [mm/s]"),
                                   ("yaw", "yaw rate error RMSE [°/s]"))}
    speeds = [v for _, v in SPEEDS]
    for name, rows in grids.items():
        fig, axs = plt.subplots(len(rows), len(TYPES), figsize=(10, 7.5), sharex=True)
        for i, (key, ylabel) in enumerate(rows):
            for j, (typ, names) in enumerate(TYPES.items()):
                ax = axs[i, j]
                setup_axes(ax)
                for c, lbl in ctls:
                    y = [type_stats(data[(c, sp)], names, key)[0] if data[(c, sp)] else np.nan for sp, _ in SPEEDS]
                    ax.plot(speeds, y, color=STYLE.get(c, (INK2, "-"))[0], ls="none", marker=MARKER.get(c, "x"),
                            ms=9, mew=2.2, label=lbl)
                ax.set_ylim(0, 1.06 * ax.get_ylim()[1])  # room for the top markers
                ax.set_xticks(speeds)
                if i == 0:
                    ax.set_title(FIG_TYPES[typ], color=INK, fontsize=11, loc="left")
                if j == 0:
                    ax.set_ylabel(ylabel)
                if i == len(rows) - 1:
                    ax.set_xlabel("reference speed [m/s]")
        axs[0, -1].legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), labelcolor=INK2)
        fig.tight_layout()
        for ext in ("png", "pdf"):
            fig.savefig(os.path.join(fig_dir, f"{name}.{ext}"), dpi=200)
        plt.close(fig)
    torque_cdf(data, ctls, fig_dir)
    torque_pdf(data, ctls, fig_dir)


def torque_cdf(data, ctls, fig_dir):
    """Empirical CDF of the absolute wheel torques per speed, the reference torques dashed, the traction and torque
    limits marked."""
    fig, axs = plt.subplots(1, len(SPEEDS), figsize=(4 * len(SPEEDS), 4), sharey=True)
    for ax, (sp, v) in zip(axs, SPEEDS):
        setup_axes(ax)
        ref = next((data[(c, sp)]["uref"] for c, _ in ctls if data[(c, sp)] is not None), None)
        if ref is not None:
            x = np.sort(np.maximum(ref, 1e-5))
            ax.plot(x, np.arange(1, len(x) + 1) / len(x), color=MUTED, ls=(0, (4, 3)), lw=1.6, label="reference torque")
        for c, lbl in ctls:
            d = data[(c, sp)]
            if d is None:
                continue
            x = np.sort(np.maximum(d["u"], 1e-5))
            color, ls = STYLE.get(c, (INK2, "-"))
            ax.plot(x, np.arange(1, len(x) + 1) / len(x), color=color, ls=ls, lw=2, label=lbl)
        for xv, txt in ((TRACTION, "traction limit"), (U_MAX, "torque limit")):
            ax.axvline(xv, color=INK2, lw=1)
            ax.text(xv, 0.02, f" {txt}", color=INK2, fontsize=8, rotation=90, va="bottom", ha="right")
        ax.set_xscale("log")
        ax.set_xlim(1e-4, 2.5)
        ax.set_ylim(0, 1)
        ax.set_title(f"{v:.2f} m/s", color=INK, fontsize=11, loc="left")
        ax.set_xlabel("|u| [Nm]")
    axs[0].set_ylabel("cumulative share")
    axs[-1].legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), labelcolor=INK2)
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(fig_dir, f"torque_cdf.{ext}"), dpi=200)
    plt.close(fig)


def torque_pdf(data, ctls, fig_dir, bw=1.0, lim=100.0):
    """Probability density of the signed wheel torques [1/mNm] (Gaussian kernel of a fixed bw mNm width, the same for
    every series), per speed; the reference torques peak far above the controllers' densities, so the axis is cut
    above the controllers' highest peak and the reference peak is written next to it."""
    x = np.linspace(-lim, lim, 801)

    def density(v):
        v = 1e3 * v[np.abs(1e3 * v) <= lim]
        v = v[:: max(len(v) // 60000, 1)]  # a subsample keeps the kernel sum fast; the density hardly changes
        return np.exp(-0.5 * ((x[:, None] - v[None, :]) / bw) ** 2).sum(1) / (len(v) * bw * np.sqrt(2 * np.pi))

    fig, axs = plt.subplots(1, len(SPEEDS), figsize=(4 * len(SPEEDS), 4), sharey=True)
    curves = {(c, sp): density(data[(c, sp)]["us"]) for c, _ in ctls for sp, _ in SPEEDS if data[(c, sp)] is not None}
    top = 1.15 * max(y.max() for y in curves.values())
    for ax, (sp, v) in zip(axs, SPEEDS):
        setup_axes(ax)
        ref = next((data[(c, sp)]["urefs"] for c, _ in ctls if data[(c, sp)] is not None), None)
        if ref is not None:
            y = density(ref)
            ax.plot(x, np.minimum(y, top), color=MUTED, ls=(0, (4, 3)), lw=1.6, label="reference torque")
            ax.text(-0.96 * lim, 0.97 * top, f"reference peak\n{y.max():.2f} /mNm (cut)", color=INK2, fontsize=8,
                    va="top")
        for c, lbl in ctls:
            if (c, sp) in curves:
                color, ls = STYLE.get(c, (INK2, "-"))
                ax.plot(x, curves[(c, sp)], color=color, ls=ls, lw=2, label=lbl)
        ax.set_xlim(-lim, lim)
        ax.set_ylim(0, top)
        ax.set_title(f"{v:.2f} m/s", color=INK, fontsize=11, loc="left")
        ax.set_xlabel("wheel torque u [mNm]")
    axs[0].set_ylabel("probability density [1/mNm]")
    axs[-1].legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), labelcolor=INK2)
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(fig_dir, f"torque_pdf.{ext}"), dpi=200)
    plt.close(fig)


if __name__ == "__main__":
    main()
