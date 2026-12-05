"""Handoff 4, Step 2 (thesis 7.2): recovery from an initial offset, all five controllers.

TDK lanes (LTV-MPC, NMPC, RL, LTV-MPC with the NMPC's weights) and the new OF-NMPC lanes from logs/eval/thesis_recovery.
Settling definitions are the TDK's (report_recovery.runs: 1 cm and 5 deg held 2 s; position and heading alone; move-away
distance). Tables: settling time (mean over the settled paths, number settled), position / heading settling and
d_away for both distances, the OF-NMPC's d_hat (peak per axis, time until |d_hat| stays below 2x its tracking level),
and the motor-curve check for all controllers. Figure data: settling time vs heading error; time series of
100 cm / 135 deg on the circle (and 30 cm / 90 deg if the OF-NMPC is lost at 100 cm).

    python experiments/thesis/t6_step2_recovery.py   -> results/thesis/06_evaluation/step2_recovery/
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import evalcore as ec  # noqa: E402

SUB = "step2_recovery"
D = os.path.join(ec.OUT, SUB)


def lane(c, d, a):
    return f"{c}_y{d:03d}_psi{a:03d}"


def tracking_level(path):
    """RMS of d_hat per axis on the OF-NMPC's accuracy run (0.10 m/s, seed 0) of the byte-identical reference, over the
    TDK accuracy samples after 3 s (ec.steady_mask without the speed condition)."""
    lg = ec.load(os.path.join(ec.ACC, "ofnmpc_s100", ec.REC_TO_ACC[path] + ".csv"))
    _, m = ec.ra.run_series(lg, ec.CORNER_S)
    m &= lg["t"] >= 3.0
    return np.sqrt(np.mean(ec.dhat(lg)[m] ** 2, 0))


def main():
    os.makedirs(D, exist_ok=True)
    ctls = [c for c, _ in ec.CTLS]
    res = {(c, d, a): ec.rr.runs(ec.REC, c, d, a) for c in ctls for d in ec.DISTANCES for a in ec.ANGLES}

    # Table 1 and 2 (+ tidy CSV, also the figure-(a) data)
    rows1, rows2 = [], []
    for d in ec.DISTANCES:
        for a in ec.ANGLES:
            for c in ctls:
                r = res[(c, d, a)]
                ts = [x["ts"] for x in r if np.isfinite(x["ts"])]
                tp = [x["t_pos"] for x in r if np.isfinite(x["t_pos"])]
                tq = [x["t_psi"] for x in r if np.isfinite(x["t_psi"])]
                lost = sum(ec.load(f)["failed"].max() > 0 for f in ec.lane_files(ec.REC, lane(c, d, a)))
                rows1.append([d, a, c, float(np.mean(ts)) if ts else np.nan, len(ts), len(r), lost])
                rows2.append([d, a, c, float(np.mean(tp)) if tp else np.nan, len(tp), float(np.mean(tq)) if tq else np.nan,
                              len(tq), float(max(x["away"] for x in r)) if r else np.nan])
    ec.write_csv(os.path.join(D, "fig_a_settling_vs_heading.csv"),
                 ["distance_cm", "heading_error_deg", "controller", "settling_time_mean_s", "n_settled", "n_paths",
                  "n_lost"], rows1)
    ec.write_csv(os.path.join(D, "table2_settling_mode.csv"),
                 ["distance_cm", "heading_error_deg", "controller", "t_pos_mean_s", "n_pos_settled", "t_psi_mean_s",
                  "n_psi_settled", "d_away_max_mm"], rows2)
    L = ["# Step 2: recovery from an initial offset", "",
         "Settling time: first instant from which the position error < 1 cm and the heading error < 5° hold for 2 s "
         "(metrics.settling_time via report_recovery.runs); mean over the settled paths, (settled / 6), lost runs never "
         "settle.", "", "| start | " + " | ".join(ec.LABEL[c] for c in ctls) + " |", "|---|" + "---|" * len(ctls)]
    by = {(r[0], r[1], r[2]): r for r in rows1}
    for d in ec.DISTANCES:
        for a in ec.ANGLES:
            L.append(f"| {d} cm, {a}° | " + " | ".join(
                f"{ec.fmt(by[(d, a, c)][3])} s ({by[(d, a, c)][4]}/{by[(d, a, c)][5]})" for c in ctls) + " |")
    by2 = {(r[0], r[1], r[2]): r for r in rows2}
    for d in ec.DISTANCES:
        L += ["", f"Position / heading settling [s] (each band alone, held 2 s; mean over the paths where it settles) "
              f"and the largest move-away distance d_away [mm] (max over the paths), {d} cm:", "",
              "| heading error | " + " | ".join(ec.LABEL[c] for c in ctls) + " |", "|---|" + "---|" * len(ctls)]
        for a in ec.ANGLES:
            L.append(f"| {a}° | " + " | ".join(
                f"{ec.fmt(by2[(d, a, c)][3])} / {ec.fmt(by2[(d, a, c)][5])}, {ec.fmt(by2[(d, a, c)][7], 0)}"
                for c in ctls) + " |")

    # Table 3: OF-NMPC d_hat
    level = {p: tracking_level(p) for p in ec.REC_PATHS}
    rows3 = []
    for d in ec.DISTANCES:
        for a in ec.ANGLES:
            for f in ec.lane_files(ec.REC, lane("ofnmpc", d, a)):
                p = os.path.basename(f)[:-4]
                lg = ec.load(f)
                m = ec.metrics.window(lg)
                t, dh = lg["t"][m], ec.dhat(lg)[m]
                peak = np.abs(dh).max(0)
                t_xi = ec.held_from(np.abs(dh[:, 0]) < 2 * level[p][0], t)
                t_eta = ec.held_from(np.abs(dh[:, 1]) < 2 * level[p][1], t)
                rows3.append([d, a, p, *peak, *level[p], t_xi, t_eta, int(lg["failed"].max() > 0)])
    ec.write_csv(os.path.join(D, "table3_ofnmpc_dhat_per_path.csv"),
                 ["distance_cm", "heading_error_deg", "path", "peak_dhat_xi_N", "peak_dhat_eta_N", "peak_dhat_psi_Nm",
                  "track_level_xi_N", "track_level_eta_N", "track_level_psi_Nm", "t_below_2x_xi_s", "t_below_2x_eta_s",
                  "lost"], rows3)
    L += ["", "OF-NMPC d̂ per start (6 paths): peak |d̂| per axis (max over the paths / mean over the paths) and the time "
          "from which |d̂_ξ|, |d̂_η| stay below 2× their tracking level until the end of the reference motion (mean over "
          "the paths where this happens, count). Tracking level: RMS of d̂ on the OF-NMPC's 0.10 m/s accuracy run of "
          "the byte-identical reference, after 3 s (per path; mean over the six: "
          + ", ".join(f"{v:.3f}" for v in np.mean([level[p] for p in ec.REC_PATHS], 0)) + " N, N, N m).", "",
          "| start | peak |d̂_ξ| [N] max / mean | peak |d̂_η| [N] | peak |d̂_ψ| [N m] | t(|d̂_ξ| < 2× level) [s] | "
          "t(|d̂_η| < 2× level) [s] |", "|---|---|---|---|---|---|"]
    summ3 = []
    for d in ec.DISTANCES:
        for a in ec.ANGLES:
            R = np.array([r[3:] for r in rows3 if r[0] == d and r[1] == a], dtype=float)
            txi, teta = R[:, 6], R[:, 7]
            summ3.append([d, a, *R[:, 0:3].max(0), *R[:, 0:3].mean(0), np.nanmean(txi) if np.isfinite(txi).any() else
                          np.nan, int(np.isfinite(txi).sum()), np.nanmean(teta) if np.isfinite(teta).any() else np.nan,
                          int(np.isfinite(teta).sum())])
            s = summ3[-1]
            L.append(f"| {d} cm, {a}° | {s[2]:.1f} / {s[5]:.1f} | {s[3]:.1f} / {s[6]:.1f} | {s[4]:.2f} / {s[7]:.2f} | "
                     f"{ec.fmt(s[8])} ({s[9]}/6) | {ec.fmt(s[10])} ({s[11]}/6) |")
    ec.write_csv(os.path.join(D, "table3_ofnmpc_dhat.csv"),
                 ["distance_cm", "heading_error_deg", "peak_dhat_xi_max_N", "peak_dhat_eta_max_N", "peak_dhat_psi_max_Nm",
                  "peak_dhat_xi_mean_N", "peak_dhat_eta_mean_N", "peak_dhat_psi_mean_Nm", "t_below_2x_xi_mean_s",
                  "n_xi", "t_below_2x_eta_mean_s", "n_eta"], summ3)

    # motor-curve check, all controllers
    rows4 = []
    for c in ctls:
        for d in ec.DISTANCES:
            for a in ec.ANGLES:
                n_lim, n_all, per_wheel = 0, 0, np.zeros(4)
                for f in ec.lane_files(ec.REC, lane(c, d, a)):
                    lg = ec.load(f)
                    m = ec.metrics.window(lg)
                    lim = ec.curve_limited(lg)[m]
                    n_lim += int(lim.any(1).sum())
                    n_all += int(m.sum())
                    per_wheel += lim.sum(0)
                rows4.append([c, d, a, n_all, n_lim, 100 * n_lim / n_all, n_lim * ec.DT, n_lim * ec.DT / 6,
                              *(100 * per_wheel / n_all)])
    ec.write_csv(os.path.join(D, "table4_curve_limited.csv"),
                 ["controller", "distance_cm", "heading_error_deg", "steps", "limited_steps", "limited_steps_pct",
                  "limited_time_total_s", "limited_time_per_path_s", "wheel0_pct", "wheel1_pct", "wheel2_pct",
                  "wheel3_pct"], rows4)
    by4 = {(r[0], r[1], r[2]): r for r in rows4}
    L += ["", "Motor-curve check: share of control steps (until the end of the reference motion, 6 paths pooled) with "
          "at least one wheel applying less torque than commanded (|τ_i| < |u_i| − 1 mN m), and the total limited time "
          "over the 6 paths [% / s]:", "", "| start | " + " | ".join(ec.LABEL[c] for c in ctls) + " |",
          "|---|" + "---|" * len(ctls)]
    for d in ec.DISTANCES:
        for a in ec.ANGLES:
            L.append(f"| {d} cm, {a}° | " + " | ".join(f"{by4[(c, d, a)][5]:.2f} % / {by4[(c, d, a)][6]:.2f} s"
                                                     for c in ctls) + " |")

    # figure (b) time series
    cases = [(100, 135)]
    of_lost = ec.load(os.path.join(ec.REC, lane("ofnmpc", 100, 135), "circle.csv"))["failed"].max() > 0
    if of_lost:
        cases.append((30, 90))
    rows5 = []
    for d, a in cases:
        for c in ctls:
            lg = ec.load(os.path.join(ec.REC, lane(c, d, a), "circle.csv"))
            e = np.hypot(lg["x"] - lg["x_ref"], lg["y"] - lg["y_ref"]) * 1e3
            h = np.degrees(ec.metrics.wrap(lg["yaw"] - lg["yaw_ref"]))
            um = np.abs(ec.U(lg)).max(1) * 1e3
            lim = ec.curve_limited(lg).any(1).astype(int)
            dh = ec.dhat(lg) if c == "ofnmpc" else np.full((len(e), 3), np.nan)
            for k in range(len(e)):
                rows5.append([d, a, c, lg["t"][k], lg["x"][k], lg["y"][k], lg["x_ref"][k], lg["y_ref"][k], e[k], h[k],
                              um[k], lim[k], *dh[k], int(lg["failed"][k] > 0)])
    ec.write_csv(os.path.join(D, "fig_b_timeseries_circle.csv"),
                 ["distance_cm", "heading_error_deg", "controller", "t_s", "x_m", "y_m", "x_ref_m", "y_ref_m",
                  "position_error_mm", "heading_error_deg_signed", "u_abs_max_mNm", "curve_limited", "dhat_xi_N",
                  "dhat_eta_N", "dhat_psi_Nm", "lost"], rows5)
    L += ["", f"Figure (b): circle, {', '.join(f'{d} cm / {a}°' for d, a in cases)}"
          + (" (the OF-NMPC is lost at 100 cm / 135° on the circle, so 30 cm / 90° is added)." if of_lost else
             " (the OF-NMPC stays within the 2 m limit).")]
    ec.write_md(os.path.join(D, "tables.md"), L)
    figures(rows1, rows5, cases, ctls)
    print("\n".join(L))


def figures(rows1, rows5, cases, ctls):
    plt = ec.plt_setup()
    fig, axs = plt.subplots(1, 2, figsize=(ec.common.FULL_W, 6 * ec.common.CM), sharey=True)
    for ax, d in zip(axs, ec.DISTANCES):
        for c in ctls:
            r = [x for x in rows1 if x[0] == d and x[2] == c]
            ax.plot([x[1] for x in r], [x[3] for x in r], marker="o", ms=3, ls=ec.LS[c], color=ec.COLOR[c],
                    label=ec.LABEL[c])
        ax.set_title(f"{d} cm")
        ax.set_xlabel("initial heading error [°]")
        ax.set_xticks(ec.ANGLES)
    axs[0].set_ylabel("settling time [s]")
    axs[1].legend(fontsize=6)
    ec.save(fig, SUB, "fig_a_settling_vs_heading")
    for d, a in cases:
        fig, axs = plt.subplots(2, 2, figsize=(ec.common.FULL_W, 11 * ec.common.CM))
        for c in ctls:
            r = np.array([x[3:15] for x in rows5 if x[0] == d and x[1] == a and x[2] == c], dtype=float)
            axs[0, 0].plot(r[:, 1], r[:, 2], color=ec.COLOR[c], ls=ec.LS[c], lw=0.8, label=ec.LABEL[c])
            axs[0, 1].plot(r[:, 0], r[:, 5], color=ec.COLOR[c], ls=ec.LS[c], lw=0.8)
            axs[1, 0].plot(r[:, 0], r[:, 7], color=ec.COLOR[c], ls=ec.LS[c], lw=0.8)
            if c == "ofnmpc":
                axs[1, 1].plot(r[:, 0], r[:, 9], color=ec.COLOR[c], lw=0.8, label="$\\hat d_\\xi$")
                axs[1, 1].plot(r[:, 0], r[:, 10], color=ec.COLOR[c], lw=0.8, ls="--", label="$\\hat d_\\eta$")
        axs[0, 0].plot(r[:, 3], r[:, 4], color="0.6", lw=0.6, ls=":", label="reference")
        axs[0, 0].set_aspect("equal")
        axs[0, 0].set_xlabel("x [m]"), axs[0, 0].set_ylabel("y [m]")
        axs[0, 1].set_xlabel("time [s]"), axs[0, 1].set_ylabel("position error [mm]"), axs[0, 1].set_yscale("log")
        axs[1, 0].set_xlabel("time [s]"), axs[1, 0].set_ylabel("max |u| over the wheels [mN m]")
        axs[1, 1].set_xlabel("time [s]"), axs[1, 1].set_ylabel("OF-NMPC $\\hat d$ [N]")
        h, lab = axs[0, 0].get_legend_handles_labels()
        fig.legend(h, lab, loc="outside lower center", ncol=6, fontsize=6, frameon=False)
        axs[1, 1].legend(fontsize=6)
        ec.save(fig, SUB, f"fig_b_timeseries_circle_{d}cm_{a}deg")


if __name__ == "__main__":
    main()
