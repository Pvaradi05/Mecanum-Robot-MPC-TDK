"""Handoff 4, Step 3 (thesis 7.3): tracking precision and control effort, all five controllers.

TDK accuracy lanes + the OF-NMPC lanes from logs/eval/thesis_accuracy, with the TDK definitions (report_accuracy:
run_series sample mask and lag/deviation split, stats = RMSE / temporal std / max |.|, type_stats = mean of RMSE and std
over the type's paths, max of the max). Effort (evalcore.effort, metrics.window samples): RMS torque, RMS torque change,
peak |u|, curve-limited share. Seed spread at 0.10 m/s over seeds 0-2. Figure data: position errors, velocity /
yaw-rate errors, |u| histograms with fixed bins.

    python experiments/thesis/t6_step3_accuracy.py   -> results/thesis/06_evaluation/step3_accuracy/
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import evalcore as ec  # noqa: E402

SUB = "step3_accuracy"
D = os.path.join(ec.OUT, SUB)
YLAB = {"pos": "position RMSE", "lag": "lag RMSE", "dev": "deviation RMSE", "vel": "velocity RMSE",
        "vlag": "along-track vel. RMSE", "vdev": "cross-track vel. RMSE", "yaw": "yaw-rate RMSE"}
KEYS = (("pos", "position total", "mm"), ("lag", "lag", "mm"), ("dev", "deviation", "mm"),
        ("vel", "velocity total", "mm/s"), ("vlag", "velocity along", "mm/s"), ("vdev", "velocity across", "mm/s"),
        ("head", "heading", "deg"), ("yaw", "yaw rate", "deg/s"))
U_BINS = np.r_[np.arange(0.0, 200.0 + 1e-9, 2.0), 2000.0]      # [mN m]: 2 mN m bins to 200, one bin 200-2000


def main():
    os.makedirs(D, exist_ok=True)
    ctls = [c for c, _ in ec.CTLS]
    data = {(c, sp): ec.ra.load(ec.ACC, c, sp, ec.CORNER_S) for c in ctls for sp, _ in ec.SPEEDS}
    rows = []
    for sp, v in ec.SPEEDS:
        for typ, names in ec.TYPES.items():
            for c in ctls:
                d = data[(c, sp)]
                for k, _, unit in KEYS:
                    r, s, m = ec.ra.type_stats(d, names, k)
                    rows.append([v, ec.TYPE_EN[typ], c, k, unit, r, s, m])
    ec.write_csv(os.path.join(D, "errors_by_type.csv"),
                 ["speed_mps", "path_type", "controller", "series", "unit", "rmse", "temporal_std", "max_abs"], rows)
    by = {(r[0], r[1], r[2], r[3]): r for r in rows}
    L = ["# Step 3: tracking precision and control effort", "",
         "On the reference, --obs_noise, fixed heading, seed 0. Cells: RMSE / temporal std / max |·| (report_accuracy: "
         "RMSE and std averaged over the type's paths, max the largest); until the end of the reference motion, without "
         "1 s after a corner and without a standing reference (< 1 mm/s). Lag: along the path (+ = behind), deviation: "
         "perpendicular.", ""]
    for sp, v in ec.SPEEDS:
        for title, ks in (("position error [mm]", ("pos", "lag", "dev")),
                          ("velocity [mm/s], heading [°] and yaw-rate [°/s] errors", ("vel", "vlag", "vdev", "head",
                                                                                       "yaw"))):
            L += [f"## {v:.2f} m/s · {title}", "", "| type | controller | "
                  + " | ".join(f"{n} [{u}]" for k, n, u in KEYS if k in ks) + " |", "|---|---|" + "---|" * len(ks)]
            for typ in ec.TYPES:
                for c in ctls:
                    L.append(f"| {ec.TYPE_EN[typ]} | {ec.LABEL[c]} | " + " | ".join(
                        " / ".join(f"{x:.2f}" for x in by[(v, ec.TYPE_EN[typ], c, k)][5:8]) for k in ks) + " |")
            L.append("")

    # effort
    erows = []
    for sp, v in ec.SPEEDS:
        for c in ctls:
            E = [ec.effort(ec.load(f)) for f in ec.lane_files(ec.ACC, f"{c}_s{sp}")]
            m_all = [ec.metrics.window(ec.load(f)) for f in ec.lane_files(ec.ACC, f"{c}_s{sp}")]
            lim = sum(e["limited_frac"] * m.sum() for e, m in zip(E, m_all)) / sum(m.sum() for m in m_all)
            erows.append([v, c, 1e3 * np.mean([e["u_rms"] for e in E]), 1e3 * np.mean([e["du_rms"] for e in E]),
                          1e3 * max(e["u_peak"] for e in E), 100 * lim, len(E)])
    ec.write_csv(os.path.join(D, "effort.csv"), ["speed_mps", "controller", "u_rms_mNm", "du_rms_mNm", "u_peak_mNm",
                                                  "curve_limited_steps_pct", "n_paths"], erows)
    L += ["## Control effort (evalcore.effort: commanded torques, all wheels, until the end of the reference motion; RMS "
          "and Δu RMS averaged over the 10 paths, peak the largest, curve-limited share of all steps)", "",
          "| speed | controller | RMS torque [mN m] | Δu RMS [mN m] | peak |u| [mN m] | curve-limited steps [%] |",
          "|---|---|---|---|---|---|"]
    for r in erows:
        L.append(f"| {r[0]:.2f} m/s | {ec.LABEL[r[1]]} | {r[2]:.2f} | {r[3]:.2f} | {r[4]:.1f} | {r[5]:.3f} |")

    # seed spread at 0.10 m/s
    srows = []
    for c in ec.MAIN:
        per_seed = {0: data[(c, "100")]}
        for k in (1, 2):
            per_seed[k] = ec.ra.load(ec.ACC, f"{c}_seed{k}", "100", ec.CORNER_S)
        for typ, names in list(ec.TYPES.items()) + [("all", tuple(n for v in ec.TYPES.values() for n in v))]:
            for key in ("pos", "lag", "head"):
                vals = [ec.ra.type_stats(per_seed[k], names, key)[0] for k in (0, 1, 2)]
                srows.append([c, ec.TYPE_EN.get(typ, typ), key, *vals, np.mean(vals), np.std(vals, ddof=1),
                              max(vals) - min(vals)])
    ec.write_csv(os.path.join(D, "seed_spread_s100.csv"),
                 ["controller", "path_type", "series", "rmse_seed0", "rmse_seed1", "rmse_seed2", "mean", "std_ddof1",
                  "range"], srows)
    L += ["", "## Seed spread at 0.10 m/s (seeds 0, 1, 2; RMSE averaged over the type's paths): mean ± std (range) "
          "– position [mm], lag [mm], heading [°]", "", "| type | controller | position | lag | heading |",
          "|---|---|---|---|---|"]
    bys = {(r[0], r[1], r[2]): r for r in srows}
    for typ in list(ec.TYPE_EN.values()) + ["all"]:
        for c in ec.MAIN:
            L.append(f"| {typ} | {ec.LABEL[c]} | " + " | ".join(
                f"{bys[(c, typ, k)][6]:.3f} ± {bys[(c, typ, k)][7]:.3f} ({bys[(c, typ, k)][8]:.3f})"
                for k in ("pos", "lag", "head")) + " |")

    # figure data
    fa = [r for r in rows if r[3] in ("pos", "lag", "dev")]
    ec.write_csv(os.path.join(D, "fig_a_position_errors.csv"),
                 ["speed_mps", "path_type", "controller", "component", "unit", "rmse", "temporal_std", "max_abs"], fa)
    fb = [r for r in rows if r[3] in ("vel", "vlag", "vdev", "yaw")]
    ec.write_csv(os.path.join(D, "fig_b_velocity_yawrate_errors.csv"),
                 ["speed_mps", "path_type", "controller", "component", "unit", "rmse", "temporal_std", "max_abs"], fb)
    hrows = []
    for sp, v in ec.SPEEDS:
        for c in ctls + ["reference"]:
            u = 1e3 * (data[("nmpc", sp)]["uref"] if c == "reference" else data[(c, sp)]["u"])
            cnt, _ = np.histogram(u, U_BINS)
            for lo, hi, n in zip(U_BINS[:-1], U_BINS[1:], cnt):
                hrows.append([v, c, lo, hi, int(n), n / len(u)])
    ec.write_csv(os.path.join(D, "fig_c_u_histogram.csv"),
                 ["speed_mps", "controller", "bin_low_mNm", "bin_high_mNm", "count", "fraction"], hrows)
    L += ["", "|u| histogram: commanded torques of all wheels on the report_accuracy samples, bins of 2 mN m from 0 to "
          "200 mN m and one bin 200–2000 mN m; 'reference' = the reference torques at the same samples (NMPC lane)."]
    ec.write_md(os.path.join(D, "tables.md"), L)
    figures(rows, hrows, ctls)
    print("\n".join(L))


def figures(rows, hrows, ctls):
    plt = ec.plt_setup()
    types = list(ec.TYPE_EN.values())
    for name, comps, unit in (("fig_a_position_errors", ("pos", "lag", "dev"), "mm"),
                              ("fig_b_velocity_yawrate_errors", ("vel", "vlag", "vdev", "yaw"), None)):
        fig, axs = plt.subplots(len(comps), 3, figsize=(ec.common.FULL_W, 3.6 * len(comps) * ec.common.CM),
                                squeeze=False)
        for i, k in enumerate(comps):
            for j, (sp, v) in enumerate(ec.SPEEDS):
                ax = axs[i, j]
                for n, c in enumerate(ctls):
                    vals = [next(r[5] for r in rows if r[0] == v and r[1] == t and r[2] == c and r[3] == k) for t in types]
                    ax.bar(np.arange(3) + (n - 2) * 0.16, vals, 0.16, color=ec.COLOR[c], label=ec.LABEL[c],
                           hatch="//" if c == "ltv_nmpcw" else None, alpha=0.6 if c == "ltv_nmpcw" else 1.0)
                ax.set_xticks(range(3))
                ax.set_xticklabels(types, fontsize=6)
                u = next(r[4] for r in rows if r[3] == k)
                if j == 0:
                    ax.set_ylabel(f"{YLAB[k]} [{u}]", fontsize=6)
                if i == 0:
                    ax.set_title(f"{v:.2f} m/s")
        h, lab = axs[0, 0].get_legend_handles_labels()
        fig.legend(h, lab, loc="outside lower center", ncol=5, fontsize=6, frameon=False)
        ec.save(fig, SUB, name)
    fig, axs = plt.subplots(1, 3, figsize=(ec.common.FULL_W, 6.5 * ec.common.CM), sharey=True)
    for j, (sp, v) in enumerate(ec.SPEEDS):
        for c in ctls + ["reference"]:
            h = np.array([r[2:6] for r in hrows if r[0] == v and r[1] == c], dtype=float)[:-1]
            axs[j].step(h[:, 0], h[:, 3], where="post", color=ec.COLOR.get(c, "0.4"),
                        ls=":" if c == "reference" else ec.LS.get(c, "-"), lw=0.8,
                        label=ec.LABEL.get(c, "reference torque"))
        axs[j].set_title(f"{v:.2f} m/s")
        axs[j].set_xlabel("|u| [mN m]")
        axs[j].set_yscale("log")
    axs[0].set_ylabel("fraction per 2 mN m bin [-]")
    h, lab = axs[0].get_legend_handles_labels()
    fig.legend(h, lab, loc="outside lower center", ncol=6, fontsize=6, frameon=False)
    ec.save(fig, SUB, "fig_c_u_histogram")


if __name__ == "__main__":
    main()
