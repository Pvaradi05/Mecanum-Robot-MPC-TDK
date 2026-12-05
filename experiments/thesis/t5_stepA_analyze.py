"""Handoff 3, Step A analysis: table and fig_lambda_selection.pdf from results/thesis/05_tuning/step_a/*.json.

lambda* = the lambda with the lowest mean J over the three eval seeds (handoff rule; no other criterion). All numbers
are for the NMPC's final weights (trial index 2 of the re-run batch 0). Components of the Bryson index in the order of
the tuning report: position, heading, velocity, yaw rate, torque.

    python experiments/thesis/t5_stepA_analyze.py   -> results/thesis/05_tuning/step_a_table.md, step_a_summary.json,
                                                      fig_lambda_selection.pdf
"""
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402

OUT = os.path.join(common.RESULTS, "05_tuning")
STARTS = ("track", "y30_psi90", "y30_psi150")
PATHS = ("tune_smooth_001_tangent", "tune_polygon_000_fixed", "tune_tight_000_fixed")
COMP = ("position", "heading", "velocity", "yaw rate", "torque")


def load():
    rows = {}
    for f in sorted(glob.glob(os.path.join(OUT, "step_a", "*.json"))):
        r = json.load(open(f))
        key = "NMPC" if r["controller"] == "nmpc" else f"{r['of_lambda']:g}"
        rows.setdefault(key, {})[r["seed"]] = r
    return rows


def agg(runs):
    """Mean over the seeds of the final-weights trial's quantities."""
    T = [runs[s]["trials"][runs[s]["final_index"]] for s in sorted(runs)]
    J = np.array([t["J"] for t in T])
    out = {"seeds": sorted(runs), "J": J.tolist(), "J_mean": float(J.mean()), "J_std": float(J.std(ddof=1)) if len(J) > 1
           else 0.0, "J_min": float(J.min()), "J_max": float(J.max())}
    out["J_per_start"] = {s: float(np.mean([t["J_per_start"][s] for t in T])) for s in STARTS}
    out["terms_per_start"] = {s: np.mean([t["bryson_terms_per_start"][s] for t in T], 0).tolist() for s in STARTS}
    out["rmse_mm_track"] = {p: float(np.mean([t["runs"]["track"][p]["rmse_mm"] for t in T])) for p in PATHS}
    out["rmse_psi_deg_track"] = {p: float(np.mean([t["runs"]["track"][p]["rmse_psi_deg"] for t in T])) for p in PATHS}
    out["du_rms_mnm_track"] = float(np.mean([t["runs"]["track"][p]["du_rms_mnm"] for t in T for p in PATHS]))
    settle = {}
    for s in STARTS[1:]:
        for p in PATHS:
            v = [t["runs"][s][p]["settle_s"] for t in T]
            settle[f"{s}/{p}"] = None if any(x is None for x in v) else float(np.mean(v))
            settle[f"{s}/{p}/n_settled"] = int(sum(x is not None for x in v))
    out["settle_s"] = settle
    out["lost"] = int(sum(m["lost"] for t in T for r in t["runs"].values() for m in r.values()))
    if T[0].get("d_hat") and T[0]["d_hat"]["track"][PATHS[0]] is not None:
        out["dhat_track_std"] = np.mean([[t["d_hat"]["track"][p]["std"] for p in PATHS] for t in T], (0, 1)).tolist()
        out["dhat_recovery_peak"] = np.max([[t["d_hat"][s][p]["absmax"] for s in STARTS[1:] for p in PATHS] for t in T],
                                           (0, 1)).tolist()
        out["dhat_recovery_peak_mean"] = np.mean([[t["d_hat"][s][p]["absmax"] for s in STARTS[1:] for p in PATHS]
                                                  for t in T], (0, 1)).tolist()
    return out


def main():
    rows = load()
    A = {k: agg(v) for k, v in rows.items()}
    lams = sorted([k for k in A if k != "NMPC"], key=float)
    best = min(lams, key=lambda k: A[k]["J_mean"]) if lams else None
    edge = None
    if best is not None:
        if float(best) == min(map(float, lams)) and float(best) == 0.05:
            edge = "best is 0.05: also run 0.02"
        if float(best) == max(map(float, lams)) and float(best) == 0.2:
            edge = "best is 0.2: also run 0.5"
    rep = A.get("NMPC")
    nmpc0 = rows.get("NMPC", {}).get(0)
    lines = ["# Step A: choice of the estimator gain λ (OF-NMPC, the NMPC's final weights)", ""]
    if nmpc0:
        lines += [f"Reproducibility check: NMPC, seed 0, re-run of its tuning batch 0: J = {nmpc0['J_final']:.4f}; recorded "
                  f"{nmpc0['nmpc_recorded_J_final']:.4f}; difference {nmpc0['J_final'] - nmpc0['nmpc_recorded_J_final']:+.4f} "
                  f"({(nmpc0['J_final'] / nmpc0['nmpc_recorded_J_final'] - 1) * 100:+.3f} %).", ""]
    lines += [f"λ* = **{best}** (lowest mean J over the seeds)." + (f" Edge rule: {edge}." if edge else ""), "",
              "| controller | J seed 0 | J seed 1 | J seed 2 | J mean ± std | J track | J y30_psi90 | J y30_psi150 | lost runs |",
              "|---|---|---|---|---|---|---|---|---|"]
    for k in (["NMPC"] if rep else []) + lams:
        a = A[k]
        js = {s: j for s, j in zip(a["seeds"], a["J"])}
        name = "NMPC (reference)" if k == "NMPC" else f"OF-NMPC λ = {k}"
        lines.append(f"| {name} | " + " | ".join(f"{js[s]:.3f}" if s in js else "–" for s in (0, 1, 2))
                     + f" | {a['J_mean']:.3f} ± {a['J_std']:.3f} | " + " | ".join(f"{a['J_per_start'][s]:.3f}" for s in STARTS)
                     + f" | {a['lost']} |")
    lines += ["", "Bryson index components per start (mean over seeds; position, heading, velocity, yaw rate, torque):", "",
              "| controller | start | " + " | ".join(COMP) + " |", "|---|---|" + "---|" * len(COMP)]
    for k in (["NMPC"] if rep else []) + lams:
        for s in STARTS:
            lines.append(f"| {'NMPC' if k == 'NMPC' else 'λ = ' + k} | {s} | "
                         + " | ".join(f"{v:.4g}" for v in A[k]["terms_per_start"][s]) + " |")
    lines += ["", "Tracking RMSE per path (track start, mean over seeds) and Δu RMS:", "",
              "| controller | " + " | ".join(f"{p} [mm / °]" for p in PATHS) + " | Δu RMS [mN m] |",
              "|---|" + "---|" * (len(PATHS) + 1)]
    for k in (["NMPC"] if rep else []) + lams:
        a = A[k]
        lines.append(f"| {'NMPC' if k == 'NMPC' else 'λ = ' + k} | "
                     + " | ".join(f"{a['rmse_mm_track'][p]:.3f} / {a['rmse_psi_deg_track'][p]:.3f}" for p in PATHS)
                     + f" | {a['du_rms_mnm_track']:.2f} |")
    lines += ["", "Settling time [s] per recovery start and path (TDK definition of tune_mpc_bo: 1 cm, 2°, 2 s; mean over "
              "seeds, '–' = not settled in every seed):", "",
              "| controller | " + " | ".join(f"{s} {p}" for s in STARTS[1:] for p in PATHS) + " |",
              "|---|" + "---|" * (2 * len(PATHS))]
    for k in (["NMPC"] if rep else []) + lams:
        st = A[k]["settle_s"]
        lines.append(f"| {'NMPC' if k == 'NMPC' else 'λ = ' + k} | "
                     + " | ".join("–" if st[f"{s}/{p}"] is None else f"{st[f'{s}/{p}']:.2f}" for s in STARTS[1:]
                                  for p in PATHS) + " |")
    lines += ["", "d̂ behaviour (OF-NMPC): fluctuation RMS on the track start (std over the run, mean over paths and "
              "seeds) and peak |d̂| on the recovery starts (max and mean over paths and seeds) – ξ [N], η [N], ψ [N m]:", "",
              "| λ | d̂ fluctuation RMS, track | d̂ peak, recovery (max) | d̂ peak, recovery (mean) |", "|---|---|---|---|"]
    for k in lams:
        a = A[k]
        if "dhat_track_std" in a:
            lines.append(f"| {k} | " + ", ".join(f"{v:.3f}" for v in a["dhat_track_std"]) + " | "
                         + ", ".join(f"{v:.1f}" for v in a["dhat_recovery_peak"]) + " | "
                         + ", ".join(f"{v:.1f}" for v in a["dhat_recovery_peak_mean"]) + " |")
    with open(os.path.join(OUT, "step_a_table.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    common.write_json(os.path.join(OUT, "step_a_summary.json"), {"lambda_star": best, "edge_rule": edge, "rows": A})

    plt = common.setup_matplotlib()
    fig, axs = plt.subplots(1, 3, figsize=(common.FULL_W, 5.6 * common.CM))
    x = np.array([float(k) for k in lams])
    col = common.OKABE_ITO["vermillion"]
    for k in lams:
        axs[0].plot([float(k)] * len(A[k]["J"]), A[k]["J"], "o", ms=3, mfc="none", color=col)
    axs[0].plot(x, [A[k]["J_mean"] for k in lams], "-o", ms=3, color=col, label="OF-NMPC, mean")
    if rep:
        axs[0].axhline(rep["J_mean"], color=common.MODEL_COLORS["model"], ls="--", label="NMPC, mean")
        axs[0].axhspan(rep["J_min"], rep["J_max"], color=common.MODEL_COLORS["model"], alpha=0.12, lw=0)
    axs[0].set_xscale("log")
    axs[0].set_xlabel("estimator gain λ")
    axs[0].set_ylabel("Bryson objective $J$")
    axs[0].legend(fontsize=6.5, loc="upper left")
    for s, ls in zip(STARTS, ("-", "--", ":")):
        axs[1].plot(x, [A[k]["J_per_start"][s] / rep["J_per_start"][s] if rep else np.nan for k in lams], ls, marker="o",
                    ms=3, color=col, label=s)
    axs[1].axhline(1.0, color=common.MODEL_COLORS["model"], lw=0.8)
    axs[1].set_xscale("log")
    axs[1].set_xlabel("estimator gain λ")
    axs[1].set_ylabel("$J$ per start / NMPC")
    axs[1].legend(fontsize=6.5, loc="upper left")
    if all("dhat_track_std" in A[k] for k in lams):
        axs[2].plot(x, [A[k]["dhat_track_std"][0] for k in lams], "-o", ms=3, color=common.OKABE_ITO["blue"],
                    label="fluct. RMS, track")
        axs[2].plot(x, [A[k]["dhat_recovery_peak_mean"][0] for k in lams], "--s", ms=3, color=common.OKABE_ITO["green"],
                    label="peak, recovery")
        axs[2].set_yscale("log")
        axs[2].set_xscale("log")
        axs[2].set_xlabel("estimator gain λ")
        axs[2].set_ylabel("$\\hat d_\\xi$ in N")
        axs[2].legend(fontsize=6.5, loc="center right")
    for ax in axs:
        ax.set_xticks(x)
        ax.set_xticklabels([f"{v:g}" for v in x])
        ax.minorticks_off() if ax is not axs[2] else ax.xaxis.set_minor_locator(plt.NullLocator())
    common.save_fig(fig, OUT, "fig_lambda_selection")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
