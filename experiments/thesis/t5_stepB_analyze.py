"""Handoff 3, Step B analysis: the OF-NMPC's BO re-tune against the NMPC's tuning.

Checks (i) that the OF-NMPC run's batch 0 has the same 8 weight vectors as the NMPC run's batch 0 (same warm start) and
(ii) that its trial index 2 (the NMPC's final weights, lambda*) reproduces Step A's seed-0 J. Then the three-way
comparison on the tuning paths and the tuning starts, all at eval seed 0 (the BO trials' conditions):
  NMPC (its final weights, the recorded trial), OF-NMPC with the NMPC's weights (batch 0, index 2), OF-NMPC re-tuned
  (the best of its 32 trials). J by tune_mpc_bo.objective (Bryson); d_hat peaks from the trial logs.

    python experiments/thesis/t5_stepB_analyze.py  -> results/thesis/05_tuning/step_b/ (trials.jsonl copy, table copy),
                                                     step_b_tables.md, step_b_summary.json, fig_bo_progress.pdf
"""
import json
import os
import shutil
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402

sys.path.insert(0, os.path.join(common.ROOT, "scripts", "tools"))
import tune_mpc_bo as bo  # noqa: E402

TM = os.path.join(common.ROOT, "logs", "tune_mpc")
NMPC_DIR = os.path.join(TM, "bo_nmpc_bryson_noise")
OF_DIR = os.path.join(TM, "bo_ofnmpc_bryson_noise")
OF_TABLE = os.path.join(common.ROOT, "logs", "eval", "ofnmpc_bo_bryson_noise_table.md")
OUT = os.path.join(common.RESULTS, "05_tuning")
STARTS = ("track", "y30_psi90", "y30_psi150")
PATHS = ("tune_smooth_001_tangent", "tune_polygon_000_fixed", "tune_tight_000_fixed")
COMP = ("position", "heading", "velocity", "yaw rate", "torque")
FINAL = 2


def load(d):
    T = [json.loads(line) for line in open(os.path.join(d, "trials.jsonl"))]
    for t in T:
        t["J"] = bo.objective(t, None)
    k = {}
    for t in T:                                   # index within the batch (the log folder trial_kkk)
        t["k"] = k.get(t["batch"], 0)
        k[t["batch"]] = t["k"] + 1
    return T


def dhat_peak(d, t):
    """Peak |d_hat| per axis over the recovery starts' logs of one trial, and the fluctuation RMS on the track start."""
    peaks, stds = [], []
    for s in STARTS:
        for p in PATHS:
            f = os.path.join(d, f"batch_{t['batch']:02d}", s, f"trial_{t['k']:03d}", p + ".csv")
            a = np.genfromtxt(f, delimiter=",", names=True)
            if "d_hat_xi" not in a.dtype.names:
                return None
            D = np.c_[a["d_hat_xi"], a["d_hat_eta"], a["d_hat_psi"]]
            (stds if s == "track" else peaks).append(D.std(0) if s == "track" else np.abs(D).max(0))
    return {"recovery_peak_max": np.max(peaks, 0).tolist(), "recovery_peak_mean": np.mean(peaks, 0).tolist(),
            "track_std": np.mean(stds, 0).tolist()}


def describe(t, d=None):
    r = t["runs"]
    out = {"batch": t["batch"], "k": t["k"], "J": t["J"], "weights": t["weights"], "log10": t["log10"],
           "J_per_start": {s: float(np.mean([m["bryson"] for m in r[s].values()])) for s in STARTS},
           "terms_per_start": {s: np.mean([r[s][p]["bryson_terms"] for p in PATHS], 0).tolist() for s in STARTS},
           "rmse_mm_track": {p: r["track"][p]["rmse_mm"] for p in PATHS},
           "rmse_psi_deg_track": {p: r["track"][p]["rmse_psi_deg"] for p in PATHS},
           "max_mm_track": {p: r["track"][p]["max_mm"] for p in PATHS},
           "du_rms_mnm_track": float(np.mean([r["track"][p]["du_rms_mnm"] for p in PATHS])),
           "du_rms_mnm_all": float(np.mean([m["du_rms_mnm"] for x in r.values() for m in x.values()])),
           "settle_s": {f"{s}/{p}": r[s][p]["settle_s"] for s in STARTS[1:] for p in PATHS},
           "lost": int(sum(m["lost"] for x in r.values() for m in x.values()))}
    if d is not None:
        out["d_hat"] = dhat_peak(d, t)
    return out


def best_so_far(T):
    return np.minimum.accumulate([t["J"] for t in T])


def main():
    N, O = load(NMPC_DIR), load(OF_DIR)
    step_a = json.load(open(os.path.join(OUT, "step_a_summary.json")))
    lam = float(step_a["lambda_star"])
    a0 = json.load(open(os.path.join(OUT, "step_a", f"of_l{lam:g}_s0.json")))
    n0, o0 = [t for t in N if t["batch"] == 0], [t for t in O if t["batch"] == 0]
    same_b0 = len(n0) == len(o0) == 8 and all(np.allclose(a["log10"], b["log10"], atol=1e-12) for a, b in zip(n0, o0))
    nfin, ofin = n0[FINAL], o0[FINAL]
    assert all(t["controller"] == "ofnmpc" for t in O) and all(f"--of_lambda {lam:g}" in t["eval_args"] for t in O)
    nbest = min(N, key=lambda t: t["J"])
    obest = min(O, key=lambda t: t["J"])
    rank_of_nmpcw = 1 + sum(t["J"] < ofin["J"] for t in O)
    rows = {"NMPC": describe(nfin), "OF-NMPC, NMPC weights": describe(ofin, OF_DIR),
            "OF-NMPC, re-tuned": describe(obest, OF_DIR)}
    sA = {"same_batch0_weights": bool(same_b0),
          "batch0_J_of_vs_stepA": [[t["J"], j] for t, j in zip(o0, a0["J_all"])],
          "index2_J": ofin["J"], "stepA_seed0_J": a0["J_final"], "lambda_star": lam,
          "nmpc_best": {"batch": nbest["batch"], "k": nbest["k"], "J": nbest["J"]},
          "of_best": {"batch": obest["batch"], "k": obest["k"], "J": obest["J"], "rank": 1,
                      "trial_number": O.index(obest) + 1},
          "rank_of_nmpc_weights_in_of_run": rank_of_nmpcw, "n_trials": {"NMPC": len(N), "OF-NMPC": len(O)},
          "of_J_sorted": sorted(t["J"] for t in O)[:8], "rows": rows}
    os.makedirs(os.path.join(OUT, "step_b"), exist_ok=True)
    shutil.copy(os.path.join(OF_DIR, "trials.jsonl"), os.path.join(OUT, "step_b", "trials.jsonl"))
    if os.path.exists(OF_TABLE):
        shutil.copy(OF_TABLE, os.path.join(OUT, "step_b", "ofnmpc_bo_bryson_noise_table.md"))
    common.write_json(os.path.join(OUT, "step_b_summary.json"), sA)

    L = [f"# Step B: BO re-tune of the OF-NMPC (λ = {lam:g}) – tables", "",
         f"Batch 0 weight vectors identical to the NMPC run's batch 0: **{same_b0}**.",
         f"Trial index 2 of batch 0 (the NMPC's final weights): J = {ofin['J']:.4f}; Step A, λ = {lam:g}, seed 0: "
         f"{a0['J_final']:.4f} (difference {ofin['J'] - a0['J_final']:+.4f}).", "",
         "| batch-0 trial | J (Step B) | J (Step A re-run) |", "|---|---|---|"]
    L += [f"| {k} | {t['J']:.4f} | {j:.4f} |" for k, (t, j) in enumerate(zip(o0, a0["J_all"]))]
    L += ["", f"Best OF-NMPC trial: batch {obest['batch']}, index {obest['k']} (trial {O.index(obest) + 1} of {len(O)}), "
          f"J = {obest['J']:.4f}. The NMPC's weights rank {rank_of_nmpcw} of {len(O)} in the OF-NMPC run. "
          f"NMPC run's best: batch {nbest['batch']}, index {nbest['k']}, J = {nbest['J']:.4f}.", "",
          "| | Q (X, Y, ψ, φ̇1, φ̇2, φ̇3) | R | log10 (u) |", "|---|---|---|---|"]
    for name, r in rows.items():
        L.append(f"| {name} | " + ", ".join(f"{q:.4g}" for q in r["weights"]["Q"][:3]) + ", "
                 + ", ".join(f"{q:.4g}" for q in r["weights"]["Q"][3:]) + f" | {r['weights']['R']:g} | "
                 + ", ".join(f"{v:.3f}" for v in r["log10"]) + " |")
    L += ["", "| | J | J track | J y30_psi90 | J y30_psi150 | Δu RMS track [mN m] | Δu RMS all [mN m] | lost |",
          "|---|---|---|---|---|---|---|---|"]
    for name, r in rows.items():
        L.append(f"| {name} | {r['J']:.3f} | " + " | ".join(f"{r['J_per_start'][s]:.3f}" for s in STARTS)
                 + f" | {r['du_rms_mnm_track']:.2f} | {r['du_rms_mnm_all']:.2f} | {r['lost']} |")
    L += ["", "Bryson components per start (mean over the paths): " + ", ".join(COMP), "",
          "| | start | " + " | ".join(COMP) + " |", "|---|---|" + "---|" * len(COMP)]
    for name, r in rows.items():
        for s in STARTS:
            L.append(f"| {name} | {s} | " + " | ".join(f"{v:.4g}" for v in r["terms_per_start"][s]) + " |")
    L += ["", "Tracking error, track start: RMSE [mm] / max [mm] / heading RMSE [°]", "",
          "| | " + " | ".join(PATHS) + " |", "|---|" + "---|" * len(PATHS)]
    for name, r in rows.items():
        L.append(f"| {name} | " + " | ".join(f"{r['rmse_mm_track'][p]:.3f} / {r['max_mm_track'][p]:.2f} / "
                                              f"{r['rmse_psi_deg_track'][p]:.3f}" for p in PATHS) + " |")
    L += ["", "Settling time [s] (tune_mpc_bo definition: 1 cm, 2°, held 2 s; '–' = not settled)", "",
          "| | " + " | ".join(f"{s} {p}" for s in STARTS[1:] for p in PATHS) + " |", "|---|" + "---|" * 6]
    for name, r in rows.items():
        L.append(f"| {name} | " + " | ".join("–" if r["settle_s"][f"{s}/{p}"] is None else f"{r['settle_s'][f'{s}/{p}']:.2f}"
                                              for s in STARTS[1:] for p in PATHS) + " |")
    L += ["", "d̂ (ξ [N], η [N], ψ [N m]): fluctuation RMS on the track start (mean over paths); peak |d̂| on the "
          "recovery starts (max / mean over the 6 runs)", "", "| | fluctuation RMS, track | peak max | peak mean |",
          "|---|---|---|---|"]
    for name, r in rows.items():
        if r.get("d_hat"):
            dh = r["d_hat"]
            L.append(f"| {name} | " + ", ".join(f"{v:.3f}" for v in dh["track_std"]) + " | "
                     + ", ".join(f"{v:.1f}" for v in dh["recovery_peak_max"]) + " | "
                     + ", ".join(f"{v:.1f}" for v in dh["recovery_peak_mean"]) + " |")
    with open(os.path.join(OUT, "step_b_tables.md"), "w") as f:
        f.write("\n".join(L) + "\n")

    plt = common.setup_matplotlib()
    fig, ax = plt.subplots(figsize=(common.FULL_W * 0.62, 6.0 * common.CM))
    for T, name, col, mk in ((N, "NMPC", common.MODEL_COLORS["model"], "s"),
                             (O, f"OF-NMPC (λ = {lam:g})", common.OKABE_ITO["vermillion"], "o")):
        n = np.arange(1, len(T) + 1)
        ax.plot(n, [t["J"] for t in T], mk, ms=2.5, mfc="none", color=col, alpha=0.7)
        ax.step(n, best_so_far(T), where="post", color=col, label=f"{name}, best so far")
    for b in range(4):
        if b:
            ax.axvline(8 * b + 0.5, color="0.7", lw=0.6)
        ax.text(8 * b + 4.5, 1.01, f"batch {b}: " + ("warm start" if b == 0 else "Sobol" if b == 1 else "GP"),
                transform=ax.get_xaxis_transform(), ha="center", va="bottom", fontsize=6, color="0.4")
    ax.set_yscale("log")
    ax.set_xlabel("trial number (batches of 8)")
    ax.set_ylabel("Bryson objective $J$")
    ax.set_xlim(0.5, max(len(N), len(O)) + 0.5)
    ax.legend(fontsize=6.5, loc="upper left")
    common.save_fig(fig, OUT, "fig_bo_progress")
    print("\n".join(L))


if __name__ == "__main__":
    main()
