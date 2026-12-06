"""Handoff 4, Step 9.2: the data behind handoff 3's figures as tidy CSVs (no new runs), from
results/thesis/05_tuning/step_a_summary.json (fig_lambda_selection.pdf, t5_stepA_analyze.py) and the two BO runs'
trials (fig_bo_progress.pdf, t5_stepB_analyze.py: NMPC logs/tune_mpc/bo_nmpc_bryson_noise/trials.jsonl, OF-NMPC
results/thesis/05_tuning/step_b/trials.jsonl), J by tune_mpc_bo.objective (Bryson).

    python experiments/thesis/t6_step9_tuning_figdata.py   -> results/thesis/06_evaluation/step9_tuning_figdata/
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import evalcore as ec  # noqa: E402
import tune_mpc_bo as bo  # noqa: E402  (scripts/tools on sys.path through evalcore)

SUB = "step9_tuning_figdata"
D = os.path.join(ec.OUT, SUB)
T5 = os.path.join(ec.common.RESULTS, "05_tuning")
STARTS = ("track", "y30_psi90", "y30_psi150")


def main():
    os.makedirs(D, exist_ok=True)
    A = ec.jload(os.path.join(T5, "step_a_summary.json"))["rows"]
    seeds, means, per_start, dh = [], [], [], []
    for k, a in A.items():
        ctl = "NMPC" if k == "NMPC" else "OF-NMPC"
        lam = "" if k == "NMPC" else float(k)
        for s, j in zip(a["seeds"], a["J"]):
            seeds.append([ctl, lam, s, j])
        means.append([ctl, lam, a["J_mean"], a["J_std"], a["J_min"], a["J_max"]])
        for s in STARTS:
            per_start.append([ctl, lam, s, a["J_per_start"][s], a["J_per_start"][s] / A["NMPC"]["J_per_start"][s]])
        if k != "NMPC":
            dh.append([lam, *a["dhat_track_std"], *a["dhat_recovery_peak_mean"], *a["dhat_recovery_peak"]])
    ec.write_csv(os.path.join(D, "fig_lambda_selection_J_per_seed.csv"),
                 ["controller", "lambda", "eval_seed", "bryson_J"], seeds)
    ec.write_csv(os.path.join(D, "fig_lambda_selection_J_mean.csv"),
                 ["controller", "lambda", "bryson_J_mean", "bryson_J_std_ddof1", "bryson_J_min", "bryson_J_max"], means)
    ec.write_csv(os.path.join(D, "fig_lambda_selection_J_per_start.csv"),
                 ["controller", "lambda", "start", "bryson_J_mean_over_seeds", "relative_to_NMPC"], per_start)
    ec.write_csv(os.path.join(D, "fig_lambda_selection_dhat.csv"),
                 ["lambda", "dhat_track_fluct_rms_xi_N", "dhat_track_fluct_rms_eta_N", "dhat_track_fluct_rms_psi_Nm",
                  "dhat_recovery_peak_mean_xi_N", "dhat_recovery_peak_mean_eta_N", "dhat_recovery_peak_mean_psi_Nm",
                  "dhat_recovery_peak_max_xi_N", "dhat_recovery_peak_max_eta_N", "dhat_recovery_peak_max_psi_Nm"], dh)
    rows = []
    for name, path in (("NMPC", os.path.join(ec.common.ROOT, "logs", "tune_mpc", "bo_nmpc_bryson_noise", "trials.jsonl")),
                       ("OF-NMPC (lambda 0.02)", os.path.join(T5, "step_b", "trials.jsonl"))):
        T = [json.loads(line) for line in open(path)]
        J = np.array([bo.objective(t, None) for t in T])
        best = np.minimum.accumulate(J)
        for i, (t, j, b) in enumerate(zip(T, J, best)):
            rows.append([name, i + 1, t["batch"], j, b, *t["log10"]])
    ec.write_csv(os.path.join(D, "fig_bo_progress.csv"),
                 ["run", "trial_number", "batch", "bryson_J", "best_so_far_J", "log10_q_pos", "log10_q_psi", "log10_q_v",
                  "log10_q_omega"], rows)
    print(f"wrote {len(seeds) + len(means) + len(per_start) + len(dh)} λ-selection rows and {len(rows)} BO rows to {D}")


if __name__ == "__main__":
    main()
