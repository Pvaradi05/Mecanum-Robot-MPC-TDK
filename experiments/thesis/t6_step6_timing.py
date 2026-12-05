"""Handoff 4, Step 6 (thesis 6.7, 7.6): computation time per control step, from the dedicated timing runs
(logs/runs/eval_thesis_timing.sh: accuracy 0.10 m/s, ten paths, one controller at a time, nothing else on the machine).

compute_ms = the controller's whole step for one robot (MPC: info["step_ms"], i.e. measurement mapping, DARE terminal
weight, QP / SQP, bookkeeping; RL: the policy's single-observation CPU forward pass), every logged control step of the
ten paths. qp_ms: LTV-MPC = the quadprog QP solve; NMPC / OF-NMPC = acados time_tot of the whole SQP solve. Budget hits =
acados status 7 (40 ms), iteration-cap hits = status 2 (10 iterations). Histogram: 0.25 ms bins to 60 ms + one
overflow bin. Also the identical-output check of the default path: the timing runs vs the TDK accuracy logs.

    python experiments/thesis/t6_step6_timing.py   -> results/thesis/06_evaluation/step6_timing/
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import evalcore as ec  # noqa: E402

SUB = "step6_timing"
D = os.path.join(ec.OUT, SUB)
TIM = os.path.join(ec.EV, "thesis_timing")
CT = ("ltv", "nmpc", "ofnmpc", "rl")
BINS = np.r_[np.arange(0.0, 60.0 + 1e-9, 0.25), 1e4]
PERIOD = 50.0


def identical(ctl):
    """Max |diff| over the non-timing columns: timing run (default options) vs the TDK / Step 1 accuracy lane."""
    ref = "ofnmpc_s100" if ctl == "ofnmpc" else f"{ctl}_s100"
    worst = 0.0
    for f in ec.lane_files(TIM, f"{ctl}_s100"):
        A = np.genfromtxt(f, delimiter=",", names=True)
        B = np.genfromtxt(os.path.join(ec.ACC, ref, os.path.basename(f)), delimiter=",", names=True)
        if len(A) != len(B):
            return float("inf")
        for c in A.dtype.names:
            if c in ("compute_ms", "qp_ms"):
                continue
            d = np.abs(A[c] - B[c])
            d[np.isnan(A[c]) & np.isnan(B[c])] = 0.0
            worst = max(worst, float(np.nanmax(d)) if not np.isnan(d).any() else float("inf"))
    return worst


def main():
    os.makedirs(D, exist_ok=True)
    home = os.path.expanduser("~")
    with open(os.path.join(D, "hardware.txt"), "w") as out:      # the run's record + the version supplement, home -> ~
        for name in ("hardware.txt", "hardware_versions.txt"):
            with open(os.path.join(TIM, name)) as f:
                out.write(f.read().replace(home, "~") + "\n")
    S = {c: ec.solver_stats(ec.lane_files(TIM, f"{c}_s100")) for c in CT}
    rows, hrows, irows = [], [], []
    for c in CT:
        s = S[c]
        rows.append([c, s["n"], s["mean"], s["median"], s["p95"], s["p99"], s["max"], PERIOD - s["p99"], PERIOD - s["max"],
                     s["over_50ms"], s.get("qp_mean", np.nan), s.get("qp_p99", np.nan), s.get("qp_max", np.nan),
                     s.get("budget_hits", ""), s.get("cap_hits", ""), s.get("it_mean", np.nan), identical(c)])
        cnt, _ = np.histogram(s["compute_ms"], BINS)
        hrows += [[c, lo, hi, int(n)] for lo, hi, n in zip(BINS[:-1], BINS[1:], cnt)]
        if "iterations" in s:
            for k in range(0, 11):
                irows.append([c, k, int((s["iterations"] == k).sum())])
    ec.write_csv(os.path.join(D, "compute_time.csv"),
                 ["controller", "steps", "compute_ms_mean", "compute_ms_median", "compute_ms_p95", "compute_ms_p99",
                  "compute_ms_max", "margin_to_50ms_at_p99_ms", "margin_to_50ms_at_max_ms", "steps_over_50ms",
                  "qp_ms_mean", "qp_ms_p99", "qp_ms_max", "budget_hits_40ms", "iteration_cap_hits", "sqp_iterations_mean",
                  "identical_check_max_abs_diff"], rows)
    ec.write_csv(os.path.join(D, "fig_compute_ms_histogram.csv"), ["controller", "bin_low_ms", "bin_high_ms", "count"],
                 hrows)
    ec.write_csv(os.path.join(D, "sqp_iterations.csv"), ["controller", "iterations", "steps"], irows)
    L = ["# Step 6: computation time (accuracy 0.10 m/s, ten paths, one run at a time, nothing else on the machine)", "",
         "Hardware and software: see hardware.txt. --mpc_workers 0 (the evaluation's setting): the ten robots' "
         "controllers are stepped one after another in the Isaac process; compute_ms is one robot's step.", "",
         "| controller | steps | compute_ms mean / median / p95 / p99 / max | margin to 50 ms at p99 / max | steps > 50 ms "
         "| QP / SQP time mean / p99 / max [ms] | budget hits (40 ms) | iteration-cap hits (10) | mean SQP iterations |",
         "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        L.append(f"| {ec.LABEL[r[0]]} | {r[1]} | {r[2]:.2f} / {r[3]:.2f} / {r[4]:.2f} / {r[5]:.2f} / {r[6]:.2f} | "
                 f"{r[7]:.1f} / {r[8]:.1f} | {r[9]} | " + (f"{r[10]:.3f} / {r[11]:.3f} / {r[12]:.3f}" if np.isfinite(r[10])
                                                           else "–") + f" | {r[13]} | {r[14]} | {ec.fmt(r[15])} |")
    L += ["", "SQP iterations per step (NMPC, OF-NMPC):", "", "| iterations | " + " | ".join(str(k) for k in range(11))
          + " |", "|---|" + "---|" * 11]
    for c in ("nmpc", "ofnmpc"):
        L.append(f"| {ec.LABEL[c]} | " + " | ".join(str(r[2]) for r in irows if r[0] == c) + " |")
    L += ["", "Identical-output check of the default path (timing run vs the TDK accuracy lane, OF-NMPC vs its Step 1 "
          "lane; every column except compute_ms, qp_ms): max |diff| = " + ", ".join(
              f"{ec.LABEL[r[0]]} {r[16]:.3g}" for r in rows) + "."]
    ec.write_md(os.path.join(D, "tables.md"), L)
    plt = ec.plt_setup()
    fig, ax = plt.subplots(figsize=(ec.common.FULL_W, 6 * ec.common.CM))
    for c in CT:
        h = np.array([r[1:] for r in hrows if r[0] == c], dtype=float)[:-1]
        ax.step(h[:, 0], h[:, 2] / max(h[:, 2].sum(), 1), where="post", color=ec.COLOR[c], lw=0.8, label=ec.LABEL[c])
    ax.axvline(PERIOD, color="k", lw=0.6, ls=":")
    ax.axvline(40.0, color="0.5", lw=0.6, ls=":")
    ax.set_xscale("symlog", linthresh=1.0)
    ax.set_xlim(0.0, 60.0)
    ax.set_yscale("log")
    ax.set_xlabel("compute time per control step [ms]")
    ax.set_ylabel("fraction per 0.25 ms bin [-]")
    ax.legend(fontsize=6)
    ec.save(fig, SUB, "fig_compute_ms_histogram")
    print("\n".join(L))


if __name__ == "__main__":
    main()
