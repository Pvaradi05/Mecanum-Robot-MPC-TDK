"""Handoff 4, Step 7 (thesis 6.6): horizon N and sampling time T of the LTV-MPC and the NMPC (final weights fixed,
tuned at N = 10, T = 50 ms), from logs/runs/eval_thesis_horizon.sh (and the Step 6 timing runs as the N = 10 accuracy
point). Per configuration: accuracy 0.10 m/s position RMSE and lag RMSE (report_accuracy samples, mean over the ten
paths), recovery 100 cm / 90 deg settling time (evalcore.recovery_runs = report_recovery.runs; mean over the settled
paths, count), compute_ms mean / p95 / max over both scenarios' steps, budget and iteration-cap hits. Identical-output
check: N = 10 recovery runs (--mpc_N 10 given explicitly) vs the TDK's 100 cm / 90 deg lanes.

    python experiments/thesis/t6_step7_horizon.py   -> results/thesis/06_evaluation/step7_horizon/
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import evalcore as ec  # noqa: E402

SUB = "step7_horizon"
D = os.path.join(ec.OUT, SUB)
H = os.path.join(ec.EV, "thesis_horizon")
TIM = os.path.join(ec.EV, "thesis_timing")
CONFIGS = [("N", n, 50) for n in (5, 10, 20, 30)] + [("T", 10, t) for t in (25, 100)]


def folders(c, kind, n, t):
    if kind == "N":
        acc = os.path.join(TIM, f"{c}_s100") if n == 10 else os.path.join(H, f"{c}_N{n:02d}_acc")
        return acc, os.path.join(H, f"{c}_N{n:02d}_rec")
    return os.path.join(H, f"{c}_T{t:03d}_acc"), os.path.join(H, f"{c}_T{t:03d}_rec")


def max_diff(a_dir, b_dir):
    worst = 0.0
    for f in sorted(os.listdir(b_dir)):
        if not f.endswith(".csv"):
            continue
        A = np.genfromtxt(os.path.join(a_dir, f), delimiter=",", names=True)
        B = np.genfromtxt(os.path.join(b_dir, f), delimiter=",", names=True)
        if len(A) != len(B):
            return float("inf")
        for col in A.dtype.names:
            if col in ("compute_ms", "qp_ms"):
                continue
            d = np.abs(A[col] - B[col])
            d[np.isnan(A[col]) & np.isnan(B[col])] = 0.0
            worst = max(worst, float("inf") if np.isnan(d).any() else float(d.max()))
    return worst


def main():
    os.makedirs(D, exist_ok=True)
    rows = []
    for c in ("ltv", "nmpc"):
        for kind, n, t in CONFIGS:
            acc, rec = folders(c, kind, n, t)
            if not (os.path.isdir(acc) and os.path.isdir(rec)):
                continue
            pos, lag, lost_acc = [], [], 0
            for f in ec.lane_files(os.path.dirname(acc), os.path.basename(acc)):
                lg = ec.load(f)
                s, _ = ec.ra.run_series(lg, ec.CORNER_S)
                pos.append(np.sqrt(np.mean(s["pos"] ** 2))), lag.append(np.sqrt(np.mean(s["lag"] ** 2)))
                lost_acc += int(lg["failed"].max() > 0)
            rr = ec.recovery_runs(rec)
            ts = [x["ts"] for x in rr if np.isfinite(x["ts"])]
            S = ec.solver_stats(ec.lane_files(os.path.dirname(acc), os.path.basename(acc))
                                + ec.lane_files(os.path.dirname(rec), os.path.basename(rec)))
            Sa = ec.solver_stats(ec.lane_files(os.path.dirname(acc), os.path.basename(acc)))
            rows.append([c, kind, n, t, n * t / 1000, float(np.mean(pos)), float(np.mean(lag)), lost_acc,
                         float(np.mean(ts)) if ts else np.nan, len(ts), len(rr), sum(x["lost"] for x in rr),
                         Sa["mean"], S["mean"], S["p95"], S["max"], S.get("budget_hits", ""), S.get("cap_hits", ""),
                         S.get("it_mean", np.nan), int((S["compute_ms"] > t).sum()), S["n"]])
    ec.write_csv(os.path.join(D, "horizon_sampling.csv"),
                 ["controller", "varied", "N", "T_ms", "horizon_s", "position_rmse_mm", "lag_rmse_mm", "acc_lost",
                  "settling_time_mean_s", "n_settled", "n_paths", "rec_lost", "compute_ms_mean_accuracy",
                  "compute_ms_mean", "compute_ms_p95", "compute_ms_max", "budget_hits", "iteration_cap_hits",
                  "sqp_iterations_mean", "steps_over_period_T", "steps"], rows)
    chk = {c: max_diff(os.path.join(ec.REC, f"{c}_y100_psi090"), os.path.join(H, f"{c}_N10_rec")) for c in ("ltv", "nmpc")
           if os.path.isdir(os.path.join(H, f"{c}_N10_rec"))}
    L = ["# Step 7: horizon and sampling time (LTV-MPC, NMPC; final weights fixed, tuned at N = 10, T = 50 ms)", "",
         "Accuracy 0.10 m/s (ten paths) and recovery 100 cm / 90° (six paths), --obs_noise, seed 0, one run at a time. "
         "N = 10, T = 50 ms accuracy = the Step 6 timing run. NMPC budget 0.8 T. compute_ms over both scenarios.", "",
         "| controller | N | T [ms] | horizon [s] | position RMSE [mm] | lag RMSE [mm] | settling 100 cm / 90° [s] "
         "(settled) | compute_ms mean / p95 / max | steps > T (of) | budget hits | iteration-cap hits |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        L.append(f"| {ec.LABEL[r[0]]} | {r[2]} | {r[3]} | {r[4]:.2f} | {r[5]:.3f}" + (f" ({r[7]} lost)" if r[7] else "")
                 + f" | {r[6]:.3f} | {ec.fmt(r[8])} ({r[9]}/{r[10]})" + (f", {r[11]} lost" if r[11] else "")
                 + f" | {r[13]:.2f} / {r[14]:.2f} / {r[15]:.1f} | {r[19]} ({r[20]}) | {r[16]} | {r[17]} |")
    L += ["", "Identical-output check of --mpc_N: N = 10 recovery runs with --mpc_N 10 vs the TDK lanes "
          "(final_recovery/<ctl>_y100_psi090), max |diff| over every column except compute_ms, qp_ms: "
          + ", ".join(f"{ec.LABEL[c]} {v:.3g}" for c, v in chk.items()) + "."]
    ec.write_md(os.path.join(D, "tables.md"), L)
    plt = ec.plt_setup()
    fig, axs = plt.subplots(1, 2, figsize=(ec.common.FULL_W, 6 * ec.common.CM))
    for c, mk in (("ltv", "s"), ("nmpc", "o")):
        R = [r for r in rows if r[0] == c and r[1] == "N"]
        x = [r[12] for r in R]
        axs[0].plot(x, [r[5] for r in R], marker=mk, color=ec.COLOR[c], label=ec.LABEL[c])
        axs[1].plot(x, [r[8] for r in R], marker=mk, color=ec.COLOR[c], label=ec.LABEL[c])
        for r in R:
            axs[0].annotate(f"N={r[2]}", (r[12], r[5]), fontsize=5, xytext=(2, 2), textcoords="offset points")
            axs[1].annotate(f"N={r[2]}", (r[12], r[8]), fontsize=5, xytext=(2, 2), textcoords="offset points")
    for ax in axs:
        ax.set_xscale("log")
        ax.set_xlabel("mean compute time per step [ms]")
    axs[0].set_ylabel("position RMSE [mm]")
    axs[0].set_title("accuracy 0.10 m/s (T = 50 ms)", fontsize=7)
    axs[1].set_ylabel("settling time [s]")
    axs[1].set_title("recovery 100 cm / 90° (T = 50 ms)", fontsize=7)
    axs[0].legend(fontsize=6)
    ec.save(fig, SUB, "fig_horizon_tradeoff")
    ec.write_csv(os.path.join(D, "fig_horizon_tradeoff.csv"),
                 ["controller", "N", "T_ms", "compute_ms_mean_accuracy", "position_rmse_mm", "settling_time_mean_s"],
                 [[r[0], r[2], r[3], r[12], r[5], r[8]] for r in rows])
    print("\n".join(L))


if __name__ == "__main__":
    main()
