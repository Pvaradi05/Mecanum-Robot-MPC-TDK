# Final evaluation (handoff 4): report

Input for thesis Chapters 6–7 and Fig. 4-3. Branch `thesis-experiments`. Decisions D38–D50 in `results/thesis/DECISIONS.md`.
Metric definitions with function names: `METRICS.md` in this folder. Every table below is copied by
`experiments/thesis/t6_report.py` from the `tables.md` / CSV that the named step script wrote. Every number in the
observations appears in one of these tables or in the CSV named next to it. Raw logs are under `logs/eval/thesis_*`
(outside git); run logs are in `logs/runs/thesis/`.

Common conditions (TDK, unchanged):
- task `Mecanum-Tracking-Torque-Eval-v0`, T = 50 ms (18 × 1/360 s), N = 10;
- fixed heading, `--obs_noise`, seed 0 unless stated;
- test references of the TDK (`logs/eval/final_accuracy/refs_s{050,100,120}`, `logs/eval/final_recovery/refs`);
- recovery with `--max_deviation 2.0`;
- settling band 1 cm / 5°, held 2 s.

Controllers:
- LTV-MPC and NMPC with their BO weights (`logs/eval/{mpc,nmpc}_bo_bryson_noise_table.md`);
- OF-NMPC = `--controller ofnmpc --of_lambda 0.02` with the NMPC's weights (handoff 3, D37);
- RL = `2026-10-31_14-06-12_torque_turn_seed0/model_325.pt`;
- "LTV-MPC (NMPC weights)", the supplementary TDK lane.

## 0. Provenance: what was reused and what was run (Steps 0–1)

**Step 0, reproducibility.**
- Command: `logs/runs/eval_thesis_repro.sh`, then `python experiments/thesis/t6_step0b_compare.py`.
- What was re-run: LTV-MPC, NMPC and RL on recovery 100 cm / 135° and on accuracy 0.10 m/s, with today's code. These
  were compared with the TDK logs.

| scenario | controller | CSVs | rows equal | max abs diff: pose | reference | torque | wheel speed | solver | t / failed | max rel. diff of the report metrics |
|---|---|---|---|---|---|---|---|---|---|---|
| recovery | ltv | 6 | True | 0 | 0 | 0 | 0 | 0 | 0 | 0 % |
| recovery | nmpc | 6 | True | 0 | 0 | 0 | 0 | 0 | 0 | 0 % |
| recovery | rl | 6 | True | 0 | 0 | 0 | 0 | 0 | 0 | 0 % |
| accuracy | ltv | 10 | True | 0 | 0 | 0 | 0 | 0 | 0 | 0 % |
| accuracy | nmpc | 10 | True | 0 | 0 | 0 | 0 | 0 | 0 | 0 % |
| accuracy | rl | 10 | True | 0 | 0 | 0 | 0 | 0 | 0 | 0 % |

Observation: all 48 CSVs have the same number of rows as the TDK logs, and every non-timing column is bit-identical
(max |diff| = 0). The TDK logs of LTV-MPC, NMPC, RL and LTV-MPC (NMPC weights) are therefore used as they are (D38).

**Step 0c, solver budget under the TDK's four-lane load.**
- Command: `python experiments/thesis/t6_step0c_budget.py`.
- Output: `step0/budget_tdk_nmpc.md`, `step0/budget_repro_nmpc.md`.

The TDK NMPC logs:
- 0 budget hits (status 7) in 135 119 steps;
- 1878 iteration-cap hits (1.39 %), all in recovery. The re-run reproduces them exactly;
- maximum compute_ms 71.1.

**Step 1, new runs (four lanes in parallel, as in the TDK).**
- Command: `logs/runs/eval_thesis_ofnmpc.sh`. Runtime: 69 min, against an estimate of 55–65 min.
- OF-NMPC recovery: 6 paths × {30, 100} cm × {45, 90, 135, 170}°.
- OF-NMPC accuracy: 10 paths × {0.05, 0.10, 0.12} m/s.
- OF-NMPC robustness: mass {0.6, 0.8, 1.2, 1.4} and friction {0.3, 0.5, 0.7, 1.1}.
- Seeds 1 and 2 at 0.10 m/s for LTV-MPC, NMPC, OF-NMPC and RL.

Budget audit of every new NMPC / OF-NMPC lane (`step1/budget_new.md`):

| lane | CSVs | steps | budget hits (40 ms) | iteration-cap hits (10) | min-step | failed | mean iterations | compute_ms mean / p99 / max | qp_ms max |
|---|---|---|---|---|---|---|---|---|---|
| logs/eval/thesis_accuracy/nmpc_seed1_s100 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 2.9 / 11.6 / 31.5 | 8.6 |
| logs/eval/thesis_accuracy/nmpc_seed2_s100 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.0 / 11.8 / 47.3 | 2.1 |
| logs/eval/thesis_accuracy/ofnmpc_s050 | 10 | 17539 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.4 / 12.2 / 56.9 | 8.5 |
| logs/eval/thesis_accuracy/ofnmpc_s100 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.4 / 13.0 / 33.3 | 8.5 |
| logs/eval/thesis_accuracy/ofnmpc_s120 | 10 | 6142 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.2 / 12.1 / 26.0 | 6.1 |
| logs/eval/thesis_accuracy/ofnmpc_seed1_s100 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.3 / 11.9 / 42.5 | 6.3 |
| logs/eval/thesis_accuracy/ofnmpc_seed2_s100 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.3 / 11.6 / 34.6 | 8.6 |
| logs/eval/thesis_recovery/ofnmpc_y030_psi045 | 6 | 4836 | 0 (0.000 %) | 65 (1.34 %) | 0 | 0 | 3.45 | 3.8 / 17.4 / 41.7 | 9.9 |
| logs/eval/thesis_recovery/ofnmpc_y030_psi090 | 6 | 4836 | 0 (0.000 %) | 82 (1.70 %) | 0 | 0 | 3.52 | 3.9 / 16.5 / 50.7 | 9.7 |
| logs/eval/thesis_recovery/ofnmpc_y030_psi135 | 6 | 4836 | 0 (0.000 %) | 201 (4.16 %) | 0 | 0 | 3.85 | 3.8 / 16.0 / 37.5 | 9.1 |
| logs/eval/thesis_recovery/ofnmpc_y030_psi170 | 6 | 4836 | 0 (0.000 %) | 254 (5.25 %) | 0 | 0 | 4.02 | 3.5 / 14.6 / 37.6 | 14.9 |
| logs/eval/thesis_recovery/ofnmpc_y100_psi045 | 6 | 4836 | 0 (0.000 %) | 763 (15.78 %) | 0 | 0 | 4.72 | 4.1 / 15.8 / 98.7 | 12.7 |
| logs/eval/thesis_recovery/ofnmpc_y100_psi090 | 6 | 4836 | 0 (0.000 %) | 631 (13.05 %) | 0 | 0 | 4.58 | 4.1 / 16.3 / 38.9 | 9.5 |
| logs/eval/thesis_recovery/ofnmpc_y100_psi135 | 6 | 4836 | 0 (0.000 %) | 721 (14.91 %) | 0 | 0 | 4.75 | 4.1 / 16.5 / 44.1 | 4.8 |
| logs/eval/thesis_recovery/ofnmpc_y100_psi170 | 6 | 4836 | 1 (0.021 %) | 623 (12.88 %) | 0 | 0 | 4.62 | 3.7 / 13.8 / 48.4 | 24.1 |
| logs/eval/thesis_robustness/ofnmpc_friction030 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.2 / 10.4 / 32.4 | 1.6 |
| logs/eval/thesis_robustness/ofnmpc_friction050 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.3 / 11.3 / 34.6 | 12.4 |
| logs/eval/thesis_robustness/ofnmpc_friction070 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.3 / 11.8 / 44.2 | 11.0 |
| logs/eval/thesis_robustness/ofnmpc_friction110 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 2.8 / 7.2 / 48.7 | 1.4 |
| logs/eval/thesis_robustness/ofnmpc_mass060 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.2 / 10.4 / 39.6 | 8.5 |
| logs/eval/thesis_robustness/ofnmpc_mass080 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.3 / 11.4 / 31.7 | 8.6 |
| logs/eval/thesis_robustness/ofnmpc_mass120 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.2 / 10.5 / 34.6 | 2.1 |
| logs/eval/thesis_robustness/ofnmpc_mass140 | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 2.9 / 6.9 / 27.8 | 1.3 |
| logs/eval/thesis_robustness/ofnmpc_nominal | 10 | 7275 | 0 (0.000 %) | 0 (0.00 %) | 0 | 0 | 3.00 | 3.4 / 13.0 / 33.3 | 8.5 |
| **all** | 208 | 164219 | 1 (0.001 %) | 3340 (2.03 %) | 0 | 0 | | max 98.7 | 24.1 |

One lane had one budget hit (OF-NMPC 100 cm / 170°, slalom, t = 13.65 s). It was re-run alone with the identical
command (`logs/runs/eval_thesis_rerun_alone.sh`, `step1/budget_rerun.md`): 0 budget hits, and five of six paths
bit-identical. The slalom differs from row 273 on, by at most 0.32 mm in position and 2.0 mN m in torque. The analysis
uses the alone run (D41).

## 1. Metric definitions (thesis 3.7, Step 9.1)

See `METRICS.md`. Two points matter for reading the tables below:
- `tau` is the actuator's applied torque at the **last** physics substep of a control step, while `w` is the wheel
  speed **before** the step;
- the curve-limited flag is |τ| < |u| − 1 mN m per wheel.

## 2. Reference torques on the rose (thesis 4.5, Fig. 4-3; Step 8)

Command: `python experiments/thesis/t6_step8_reftorques.py`. It regenerates the rose with
`scripts/tools/gen_dynamic_references.py --speed 0.1 --a_max 0.3 --shapes rose --heading fixed | tangent --align_start`.
The u_ref = `tau_1..4` columns are the feedforward the MPCs read (`mpc/tables.horizon_from_rows`).

Fixed heading = the evaluation's table logs/eval/final_accuracy/refs_s100/dynamic_rose.csv; regenerated with gen_dynamic_references.py --speed 0.1 --a_max 0.3 --heading fixed: byte-identical = **True**.

| heading | peak |u_ref| [mN m] | wheel | at t [s] | at (X, Y) [m] | at arc length [m] of | RMS [mN m] |
|---|---|---|---|---|---|---|
| fixed | 8.23 | 1 | 9.52 | (-0.140, 0.243) | 0.935 of 1.871 | 1.91 |
| tangent | 6.08 | 4 | 24.10 | (-0.015, 0.000) | 1.856 of 1.871 | 1.14 |

Figure data:
- `step8_reftorques/fig_reference_torques_rose.csv` (t [s], u_ref,1..4 [mN m], X, Y [m], heading [°], arc length [m]);
- `peak_reference_torque.csv`;
- preview `fig_reference_torques_rose.pdf`.

Observations:
- **Fixed heading (the evaluated table).**
  - Peak |u_ref| = 8.23 mN m (wheel 1; all four wheels peak at 8.226–8.229 mN m), at t = 9.52 s.
  - Where: (X, Y) = (−0.140, 0.243) m, at arc length 0.935 of 1.871 m.
  - RMS over the wheels 1.91 mN m; duration 19.15 s.
  - The table regenerated with the generator is byte-identical to the one the evaluation used.
- **Tangent heading (`--align_start`, the current Fig. 4-3).**
  - Peak 6.08 mN m (wheel 4), at t = 24.10 s and arc length 1.856 of 1.871 m, i.e. in the final stop.
  - RMS 1.14 mN m; duration 24.52 s.
  - The same peak and RMS as `results/thesis/00_facts/fig_reference_torques.json` (6.085 mN m, 1.140 mN m).
- Both duration and arc length are in `fig_reference_torques_rose.csv`.

## 3. λ selection and BO result (thesis 6.5; Step 9.2, figure data only)

Command: `python experiments/thesis/t6_step9_tuning_figdata.py` (no new runs). Sources: `results/thesis/05_tuning/
step_a_summary.json` and both BO runs' `trials.jsonl`, with J = `tune_mpc_bo.objective`.

Files in `step9_tuning_figdata/`:
- `fig_lambda_selection_J_per_seed.csv`, `fig_lambda_selection_J_mean.csv`, `fig_lambda_selection_J_per_start.csv`,
  `fig_lambda_selection_dhat.csv` (the data of `fig_lambda_selection.pdf`);
- `fig_bo_progress.csv` (64 trials, the data of `fig_bo_progress.pdf`).

The numbers are those of `05_tuning/REPORT_tuning.md`.

## 4. Horizon N and sampling time T (thesis 6.6; Step 7)

Command: `logs/runs/eval_thesis_horizon.sh` (one run at a time, nothing else on the machine), then
`python experiments/thesis/t6_step7_horizon.py`. New options of `eval_tracking.py` (D46):
- `--mpc_N` (the command's `preview_steps`);
- `--decimation` (control period = render interval = `preview_dt` = the MPC's T).

For the T variant:
- the references are regenerated with the TDK generators and `--T` (the T = 50 ms set is checked byte-identical to the
  TDK's before any run);
- the NMPC budget is 0.8 T via `--nmpc_time_budget`.

The final weights stay fixed (tuned at N = 10, T = 50 ms). Runtime estimate before the run (D48): 70–100 min.
Actual: 77 min (00:32–01:49 on 2026-12-06), after one start that was stopped by the reference check before
any run (D49).

Accuracy 0.10 m/s (ten paths) and recovery 100 cm / 90° (six paths), --obs_noise, seed 0, one run at a time. N = 10, T = 50 ms accuracy = the Step 6 timing run. NMPC budget 0.8 T. compute_ms over both scenarios.

| controller | N | T [ms] | horizon [s] | position RMSE [mm] | lag RMSE [mm] | settling 100 cm / 90° [s] (settled) | compute_ms mean / p95 / max | steps > T (of) | budget hits | iteration-cap hits |
|---|---|---|---|---|---|---|---|---|---|---|
| LTV-MPC | 5 | 50 | 0.25 | 3.289 | 3.143 | 5.51 (6/6) | 2.11 / 3.06 / 5.8 | 0 (12111) |  |  |
| LTV-MPC | 10 | 50 | 0.50 | 3.303 | 3.170 | 5.54 (6/6) | 3.94 / 5.63 / 7.7 | 0 (12111) |  |  |
| LTV-MPC | 20 | 50 | 1.00 | 3.270 | 3.124 | 5.62 (6/6) | 12.32 / 14.30 / 63.6 | 1 (12111) |  |  |
| LTV-MPC | 30 | 50 | 1.50 | 3.263 | 3.121 | 5.55 (6/6) | 18.74 / 21.50 / 82.5 | 12 (12111) |  |  |
| LTV-MPC | 10 | 25 | 0.25 | 2.609 | 2.522 | 4.62 (6/6) | 4.41 / 4.79 / 8.7 | 0 (24215) |  |  |
| LTV-MPC | 10 | 100 | 1.00 | 5.017 | 4.781 | 7.82 (6/6) | 3.74 / 5.40 / 5.8 | 0 (6061) |  |  |
| NMPC | 5 | 50 | 0.25 | 3.062 | 2.914 | 3.80 (6/6) | 1.23 / 1.74 / 2.5 | 0 (12111) | 0 | 330 |
| NMPC | 10 | 50 | 0.50 | 3.076 | 2.944 | 3.82 (6/6) | 1.63 / 2.34 / 4.4 | 0 (12111) | 0 | 330 |
| NMPC | 20 | 50 | 1.00 | 3.040 | 2.900 | 3.79 (6/6) | 2.42 / 3.59 / 6.1 | 0 (12111) | 0 | 329 |
| NMPC | 30 | 50 | 1.50 | 3.038 | 2.898 | 3.83 (6/6) | 3.23 / 4.76 / 8.1 | 0 (12111) | 0 | 336 |
| NMPC | 10 | 25 | 0.25 | 2.382 | 2.294 | 3.66 (6/6) | 2.06 / 2.91 / 5.5 | 0 (24215) | 0 | 637 |
| NMPC | 10 | 100 | 1.00 | 4.829 | 4.589 | 4.20 (6/6) | 1.52 / 2.15 / 3.2 | 0 (6061) | 0 | 187 |

Identical-output check of --mpc_N: N = 10 recovery runs with --mpc_N 10 vs the TDK lanes (final_recovery/<ctl>_y100_psi090), max |diff| over every column except compute_ms, qp_ms: LTV-MPC 0, NMPC 0.

Figure data: `step7_horizon/fig_horizon_tradeoff.csv` (position RMSE [mm] and settling time [s] against the mean
compute time [ms], one point per N and T), preview `fig_horizon_tradeoff.pdf`; all columns in `horizon_sampling.csv`.

Observations:
- **Identical-output check.** The recovery runs with an explicit `--mpc_N 10` are bit-identical to the TDK lanes for
  both controllers (max |diff| = 0).
- **Horizon N at T = 50 ms** (accuracy 0.10 m/s, ten paths; recovery 100 cm / 90°, six paths; all runs settle 6/6):
  - LTV-MPC position RMSE 3.263–3.303 mm, NMPC 3.038–3.076 mm;
  - LTV-MPC settling time 5.51–5.62 s, NMPC 3.79–3.83 s.
- **Compute time against N** (mean over both scenarios):
  - LTV-MPC 2.11 / 3.94 / 12.32 / 18.74 ms for N = 5 / 10 / 20 / 30, with max 5.8 / 7.7 / 63.6 / 82.5 ms. One step
    (N = 20) and 12 of 12 111 steps (N = 30) exceed the 50 ms period.
  - NMPC 1.23 / 1.63 / 2.42 / 3.23 ms, max 2.5–8.1 ms.
  - At N = 20 and 30 the LTV-MPC process ran multi-threaded. The load average the run script logged rose from about 5 to
    about 16 (`logs/runs/eval_thesis_horizon.out`, outside git). compute_ms is wall-clock time.
- **NMPC solver.** 0 budget hits in every configuration. 329–336 iteration-cap hits per N, all in recovery; N = 10
  gives 330, the TDK lane's count.
- **Sampling time T at N = 10:**
  - T = 25 ms: position RMSE LTV-MPC 2.609 mm, NMPC 2.382 mm; settling 4.62 s and 3.66 s.
  - T = 100 ms: position RMSE 5.017 mm and 4.829 mm; settling 7.82 s and 4.20 s.
  - Compared with 3.303 / 3.076 mm and 5.54 / 3.82 s at T = 50 ms.
  - No step exceeds its period T in either variant (mean compute 4.41 / 2.06 ms at 25 ms, 3.74 / 1.52 ms at 100 ms).
  - NMPC iteration-cap hits: 637 of 24 215 steps (T = 25 ms) and 187 of 6061 steps (T = 100 ms).
  - The horizon in seconds (N·T) is 0.25 s at T = 25 ms and 1.00 s at T = 100 ms.

## 5. Computation time (thesis 6.7, 7.6; Step 6)

Command: `logs/runs/eval_thesis_timing.sh`, then `python experiments/thesis/t6_step6_timing.py`.
- Accuracy 0.10 m/s, ten paths, one controller at a time, 00:17–00:29 on 2026-12-06.
- Nothing else on the machine (no other GPU process).
- `--mpc_workers 0`, as in the evaluation.

Hardware and software: `step6_timing/hardware.txt`. Intel i7-10700 (8 cores / 16 threads, max 4.8 GHz), RTX 5070 Ti
(driver 580.196.07), Ubuntu 22.04.5, Python 3.11.15, numpy 1.26.0, quadprog 0.1.13, acados v0.6.0 (acados_template
0.5.1, casadi 3.7.2), torch 2.7.0+cu128, Isaac Sim 5.1.0.

Hardware and software: see hardware.txt. --mpc_workers 0 (the evaluation's setting): the ten robots' controllers are stepped one after another in the Isaac process; compute_ms is one robot's step.

| controller | steps | compute_ms mean / median / p95 / p99 / max | margin to 50 ms at p99 / max | steps > 50 ms | QP / SQP time mean / p99 / max [ms] | budget hits (40 ms) | iteration-cap hits (10) | mean SQP iterations |
|---|---|---|---|---|---|---|---|---|
| LTV-MPC | 7275 | 3.96 / 3.88 / 5.60 / 6.11 / 7.72 | 43.9 / 42.3 | 0 | 0.053 / 0.074 / 2.162 |  |  | – |
| NMPC | 7275 | 1.60 / 1.52 / 2.33 / 2.47 / 2.68 | 47.5 / 47.3 | 0 | 0.268 / 0.448 / 0.491 | 0 | 0 | 3.00 |
| OF-NMPC | 7275 | 1.87 / 1.80 / 2.71 / 2.89 / 3.30 | 47.1 / 46.7 | 0 | 0.272 / 0.455 / 0.880 | 0 | 0 | 3.00 |
| RL | 7275 | 0.05 / 0.05 / 0.08 / 0.09 / 1.83 | 49.9 / 48.2 | 0 | – |  |  | – |

SQP iterations per step (NMPC, OF-NMPC):

| iterations | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| NMPC | 0 | 0 | 0 | 7275 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| OF-NMPC | 0 | 0 | 0 | 7275 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

Identical-output check of the default path (timing run vs the TDK accuracy lane, OF-NMPC vs its Step 1 lane; every column except compute_ms, qp_ms): max |diff| = LTV-MPC 0, NMPC 0, OF-NMPC 0, RL 0.

Figure data: `step6_timing/fig_compute_ms_histogram.csv` (0.25 ms bins), `sqp_iterations.csv`; full statistics in
`compute_time.csv`.

Observations:
- **The thesis claim "about 8 ms per step for the LTV-MPC, < 0.1 ms of QP", against these runs.**
  - Per step: mean 3.96 ms, median 3.88 ms, p99 6.11 ms, max 7.72 ms. No step reaches 8 ms.
  - QP (quadprog): mean 0.053 ms, p99 0.074 ms, max 2.162 ms. "< 0.1 ms" holds for the mean and the 99th percentile,
    not for the maximum.
  - The QP takes 0.053 of the 3.96 ms. The rest of the step is the controller's other work (state mapping, DARE
    terminal weight, linearisation, bookkeeping; `info["step_ms"]` covers all of it).
- **NMPC:** mean 1.60 ms, max 2.68 ms; SQP (acados `time_tot`) mean 0.268 ms. Every one of the 7275 steps took exactly
  3 SQP iterations, with 0 budget hits and 0 iteration-cap hits.
- **OF-NMPC:** mean 1.87 ms, max 3.30 ms; SQP mean 0.272 ms; also 3 iterations in every step.
- **RL** (CPU forward pass): mean 0.05 ms, max 1.83 ms.
- **Margin to the 50 ms period at the maximum:** 42.3 ms (LTV-MPC) to 48.2 ms (RL). No step exceeds 50 ms.
- **Under the four-lane parallel load of the evaluation runs** (Step 1, recovery included), the OF-NMPC's compute_ms
  reached 98.7 ms (`step1/budget_new.md`); the TDK NMPC logs reached 71.1 ms (`step0/budget_tdk_nmpc.md`).
- **Default path of the patched `eval_tracking.py`:** bit-identical to the TDK / Step 1 lanes for all four controllers
  (last line of the table above).

## 6. Recovery from an initial offset (thesis 7.2; Step 2)

Command: `python experiments/thesis/t6_step2_recovery.py`. Logs: `logs/eval/thesis_recovery/` (the TDK lanes linked,
plus the OF-NMPC lanes of Step 1).

Settling time: first instant from which the position error < 1 cm and the heading error < 5° hold for 2 s (metrics.settling_time via report_recovery.runs); mean over the settled paths, (settled / 6), lost runs never settle.

| start | LTV-MPC | NMPC | OF-NMPC | RL | LTV-MPC (NMPC weights) |
|---|---|---|---|---|---|
| 30 cm, 45° | 1.47 s (6/6) | 1.45 s (6/6) | 6.26 s (6/6) | 1.25 s (6/6) | 1.45 s (6/6) |
| 30 cm, 90° | 2.00 s (6/6) | 1.53 s (6/6) | 6.44 s (6/6) | 1.46 s (6/6) | 1.77 s (6/6) |
| 30 cm, 135° | 2.75 s (6/6) | 2.22 s (6/6) | 8.50 s (6/6) | 2.76 s (6/6) | 2.52 s (6/6) |
| 30 cm, 170° | 3.27 s (6/6) | 2.66 s (6/6) | 9.60 s (6/6) | 3.49 s (6/6) | 3.05 s (6/6) |
| 100 cm, 45° | 4.44 s (6/6) | 3.98 s (6/6) | 14.31 s (6/6) | 4.63 s (6/6) | 4.40 s (6/6) |
| 100 cm, 90° | 5.54 s (6/6) | 3.82 s (6/6) | 13.12 s (6/6) | 6.50 s (6/6) | 5.67 s (6/6) |
| 100 cm, 135° | 7.17 s (6/6) | 3.93 s (6/6) | 13.98 s (6/6) | 6.67 s (6/6) | 12.14 s (4/6) |
| 100 cm, 170° | 8.90 s (6/6) | 3.86 s (6/6) | 13.55 s (6/6) | 6.56 s (6/6) | – s (0/6) |

Position / heading settling [s] (each band alone, held 2 s; mean over the paths where it settles) and the largest move-away distance d_away [mm] (max over the paths), 30 cm:

| heading error | LTV-MPC | NMPC | OF-NMPC | RL | LTV-MPC (NMPC weights) |
|---|---|---|---|---|---|
| 45° | 1.47 / 1.17, 0 | 1.45 / 1.17, 0 | 6.26 / 3.18, 0 | 1.25 / 1.11, 0 | 1.45 / 1.18, 0 |
| 90° | 2.00 / 1.68, 3 | 1.53 / 1.33, 0 | 6.44 / 5.02, 0 | 1.22 / 1.42, 0 | 1.77 / 1.53, 1 |
| 135° | 2.75 / 2.39, 30 | 2.22 / 1.99, 13 | 8.50 / 7.55, 17 | 1.33 / 2.76, 0 | 2.52 / 2.28, 28 |
| 170° | 3.27 / 2.95, 59 | 2.66 / 2.47, 21 | 9.58 / 8.92, 43 | 1.56 / 3.49, 0 | 3.05 / 2.82, 53 |

Position / heading settling [s] (each band alone, held 2 s; mean over the paths where it settles) and the largest move-away distance d_away [mm] (max over the paths), 100 cm:

| heading error | LTV-MPC | NMPC | OF-NMPC | RL | LTV-MPC (NMPC weights) |
|---|---|---|---|---|---|
| 45° | 4.44 / 3.11, 0 | 3.98 / 3.57, 0 | 14.31 / 8.60, 0 | 4.63 / 4.10, 0 | 4.40 / 3.11, 0 |
| 90° | 5.54 / 3.47, 100 | 3.82 / 3.64, 0 | 13.12 / 9.81, 0 | 5.17 / 6.50, 0 | 5.67 / 3.49, 165 |
| 135° | 7.17 / 4.62, 421 | 3.93 / 3.74, 0 | 13.98 / 12.09, 0 | 5.82 / 6.67, 0 | 12.14 / 6.49, 998 |
| 170° | 8.90 / 5.55, 755 | 3.86 / 3.66, 0 | 13.55 / 11.70, 0 | 5.27 / 6.56, 0 | – / –, 1000 |

OF-NMPC d̂ per start (6 paths): peak |d̂| per axis (max over the paths / mean over the paths) and the time from which |d̂_ξ|, |d̂_η| stay below 2× their tracking level until the end of the reference motion (mean over the paths where this happens, count). Tracking level: RMS of d̂ on the OF-NMPC's 0.10 m/s accuracy run of the byte-identical reference, after 3 s (per path; mean over the six: 0.227, 0.457, 0.002 N, N, N m).

| start | peak |d̂_ξ| [N] max / mean | peak |d̂_η| [N] | peak |d̂_ψ| [N m] | t(|d̂_ξ| < 2× level) [s] | t(|d̂_η| < 2× level) [s] |
|---|---|---|---|---|---|
| 30 cm, 45° | 6.7 / 3.5 | 13.6 / 11.8 | 2.05 / 1.65 | 5.28 (6/6) | 7.66 (6/6) |
| 30 cm, 90° | 13.3 / 8.9 | 11.7 / 9.5 | 3.43 / 3.35 | 7.09 (6/6) | 7.44 (6/6) |
| 30 cm, 135° | 32.6 / 20.9 | 19.6 / 16.8 | 7.40 / 7.25 | 9.03 (6/6) | 9.52 (6/6) |
| 30 cm, 170° | 45.0 / 28.8 | 25.7 / 21.1 | 11.09 / 10.86 | 9.12 (6/6) | 11.85 (6/6) |
| 100 cm, 45° | 87.0 / 65.4 | 117.0 / 108.4 | 6.28 / 5.39 | 14.90 (5/6) | 16.02 (6/6) |
| 100 cm, 90° | 116.6 / 74.1 | 78.9 / 64.8 | 13.87 / 9.78 | 13.47 (5/6) | 14.69 (6/6) |
| 100 cm, 135° | 114.8 / 97.6 | 28.9 / 21.9 | 21.15 / 18.22 | 16.87 (5/6) | 14.57 (6/6) |
| 100 cm, 170° | 108.0 / 88.7 | 23.3 / 17.8 | 20.27 / 17.72 | 16.23 (5/6) | 14.12 (6/6) |

Motor-curve check: share of control steps (until the end of the reference motion, 6 paths pooled) with at least one wheel applying less torque than commanded (|τ_i| < |u_i| − 1 mN m), and the total limited time over the 6 paths [% / s]:

| start | LTV-MPC | NMPC | OF-NMPC | RL | LTV-MPC (NMPC weights) |
|---|---|---|---|---|---|
| 30 cm, 45° | 3.38 % / 8.00 s | 3.49 % / 8.25 s | 4.06 % / 9.60 s | 29.13 % / 68.90 s | 3.40 % / 8.05 s |
| 30 cm, 90° | 4.73 % / 11.20 s | 3.55 % / 8.40 s | 4.12 % / 9.75 s | 28.34 % / 67.05 s | 4.21 % / 9.95 s |
| 30 cm, 135° | 6.72 % / 15.90 s | 5.39 % / 12.75 s | 6.47 % / 15.30 s | 31.54 % / 74.60 s | 6.11 % / 14.45 s |
| 30 cm, 170° | 7.99 % / 18.90 s | 6.40 % / 15.15 s | 9.62 % / 22.75 s | 31.60 % / 74.75 s | 7.44 % / 17.60 s |
| 100 cm, 45° | 10.80 % / 25.55 s | 9.72 % / 23.00 s | 19.45 % / 46.00 s | 33.00 % / 78.05 s | 10.72 % / 25.35 s |
| 100 cm, 90° | 13.61 % / 32.20 s | 9.43 % / 22.30 s | 15.60 % / 36.90 s | 35.15 % / 83.15 s | 13.97 % / 33.05 s |
| 100 cm, 135° | 17.76 % / 42.00 s | 9.74 % / 23.05 s | 16.59 % / 39.25 s | 35.40 % / 83.75 s | 34.52 % / 57.25 s |
| 100 cm, 170° | 22.13 % / 52.35 s | 9.47 % / 22.40 s | 15.32 % / 36.25 s | 35.21 % / 83.30 s | 100.00 % / 19.95 s |

Figure (b): circle, 100 cm / 135° (the OF-NMPC stays within the 2 m limit).

Figure data:
- (a) `step2_recovery/fig_a_settling_vs_heading.csv`;
- (b) `fig_b_timeseries_circle.csv` (the circle at 100 cm / 135°: x, y [m], position error [mm], heading error [°],
  max |u| [mN m], the curve-limited flag, d̂ [N, N, N m]);
- per-path tables: `table2_settling_mode.csv`, `table3_ofnmpc_dhat_per_path.csv`, `table4_curve_limited.csv`.

Observations:
- **Settling.** The TDK controllers' settling times equal the TDK report (`logs/eval/final_recovery_table.md`).
- **OF-NMPC.** It settles in all 48 runs (6/6 at every start) and is never lost, but more slowly than the other
  controllers:
  - 6.26–9.60 s at 30 cm, against 1.45–2.66 s for the NMPC;
  - 13.12–14.31 s at 100 cm, against 3.82–3.98 s for the NMPC.
  - Its position settles at 6.26–9.58 s (30 cm) and 13.12–14.31 s (100 cm), its heading at 3.18–8.92 s and
    8.60–12.09 s.
  - d_away is 0 mm at 100 cm and at most 43 mm at 30 cm / 170°.
- **Lost runs.** Only the supplementary LTV-MPC (NMPC weights) loses runs: 2 at 100 cm / 135° and 6 at 100 cm / 170°
  (`fig_a_settling_vs_heading.csv`, n_lost).
- **OF-NMPC d̂ peaks** (max over the paths):
  - |d̂_ξ|: 6.7–45.0 N at 30 cm and 87.0–116.6 N at 100 cm;
  - |d̂_η|: up to 117.0 N (100 cm / 45°);
  - |d̂_ψ|: up to 21.15 N m.
  - For comparison, the tracking level (RMS on the 0.10 m/s accuracy run) is 0.227 N, 0.457 N and 0.002 N m (mean
    over the six paths).
- **d̂ decay.** |d̂_ξ| stays below twice its tracking level from 5.28–9.12 s on (30 cm, all paths; mean per start)
  and from 13.47–16.87 s on (100 cm, mean per start over the paths where it happens). On the rose at 100 cm it does not stay below until the end of the reference, at any
  heading error (5/6; `table3_ofnmpc_dhat_per_path.csv`).
- **Curve-limited share of the steps:**
  - OF-NMPC: 4.06–9.62 % at 30 cm and 15.32–19.45 % at 100 cm;
  - NMPC: 3.49–6.40 % and 9.43–9.74 %;
  - LTV-MPC: 3.38–7.99 % and 10.80–22.13 %;
  - RL: 28.34–35.40 % at every start.

## 7. Tracking precision and control effort (thesis 7.3; Step 3)

Command: `python experiments/thesis/t6_step3_accuracy.py`. Logs: `logs/eval/thesis_accuracy/`. Cells are
RMSE / temporal std / max over the type's paths (`report_accuracy.type_stats`).

On the reference, --obs_noise, fixed heading, seed 0. Cells: RMSE / temporal std / max |·| (report_accuracy: RMSE and std averaged over the type's paths, max the largest); until the end of the reference motion, without 1 s after a corner and without a standing reference (< 1 mm/s). Lag: along the path (+ = behind), deviation: perpendicular.

### 0.05 m/s · position error [mm]

| type | controller | position total [mm] | lag [mm] | deviation [mm] |
|---|---|---|---|---|
| smooth | LTV-MPC | 1.70 / 0.68 / 4.58 | 1.53 / 0.74 / 4.05 | 0.74 / 0.74 / 3.48 |
| smooth | NMPC | 1.61 / 0.65 / 4.29 | 1.44 / 0.73 / 3.96 | 0.72 / 0.72 / 2.61 |
| smooth | OF-NMPC | 0.99 / 0.45 / 3.05 | 0.67 / 0.67 / 2.88 | 0.72 / 0.72 / 2.87 |
| smooth | RL | 0.90 / 0.41 / 2.67 | 0.63 / 0.61 / 2.46 | 0.64 / 0.63 / 2.55 |
| smooth | LTV-MPC (NMPC weights) | 1.62 / 0.65 / 4.30 | 1.44 / 0.73 / 3.97 | 0.73 / 0.73 / 3.44 |
| sharp corners | LTV-MPC | 1.69 / 0.73 / 4.05 | 1.58 / 0.82 / 3.95 | 0.61 / 0.60 / 2.21 |
| sharp corners | NMPC | 1.60 / 0.71 / 3.90 | 1.48 / 0.81 / 3.85 | 0.61 / 0.60 / 2.28 |
| sharp corners | OF-NMPC | 0.99 / 0.47 / 3.17 | 0.75 / 0.74 / 3.00 | 0.64 / 0.63 / 2.43 |
| sharp corners | RL | 0.91 / 0.42 / 2.86 | 0.65 / 0.62 / 2.46 | 0.64 / 0.64 / 2.34 |
| sharp corners | LTV-MPC (NMPC weights) | 1.58 / 0.69 / 4.35 | 1.45 / 0.79 / 4.17 | 0.61 / 0.60 / 2.62 |
| tight | LTV-MPC | 1.78 / 0.69 / 4.37 | 1.59 / 0.73 / 4.16 | 0.80 / 0.79 / 2.68 |
| tight | NMPC | 1.69 / 0.67 / 4.02 | 1.50 / 0.73 / 3.91 | 0.78 / 0.78 / 2.95 |
| tight | OF-NMPC | 1.25 / 0.58 / 4.05 | 0.90 / 0.74 / 3.76 | 0.87 / 0.80 / 3.05 |
| tight | RL | 0.91 / 0.43 / 2.43 | 0.62 / 0.60 / 2.36 | 0.67 / 0.67 / 2.19 |
| tight | LTV-MPC (NMPC weights) | 1.68 / 0.65 / 3.83 | 1.48 / 0.71 / 3.82 | 0.79 / 0.78 / 2.83 |

### 0.05 m/s · velocity [mm/s], heading [°] and yaw-rate [°/s] errors

| type | controller | velocity total [mm/s] | velocity along [mm/s] | velocity across [mm/s] | heading [deg] | yaw rate [deg/s] |
|---|---|---|---|---|---|---|
| smooth | LTV-MPC | 10.78 / 4.93 / 31.25 | 7.67 / 7.67 / 26.57 | 7.57 / 7.57 / 28.58 | 0.11 / 0.11 / 0.40 | 2.65 / 2.65 / 10.43 |
| smooth | NMPC | 11.33 / 5.16 / 33.00 | 8.09 / 8.09 / 28.93 | 7.93 / 7.93 / 32.52 | 0.12 / 0.12 / 0.50 | 2.59 / 2.59 / 10.51 |
| smooth | OF-NMPC | 11.52 / 5.26 / 33.09 | 8.26 / 8.26 / 27.50 | 8.02 / 8.02 / 28.77 | 0.11 / 0.11 / 0.48 | 2.62 / 2.62 / 9.23 |
| smooth | RL | 16.49 / 7.59 / 58.27 | 12.09 / 12.08 / 49.84 | 11.20 / 11.20 / 46.31 | 0.99 / 0.96 / 2.44 | 38.23 / 38.23 / 73.70 |
| smooth | LTV-MPC (NMPC weights) | 11.33 / 5.20 / 33.62 | 8.10 / 8.10 / 28.74 | 7.93 / 7.93 / 30.63 | 0.12 / 0.12 / 0.47 | 2.60 / 2.60 / 10.30 |
| sharp corners | LTV-MPC | 10.90 / 4.99 / 33.00 | 8.07 / 8.07 / 27.77 | 7.31 / 7.31 / 28.60 | 0.10 / 0.10 / 0.36 | 2.63 / 2.63 / 10.70 |
| sharp corners | NMPC | 11.49 / 5.26 / 34.90 | 8.53 / 8.53 / 29.00 | 7.70 / 7.70 / 29.76 | 0.10 / 0.10 / 0.48 | 2.43 / 2.43 / 8.64 |
| sharp corners | OF-NMPC | 11.57 / 5.26 / 35.69 | 8.48 / 8.48 / 30.46 | 7.86 / 7.86 / 34.52 | 0.10 / 0.10 / 0.42 | 2.43 / 2.43 / 9.14 |
| sharp corners | RL | 16.23 / 7.47 / 55.11 | 12.01 / 11.99 / 45.37 | 10.90 / 10.90 / 37.80 | 0.94 / 0.91 / 2.48 | 36.60 / 36.60 / 73.71 |
| sharp corners | LTV-MPC (NMPC weights) | 11.50 / 5.28 / 35.90 | 8.47 / 8.47 / 28.67 | 7.77 / 7.77 / 32.35 | 0.10 / 0.10 / 0.42 | 2.40 / 2.40 / 8.46 |
| tight | LTV-MPC | 10.79 / 4.89 / 28.98 | 7.82 / 7.82 / 25.86 | 7.44 / 7.43 / 27.03 | 0.11 / 0.11 / 0.39 | 2.68 / 2.68 / 9.03 |
| tight | NMPC | 11.43 / 5.12 / 31.10 | 8.22 / 8.22 / 27.23 | 7.93 / 7.93 / 28.11 | 0.12 / 0.12 / 0.40 | 2.58 / 2.58 / 9.71 |
| tight | OF-NMPC | 11.30 / 5.04 / 29.36 | 8.11 / 8.11 / 27.80 | 7.87 / 7.87 / 26.91 | 0.12 / 0.12 / 0.43 | 2.68 / 2.68 / 8.44 |
| tight | RL | 16.16 / 7.46 / 44.50 | 11.43 / 11.42 / 37.14 | 11.42 / 11.42 / 44.49 | 0.98 / 0.95 / 2.35 | 37.80 / 37.80 / 75.67 |
| tight | LTV-MPC (NMPC weights) | 11.26 / 5.08 / 31.61 | 8.11 / 8.11 / 26.27 | 7.81 / 7.80 / 25.47 | 0.12 / 0.12 / 0.40 | 2.66 / 2.66 / 9.80 |

### 0.10 m/s · position error [mm]

| type | controller | position total [mm] | lag [mm] | deviation [mm] |
|---|---|---|---|---|
| smooth | LTV-MPC | 3.26 / 1.03 / 5.92 | 3.13 / 1.08 / 5.87 | 0.90 / 0.89 / 3.73 |
| smooth | NMPC | 3.05 / 0.98 / 5.70 | 2.92 / 1.04 / 5.67 | 0.87 / 0.86 / 4.10 |
| smooth | OF-NMPC | 1.45 / 0.69 / 3.89 | 0.90 / 0.79 / 3.44 | 1.13 / 1.00 / 3.58 |
| smooth | RL | 0.93 / 0.43 / 2.81 | 0.70 / 0.62 / 2.80 | 0.60 / 0.60 / 2.52 |
| smooth | LTV-MPC (NMPC weights) | 3.05 / 0.98 / 5.65 | 2.92 / 1.03 / 5.63 | 0.87 / 0.86 / 3.88 |
| sharp corners | LTV-MPC | 3.21 / 1.12 / 5.94 | 3.14 / 1.16 / 5.93 | 0.63 / 0.62 / 1.96 |
| sharp corners | NMPC | 2.97 / 1.06 / 5.63 | 2.90 / 1.10 / 5.53 | 0.64 / 0.62 / 2.12 |
| sharp corners | OF-NMPC | 1.52 / 0.78 / 4.72 | 1.19 / 0.92 / 3.47 | 0.92 / 0.80 / 4.17 |
| sharp corners | RL | 0.97 / 0.50 / 4.74 | 0.73 / 0.69 / 4.29 | 0.64 / 0.64 / 3.81 |
| sharp corners | LTV-MPC (NMPC weights) | 2.99 / 1.07 / 5.79 | 2.92 / 1.12 / 5.69 | 0.65 / 0.63 / 2.05 |
| tight | LTV-MPC | 3.45 / 1.00 / 6.04 | 3.25 / 1.00 / 5.68 | 1.15 / 1.12 / 3.68 |
| tight | NMPC | 3.21 / 0.96 / 5.62 | 3.02 / 0.96 / 5.42 | 1.09 / 1.07 / 3.36 |
| tight | OF-NMPC | 2.83 / 1.13 / 6.33 | 2.44 / 1.12 / 6.26 | 1.41 / 1.22 / 3.81 |
| tight | RL | 1.03 / 0.50 / 3.64 | 0.79 / 0.67 / 3.58 | 0.66 / 0.65 / 2.36 |
| tight | LTV-MPC (NMPC weights) | 3.21 / 0.96 / 5.72 | 3.01 / 0.96 / 5.34 | 1.12 / 1.09 / 3.41 |

### 0.10 m/s · velocity [mm/s], heading [°] and yaw-rate [°/s] errors

| type | controller | velocity total [mm/s] | velocity along [mm/s] | velocity across [mm/s] | heading [deg] | yaw rate [deg/s] |
|---|---|---|---|---|---|---|
| smooth | LTV-MPC | 10.71 / 4.91 / 28.65 | 7.56 / 7.56 / 25.49 | 7.58 / 7.57 / 25.88 | 0.08 / 0.08 / 0.31 | 2.77 / 2.77 / 10.01 |
| smooth | NMPC | 11.34 / 5.25 / 29.69 | 8.07 / 8.07 / 26.94 | 7.97 / 7.96 / 27.11 | 0.08 / 0.08 / 0.32 | 2.60 / 2.60 / 8.29 |
| smooth | OF-NMPC | 11.33 / 5.23 / 29.00 | 8.07 / 8.07 / 27.28 | 7.94 / 7.94 / 26.16 | 0.09 / 0.09 / 0.46 | 2.66 / 2.66 / 9.24 |
| smooth | RL | 15.11 / 7.18 / 46.89 | 11.17 / 11.11 / 44.77 | 10.17 / 10.17 / 42.39 | 0.85 / 0.82 / 2.46 | 29.41 / 29.41 / 68.61 |
| smooth | LTV-MPC (NMPC weights) | 11.32 / 5.22 / 29.52 | 8.01 / 8.00 / 26.29 | 8.00 / 8.00 / 25.86 | 0.08 / 0.08 / 0.32 | 2.59 / 2.59 / 9.14 |
| sharp corners | LTV-MPC | 10.38 / 4.78 / 30.47 | 7.63 / 7.63 / 26.11 | 7.02 / 7.02 / 24.99 | 0.07 / 0.07 / 0.24 | 2.56 / 2.56 / 8.64 |
| sharp corners | NMPC | 11.07 / 5.15 / 31.26 | 8.07 / 8.07 / 26.31 | 7.58 / 7.58 / 26.54 | 0.07 / 0.07 / 0.27 | 2.26 / 2.26 / 8.35 |
| sharp corners | OF-NMPC | 11.15 / 5.26 / 32.81 | 8.11 / 8.11 / 26.99 | 7.63 / 7.63 / 28.04 | 0.07 / 0.07 / 0.27 | 2.35 / 2.35 / 8.57 |
| sharp corners | RL | 15.80 / 8.57 / 91.67 | 12.11 / 12.02 / 76.57 | 10.12 / 10.12 / 78.45 | 0.83 / 0.81 / 2.44 | 28.90 / 28.90 / 64.85 |
| sharp corners | LTV-MPC (NMPC weights) | 11.14 / 5.13 / 31.26 | 8.14 / 8.14 / 26.29 | 7.59 / 7.59 / 26.13 | 0.07 / 0.07 / 0.27 | 2.26 / 2.26 / 10.72 |
| tight | LTV-MPC | 11.61 / 5.38 / 30.67 | 7.88 / 7.84 / 25.19 | 8.52 / 8.33 / 26.67 | 0.08 / 0.08 / 0.38 | 2.61 / 2.61 / 7.70 |
| tight | NMPC | 12.09 / 5.48 / 31.79 | 8.28 / 8.24 / 28.63 | 8.81 / 8.65 / 27.53 | 0.09 / 0.09 / 0.40 | 2.49 / 2.49 / 8.10 |
| tight | OF-NMPC | 12.11 / 5.49 / 32.83 | 8.26 / 8.25 / 29.24 | 8.86 / 8.74 / 32.27 | 0.09 / 0.09 / 0.36 | 2.55 / 2.55 / 9.11 |
| tight | RL | 15.02 / 7.15 / 50.60 | 10.52 / 10.47 / 47.09 | 10.71 / 10.71 / 42.38 | 0.82 / 0.80 / 2.63 | 27.05 / 27.05 / 60.95 |
| tight | LTV-MPC (NMPC weights) | 12.14 / 5.54 / 31.30 | 8.26 / 8.22 / 26.50 | 8.90 / 8.75 / 27.51 | 0.09 / 0.09 / 0.45 | 2.43 / 2.43 / 8.70 |

### 0.12 m/s · position error [mm]

| type | controller | position total [mm] | lag [mm] | deviation [mm] |
|---|---|---|---|---|
| smooth | LTV-MPC | 3.80 / 1.19 / 6.80 | 3.66 / 1.24 / 6.80 | 1.01 / 0.99 / 3.36 |
| smooth | NMPC | 3.53 / 1.12 / 6.36 | 3.39 / 1.17 / 6.33 | 0.98 / 0.96 / 3.49 |
| smooth | OF-NMPC | 1.73 / 0.82 / 5.65 | 1.08 / 0.88 / 4.49 | 1.35 / 1.15 / 3.89 |
| smooth | RL | 0.95 / 0.44 / 3.23 | 0.75 / 0.63 / 2.75 | 0.58 / 0.57 / 3.04 |
| smooth | LTV-MPC (NMPC weights) | 3.54 / 1.13 / 6.43 | 3.40 / 1.18 / 6.43 | 0.97 / 0.95 / 3.43 |
| sharp corners | LTV-MPC | 3.71 / 1.31 / 7.04 | 3.65 / 1.35 / 6.92 | 0.63 / 0.62 / 1.93 |
| sharp corners | NMPC | 3.46 / 1.24 / 6.55 | 3.39 / 1.27 / 6.42 | 0.66 / 0.64 / 1.97 |
| sharp corners | OF-NMPC | 1.72 / 0.83 / 4.89 | 1.39 / 0.95 / 4.57 | 0.99 / 0.82 / 4.52 |
| sharp corners | RL | 1.07 / 0.61 / 5.19 | 0.89 / 0.81 / 5.13 | 0.58 / 0.58 / 3.03 |
| sharp corners | LTV-MPC (NMPC weights) | 3.44 / 1.22 / 6.47 | 3.38 / 1.26 / 6.36 | 0.64 / 0.63 / 2.02 |
| tight | LTV-MPC | 4.06 / 1.21 / 6.71 | 3.80 / 1.20 / 6.53 | 1.40 / 1.32 / 4.26 |
| tight | NMPC | 3.76 / 1.12 / 6.19 | 3.54 / 1.13 / 6.05 | 1.26 / 1.21 / 3.68 |
| tight | OF-NMPC | 3.40 / 1.33 / 7.60 | 3.01 / 1.28 / 7.51 | 1.52 / 1.40 / 4.23 |
| tight | RL | 1.20 / 0.61 / 3.60 | 0.99 / 0.78 / 3.48 | 0.68 / 0.68 / 2.14 |
| tight | LTV-MPC (NMPC weights) | 3.79 / 1.14 / 6.35 | 3.55 / 1.15 / 6.18 | 1.31 / 1.25 / 3.86 |

### 0.12 m/s · velocity [mm/s], heading [°] and yaw-rate [°/s] errors

| type | controller | velocity total [mm/s] | velocity along [mm/s] | velocity across [mm/s] | heading [deg] | yaw rate [deg/s] |
|---|---|---|---|---|---|---|
| smooth | LTV-MPC | 10.52 / 4.83 / 28.77 | 7.42 / 7.41 / 25.08 | 7.46 / 7.45 / 27.84 | 0.08 / 0.08 / 0.38 | 2.81 / 2.81 / 10.06 |
| smooth | NMPC | 11.29 / 5.15 / 28.52 | 7.95 / 7.94 / 25.82 | 8.00 / 8.00 / 27.22 | 0.09 / 0.08 / 0.37 | 2.56 / 2.56 / 8.44 |
| smooth | OF-NMPC | 11.34 / 5.21 / 29.64 | 7.98 / 7.98 / 27.20 | 8.06 / 8.06 / 28.15 | 0.09 / 0.09 / 0.43 | 2.56 / 2.56 / 8.38 |
| smooth | RL | 14.74 / 6.90 / 40.74 | 11.03 / 10.97 / 38.35 | 9.75 / 9.75 / 35.96 | 0.79 / 0.77 / 2.39 | 25.19 / 25.19 / 65.70 |
| smooth | LTV-MPC (NMPC weights) | 11.26 / 5.16 / 29.05 | 7.96 / 7.95 / 27.00 | 7.96 / 7.95 / 26.46 | 0.08 / 0.08 / 0.33 | 2.56 / 2.56 / 8.67 |
| sharp corners | LTV-MPC | 10.39 / 4.78 / 32.04 | 7.64 / 7.64 / 31.99 | 7.03 / 7.03 / 28.65 | 0.07 / 0.07 / 0.26 | 2.57 / 2.57 / 8.98 |
| sharp corners | NMPC | 11.12 / 5.13 / 33.62 | 8.13 / 8.13 / 33.54 | 7.58 / 7.58 / 31.19 | 0.07 / 0.07 / 0.26 | 2.38 / 2.38 / 8.14 |
| sharp corners | OF-NMPC | 11.09 / 4.94 / 31.84 | 8.01 / 8.01 / 26.54 | 7.66 / 7.66 / 31.48 | 0.07 / 0.07 / 0.28 | 2.34 / 2.34 / 9.96 |
| sharp corners | RL | 16.03 / 9.27 / 99.03 | 12.55 / 12.44 / 99.01 | 9.88 / 9.87 / 72.25 | 0.80 / 0.78 / 2.59 | 25.23 / 25.23 / 64.50 |
| sharp corners | LTV-MPC (NMPC weights) | 11.10 / 5.10 / 30.10 | 8.25 / 8.25 / 27.93 | 7.42 / 7.42 / 28.89 | 0.07 / 0.07 / 0.27 | 2.50 / 2.50 / 8.54 |
| tight | LTV-MPC | 12.02 / 5.50 / 29.70 | 7.74 / 7.64 / 29.41 | 9.18 / 8.82 / 27.92 | 0.09 / 0.09 / 0.46 | 2.71 / 2.71 / 9.26 |
| tight | NMPC | 12.52 / 5.71 / 33.29 | 8.17 / 8.09 / 29.72 | 9.46 / 9.17 / 28.51 | 0.09 / 0.09 / 0.37 | 2.28 / 2.28 / 8.12 |
| tight | OF-NMPC | 12.54 / 5.66 / 30.79 | 8.10 / 8.09 / 28.51 | 9.57 / 9.31 / 29.41 | 0.08 / 0.08 / 0.35 | 2.27 / 2.27 / 7.23 |
| tight | RL | 15.13 / 7.23 / 49.08 | 10.98 / 10.91 / 47.01 | 10.41 / 10.40 / 48.22 | 0.79 / 0.76 / 2.28 | 22.60 / 22.60 / 64.35 |
| tight | LTV-MPC (NMPC weights) | 12.61 / 5.77 / 31.33 | 8.20 / 8.12 / 30.00 | 9.56 / 9.26 / 27.81 | 0.09 / 0.09 / 0.37 | 2.36 / 2.36 / 8.01 |

### Control effort (evalcore.effort: commanded torques, all wheels, until the end of the reference motion; RMS and Δu RMS averaged over the 10 paths, peak the largest, curve-limited share of all steps)

| speed | controller | RMS torque [mN m] | Δu RMS [mN m] | peak |u| [mN m] | curve-limited steps [%] |
|---|---|---|---|---|---|
| 0.05 m/s | LTV-MPC | 5.11 | 7.28 | 33.6 | 0.000 |
| 0.05 m/s | NMPC | 5.39 | 7.81 | 34.3 | 0.000 |
| 0.05 m/s | OF-NMPC | 5.43 | 7.88 | 35.0 | 0.000 |
| 0.05 m/s | RL | 24.02 | 35.31 | 85.4 | 15.270 |
| 0.05 m/s | LTV-MPC (NMPC weights) | 5.39 | 7.81 | 35.6 | 0.000 |
| 0.10 m/s | LTV-MPC | 6.90 | 7.77 | 78.3 | 0.000 |
| 0.10 m/s | NMPC | 7.12 | 8.26 | 77.4 | 0.000 |
| 0.10 m/s | OF-NMPC | 7.18 | 8.32 | 77.2 | 0.000 |
| 0.10 m/s | RL | 21.03 | 29.12 | 93.9 | 27.993 |
| 0.10 m/s | LTV-MPC (NMPC weights) | 7.12 | 8.26 | 78.5 | 0.000 |
| 0.12 m/s | LTV-MPC | 7.62 | 7.81 | 96.9 | 0.000 |
| 0.12 m/s | NMPC | 7.81 | 8.25 | 97.2 | 0.051 |
| 0.12 m/s | OF-NMPC | 7.86 | 8.29 | 96.6 | 0.000 |
| 0.12 m/s | RL | 19.61 | 26.16 | 85.9 | 28.752 |
| 0.12 m/s | LTV-MPC (NMPC weights) | 7.83 | 8.28 | 97.1 | 0.000 |

### Seed spread at 0.10 m/s (seeds 0, 1, 2; RMSE averaged over the type's paths): mean ± std (range) – position [mm], lag [mm], heading [°]

| type | controller | position | lag | heading |
|---|---|---|---|---|
| smooth | LTV-MPC | 3.246 ± 0.037 (0.069) | 3.112 ± 0.041 (0.077) | 0.083 ± 0.001 (0.002) |
| smooth | NMPC | 3.025 ± 0.042 (0.074) | 2.894 ± 0.043 (0.075) | 0.088 ± 0.003 (0.005) |
| smooth | OF-NMPC | 1.430 ± 0.036 (0.062) | 0.896 ± 0.024 (0.048) | 0.088 ± 0.001 (0.003) |
| smooth | RL | 0.928 ± 0.002 (0.003) | 0.705 ± 0.006 (0.012) | 0.850 ± 0.007 (0.013) |
| sharp corners | LTV-MPC | 3.184 ± 0.030 (0.057) | 3.122 ± 0.025 (0.046) | 0.069 ± 0.002 (0.003) |
| sharp corners | NMPC | 2.964 ± 0.020 (0.036) | 2.896 ± 0.017 (0.033) | 0.070 ± 0.001 (0.002) |
| sharp corners | OF-NMPC | 1.503 ± 0.016 (0.029) | 1.193 ± 0.045 (0.089) | 0.075 ± 0.003 (0.006) |
| sharp corners | RL | 0.976 ± 0.008 (0.013) | 0.752 ± 0.020 (0.039) | 0.827 ± 0.007 (0.012) |
| tight | LTV-MPC | 3.422 ± 0.030 (0.058) | 3.219 ± 0.029 (0.056) | 0.085 ± 0.004 (0.007) |
| tight | NMPC | 3.176 ± 0.034 (0.063) | 2.980 ± 0.035 (0.063) | 0.092 ± 0.003 (0.006) |
| tight | OF-NMPC | 2.796 ± 0.031 (0.061) | 2.388 ± 0.048 (0.083) | 0.088 ± 0.003 (0.006) |
| tight | RL | 1.037 ± 0.012 (0.021) | 0.809 ± 0.014 (0.029) | 0.825 ± 0.015 (0.031) |
| all | LTV-MPC | 3.280 ± 0.031 (0.058) | 3.147 ± 0.030 (0.057) | 0.080 ± 0.002 (0.003) |
| all | NMPC | 3.052 ± 0.030 (0.057) | 2.920 ± 0.029 (0.055) | 0.084 ± 0.001 (0.003) |
| all | OF-NMPC | 1.861 ± 0.023 (0.046) | 1.433 ± 0.028 (0.051) | 0.084 ± 0.001 (0.002) |
| all | RL | 0.975 ± 0.003 (0.007) | 0.751 ± 0.011 (0.020) | 0.835 ± 0.004 (0.008) |

|u| histogram: commanded torques of all wheels on the report_accuracy samples, bins of 2 mN m from 0 to 200 mN m and one bin 200–2000 mN m; 'reference' = the reference torques at the same samples (NMPC lane).

Figure data:
- (a) `step3_accuracy/fig_a_position_errors.csv`;
- (b) `fig_b_velocity_yawrate_errors.csv`;
- (c) `fig_c_u_histogram.csv`;
- all series in `errors_by_type.csv`;
- effort in `effort.csv`;
- seeds in `seed_spread_s100.csv`.

Observations:
- **Cross-check.** The TDK controllers' numbers equal `logs/eval/final_accuracy_table.md`.
- **Position RMSE at 0.10 m/s, all ten paths** (mean over seeds 0–2): LTV-MPC 3.280 mm, NMPC 3.052 mm, OF-NMPC
  1.861 mm, RL 0.975 mm.
- **Lag RMSE:** 3.147, 2.920, 1.433 and 0.751 mm respectively.
- **Seed spread.** The std over the three seeds is at most 0.048 mm in position and lag for every controller and
  path type.
- **OF-NMPC vs NMPC, position RMSE by path type.**
  - At 0.10 m/s the OF-NMPC's position RMSE is lower than the NMPC's on every type: smooth 1.430 vs 3.025 mm, sharp
    corners 1.503 vs 2.964 mm, tight 2.796 vs 3.176 mm.
  - Its deviation RMSE is higher than the NMPC's at all three speeds on every type, e.g. at 0.10 m/s smooth 1.13
    vs 0.87 mm, tight 1.41 vs 1.09 mm (`errors_by_type.csv`, series dev).
- **Heading RMSE:** 0.080–0.084° for the three MPCs, 0.835° for the RL (seed means, 0.10 m/s).
- **Velocity and yaw rate.** The RL's velocity RMSE is 15.02–15.80 mm/s against 10.38–12.14 mm/s for the MPCs, and
  its yaw-rate RMSE is 27.05–29.41 °/s against 2.26–2.77 °/s (0.10 m/s; type means in `errors_by_type.csv`).
- **Effort at 0.10 m/s:**
  - RMS torque: LTV-MPC 6.90, NMPC 7.12, OF-NMPC 7.18, RL 21.03 mN m;
  - Δu RMS: 7.77, 8.26, 8.32 and 29.12 mN m;
  - curve-limited steps: 0.000 % for the MPCs and 27.993 % for the RL. At 0.12 m/s the NMPC has 0.051 %.

## 8. Robustness to mass and roller friction (thesis 7.4; Step 4)

Command: `python experiments/thesis/t6_step4_robustness.py`. Logs: `logs/eval/thesis_robustness/`.

On the reference, --obs_noise, 0.10 m/s, the 10 test paths; one parameter at a time, the other nominal (mass scale 1.0, friction 0.9; nominal column = the accuracy run). The MPC models stay nominal. Cells: position RMSE / lag RMSE [mm] (report_accuracy samples, RMSE per path, mean over the 10 paths).

### mass scale [-]

| controller | 0.6 | 0.8 | 1 (nominal) | 1.2 | 1.4 |
|---|---|---|---|---|---|
| LTV-MPC | 2.44 / 2.26 | 2.86 / 2.71 | 3.30 / 3.17 | 3.75 / 3.62 | 4.20 / 4.07 |
| NMPC | 2.30 / 2.12 | 2.67 / 2.52 | 3.08 / 2.94 | 3.49 / 3.37 | 3.90 / 3.78 |
| OF-NMPC | 1.52 / 1.16 | 1.69 / 1.30 | 1.89 / 1.45 | 2.09 / 1.60 | 2.30 / 1.76 |
| RL | 1.14 / 0.94 | 1.04 / 0.83 | 0.97 / 0.74 | 0.94 / 0.69 | 0.96 / 0.71 |
| LTV-MPC (NMPC weights) | 2.30 / 2.12 | 2.67 / 2.52 | 3.08 / 2.94 | 3.49 / 3.36 | 3.91 / 3.79 |

### roller friction coefficient [-]

| controller | 0.3 | 0.5 | 0.7 | 0.9 (nominal) | 1.1 |
|---|---|---|---|---|---|
| LTV-MPC | 3.25 / 3.12 | 3.27 / 3.14 | 3.29 / 3.16 | 3.30 / 3.17 | 3.31 / 3.18 |
| NMPC | 3.03 / 2.90 | 3.05 / 2.92 | 3.07 / 2.94 | 3.08 / 2.94 | 3.09 / 2.95 |
| OF-NMPC | 1.84 / 1.42 | 1.87 / 1.44 | 1.88 / 1.44 | 1.89 / 1.45 | 1.89 / 1.46 |
| RL | 0.99 / 0.73 | 0.96 / 0.73 | 0.96 / 0.73 | 0.97 / 0.74 | 0.97 / 0.74 |
| LTV-MPC (NMPC weights) | 3.03 / 2.89 | 3.05 / 2.92 | 3.07 / 2.94 | 3.08 / 2.94 | 3.09 / 2.95 |

Slope of the RMSE against the mass scale (least squares over 0.6 … 1.4) [mm per unit mass scale]:

| controller | position | lag |
|---|---|---|
| LTV-MPC | 2.204 | 2.266 |
| NMPC | 2.020 | 2.086 |
| OF-NMPC | 0.980 | 0.754 |
| RL | -0.228 | -0.301 |
| LTV-MPC (NMPC weights) | 2.024 | 2.092 |

Figure data: `step4_robustness/fig_robustness.csv` (position and lag RMSE [mm], max [mm], lost runs per condition),
`mass_slope.csv`.

Observations:
- **Cross-check.** The TDK controllers' position RMSE equals `logs/eval/final_robustness_table.md`.
- **Mass scale 0.6 → 1.4, position RMSE:**
  - LTV-MPC 2.44 → 4.20 mm (slope 2.204 mm per unit mass scale);
  - NMPC 2.30 → 3.90 mm (2.020);
  - OF-NMPC 1.52 → 2.30 mm (0.980);
  - RL 1.14 → 0.96 mm (−0.228).
- **Friction 0.3 → 1.1:** position RMSE changes by at most 0.06 mm for every controller (LTV-MPC 3.25–3.31,
  NMPC 3.03–3.09, OF-NMPC 1.84–1.89, RL 0.96–0.99 mm).
- **Lost runs:** no run is lost in any robustness condition (`fig_robustness.csv`, n_lost).

## 9. Effect of the offset-free extension (thesis 7.5; Step 5)

Command: `python experiments/thesis/t6_step5_offsetfree.py`. Only the NMPC and OF-NMPC logs of Steps 2–4 are used.

### 1. Lag removal

Lag RMSE [mm] (mean signed lag [mm], + = behind) per path type and speed:

| path type | NMPC 0.05 | OF-NMPC 0.05 | NMPC 0.10 | OF-NMPC 0.10 | NMPC 0.12 | OF-NMPC 0.12 |
|---|---|---|---|---|---|---|
| smooth | 1.44 (+1.24) | 0.67 (+0.04) | 2.92 (+2.73) | 0.90 (+0.43) | 3.39 (+3.18) | 1.08 (+0.62) |
| sharp corners | 1.48 (+1.24) | 0.75 (+0.12) | 2.90 (+2.68) | 1.19 (+0.72) | 3.39 (+3.14) | 1.39 (+0.97) |
| tight | 1.50 (+1.31) | 0.90 (+0.50) | 3.02 (+2.86) | 2.44 (+2.16) | 3.54 (+3.35) | 3.01 (+2.72) |

Lag RMSE [mm] (mean signed lag) against the mass scale, mean over the 10 paths, 0.10 m/s:

| controller | 0.6 | 0.8 | 1 | 1.2 | 1.4 |
|---|---|---|---|---|---|
| NMPC | 2.12 (+1.89) | 2.52 (+2.32) | 2.94 (+2.75) | 3.37 (+3.19) | 3.78 (+3.61) |
| OF-NMPC | 1.16 (+0.73) | 1.30 (+0.89) | 1.45 (+1.04) | 1.60 (+1.18) | 1.76 (+1.33) |

### 2. d̂ against the identified resistance law

Law: the body-frame fit (results/thesis/02_rolling_resistance/fit_coefficients.json, model_rr.body_law_from_fit) evaluated at the measured body velocity with mg × the run's mass scale, as the force it exerts ON the robot (−w_rr; d̂ is a force on the robot, so d̂ ≈ −w_rr if the resistance is the only model error). Steady samples (evalcore.steady_mask). k = least-squares ratio d̂/law through the origin, pooled over the group (± std of the per-path k), R² of d̂ ≈ k·law. k_f, R²_f: the same against the law passed through the estimator's own update (law_filtered: f_k = f_k−1 + λ(law − f_k−1), f_0 = 0, time constant T/λ = 2.5 s). Units N, N, N m.

| group | paths | d̂_ξ mean / law_ξ mean | k_ξ (± std) | R²_ξ | k_f,ξ / R²_f,ξ | d̂_η mean / law_η mean | k_η (± std) | R²_η | k_f,η / R²_f,η | d̂_ψ mean / law_ψ mean | law_ψ RMS |
|---|---|---|---|---|---|---|---|---|---|---|---|
| smooth @ 0.05 m/s | 4 | -0.022 / -0.017 | 0.90 (± 0.08) | 0.88 | 1.01 / 0.98 | -0.009 / -0.003 | 0.83 (± 0.16) | 0.88 | 0.94 / 0.99 | 0.0011 / -0.0001 | 0.0291 |
| sharp corners @ 0.05 m/s | 3 | -0.006 / -0.006 | 0.83 (± 0.06) | 0.84 | 1.02 / 0.99 | -0.012 / -0.014 | 0.83 (± 0.21) | 0.85 | 1.00 / 0.99 | 0.0004 / -0.0005 | 0.0288 |
| tight @ 0.05 m/s | 3 | -0.038 / -0.043 | 0.66 (± 0.09) | 0.67 | 0.92 / 0.97 | -0.006 / 0.007 | 0.54 (± 0.13) | 0.57 | 0.93 / 0.99 | -0.0004 / -0.0002 | 0.0294 |
| smooth @ 0.10 m/s | 4 | -0.018 / -0.025 | 0.80 (± 0.08) | 0.86 | 0.96 / 1.00 | -0.015 / -0.006 | 0.82 (± 0.16) | 0.85 | 0.97 / 1.00 | 0.0002 / 0.0001 | 0.0292 |
| sharp corners @ 0.10 m/s | 3 | -0.000 / 0.008 | 0.75 (± 0.10) | 0.85 | 0.98 / 1.00 | -0.025 / -0.029 | 0.81 (± 0.17) | 0.87 | 1.00 / 1.00 | 0.0018 / -0.0001 | 0.0289 |
| tight @ 0.10 m/s | 3 | -0.085 / -0.095 | 0.41 (± 0.34) | 0.31 | 0.92 / 0.99 | -0.021 / 0.003 | 0.22 (± 0.09) | 0.20 | 0.96 / 1.00 | -0.0003 / 0.0007 | 0.0291 |
| smooth @ 0.12 m/s | 4 | -0.014 / -0.023 | 0.77 (± 0.10) | 0.83 | 0.96 / 1.00 | -0.025 / -0.005 | 0.79 (± 0.18) | 0.81 | 0.97 / 1.00 | -0.0003 / -0.0003 | 0.0290 |
| sharp corners @ 0.12 m/s | 3 | 0.007 / 0.018 | 0.72 (± 0.11) | 0.82 | 0.98 / 1.00 | -0.029 / -0.032 | 0.78 (± 0.18) | 0.86 | 1.00 / 1.00 | 0.0014 / 0.0008 | 0.0283 |
| tight @ 0.12 m/s | 3 | -0.102 / -0.113 | 0.37 (± 0.35) | 0.25 | 0.92 / 0.99 | -0.030 / -0.003 | 0.15 (± 0.06) | 0.13 | 0.96 / 1.00 | -0.0015 / -0.0003 | 0.0276 |
| mass 0.6 @ 0.10 m/s | 10 | -0.012 / -0.016 | 0.71 (± 0.27) | 0.73 | 0.98 / 0.99 | -0.013 / -0.007 | 0.88 (± 0.36) | 0.72 | 1.23 / 1.00 | 0.0002 / -0.0000 | 0.0218 |
| mass 0.8 @ 0.10 m/s | 10 | -0.019 / -0.021 | 0.72 (± 0.26) | 0.77 | 0.96 / 1.00 | -0.015 / -0.009 | 0.79 (± 0.31) | 0.74 | 1.08 / 1.00 | 0.0003 / -0.0000 | 0.0247 |
| mass 1 @ 0.10 m/s | 10 | -0.024 / -0.027 | 0.73 (± 0.25) | 0.79 | 0.96 / 1.00 | -0.019 / -0.011 | 0.72 (± 0.28) | 0.75 | 0.98 / 1.00 | 0.0006 / 0.0002 | 0.0291 |
| mass 1.2 @ 0.10 m/s | 10 | -0.028 / -0.032 | 0.74 (± 0.24) | 0.81 | 0.96 / 1.00 | -0.021 / -0.013 | 0.68 (± 0.26) | 0.76 | 0.91 / 1.00 | 0.0005 / 0.0002 | 0.0339 |
| mass 1.4 @ 0.10 m/s | 10 | -0.032 / -0.037 | 0.74 (± 0.23) | 0.82 | 0.96 / 0.99 | -0.024 / -0.015 | 0.64 (± 0.24) | 0.77 | 0.86 / 1.00 | 0.0001 / 0.0001 | 0.0399 |
| friction 0.3 @ 0.10 m/s | 10 | -0.020 / -0.027 | 0.73 (± 0.25) | 0.80 | 0.96 / 1.00 | -0.018 / -0.011 | 0.70 (± 0.27) | 0.75 | 0.95 / 1.00 | -0.0002 / -0.0002 | 0.0294 |
| friction 0.5 @ 0.10 m/s | 10 | -0.023 / -0.027 | 0.73 (± 0.25) | 0.79 | 0.96 / 1.00 | -0.018 / -0.011 | 0.71 (± 0.28) | 0.75 | 0.96 / 1.00 | 0.0000 / 0.0003 | 0.0291 |
| friction 0.7 @ 0.10 m/s | 10 | -0.023 / -0.027 | 0.73 (± 0.25) | 0.79 | 0.96 / 1.00 | -0.018 / -0.011 | 0.72 (± 0.28) | 0.75 | 0.97 / 1.00 | 0.0003 / 0.0002 | 0.0289 |
| friction 0.9 @ 0.10 m/s | 10 | -0.024 / -0.027 | 0.73 (± 0.25) | 0.79 | 0.96 / 1.00 | -0.019 / -0.011 | 0.72 (± 0.28) | 0.75 | 0.98 / 1.00 | 0.0006 / 0.0002 | 0.0291 |
| friction 1.1 @ 0.10 m/s | 10 | -0.023 / -0.027 | 0.73 (± 0.25) | 0.79 | 0.96 / 1.00 | -0.018 / -0.011 | 0.73 (± 0.28) | 0.75 | 0.98 / 1.00 | 0.0001 / 0.0001 | 0.0293 |

### 3. Convergence of d̂_ξ to the law (accuracy 0.10 m/s, OF-NMPC)

Estimator: T/λ = 2.50 s; nominal time for the error to fall to 20 % from d̂_0 = 0: T·ln 0.2 / ln(1 − λ) = 3.98 s. Converged at = the first time from which |d̂_ξ − law_ξ| < tolerance holds until the end (constant-speed samples outside the corner windows). Last column: the same test for the law passed through the estimator's own update (law_filtered, no simulation), i.e. when the estimator's first-order dynamics alone would let d̂ enter the band on this path.

| path | tolerance 20 % of RMS law_ξ [N] | d̂_ξ converged at [s] | first steady sample [s] | law_filtered converged at [s] |
|---|---|---|---|---|
| corners_sharp_square | 0.0553 | – | 0.00 | – |
| corners_smooth | 0.0780 | 23.80 | 0.00 | 23.75 |
| corners_straight_turn | 0.0779 | 14.95 | 0.00 | – |
| dynamic_circle_small | 0.0619 | – | 0.00 | – |
| dynamic_rose | 0.0626 | – | 0.00 | – |
| dynamic_slalom | 0.0612 | 17.50 | 0.00 | 17.50 |
| shapes_circle | 0.0596 | 47.15 | 2.00 | 47.15 |
| shapes_figure8 | 0.0598 | 61.00 | 2.00 | 61.00 |
| shapes_rounded_square | 0.0593 | 56.20 | 2.00 | 56.20 |
| shapes_sharp_square | 0.0591 | 59.90 | 2.00 | 59.90 |
| **mean (converged paths)** | | 40.07 (7/10) | | 44.25 (6/10) |

### 4. Noise in d̂ (steady samples; mean over the group's paths)

std over the run (handoff 3's measure, 0.17 / 0.32 N / 0.004 N m on the tuning paths) and RMS around a centred 2 s moving mean [N, N, N m]:

| group | std ξ / η / ψ | RMS around 2 s mean ξ / η / ψ |
|---|---|---|
| smooth @ 0.05 m/s | 0.102 / 0.226 / 0.0025 | 0.007 / 0.007 / 0.0009 |
| sharp corners @ 0.05 m/s | 0.126 / 0.207 / 0.0016 | 0.007 / 0.007 / 0.0006 |
| tight @ 0.05 m/s | 0.078 / 0.206 / 0.0028 | 0.007 / 0.009 / 0.0012 |
| smooth @ 0.10 m/s | 0.195 / 0.493 / 0.0023 | 0.006 / 0.008 / 0.0006 |
| sharp corners @ 0.10 m/s | 0.223 / 0.426 / 0.0012 | 0.011 / 0.015 / 0.0003 |
| tight @ 0.10 m/s | 0.103 / 0.289 / 0.0020 | 0.014 / 0.034 / 0.0007 |
| smooth @ 0.12 m/s | 0.222 / 0.570 / 0.0018 | 0.007 / 0.010 / 0.0006 |
| sharp corners @ 0.12 m/s | 0.240 / 0.483 / 0.0017 | 0.013 / 0.017 / 0.0003 |
| tight @ 0.12 m/s | 0.107 / 0.295 / 0.0013 | 0.018 / 0.046 / 0.0006 |
| mass 0.6 @ 0.10 m/s | 0.106 / 0.309 / 0.0012 | 0.008 / 0.014 / 0.0004 |
| mass 0.8 @ 0.10 m/s | 0.141 / 0.361 / 0.0013 | 0.008 / 0.016 / 0.0004 |
| mass 1 @ 0.10 m/s | 0.176 / 0.412 / 0.0019 | 0.010 / 0.018 / 0.0005 |
| mass 1.2 @ 0.10 m/s | 0.211 / 0.461 / 0.0020 | 0.012 / 0.020 / 0.0006 |
| mass 1.4 @ 0.10 m/s | 0.248 / 0.506 / 0.0026 | 0.014 / 0.023 / 0.0008 |
| friction 0.3 @ 0.10 m/s | 0.176 / 0.400 / 0.0015 | 0.010 / 0.018 / 0.0005 |
| friction 0.5 @ 0.10 m/s | 0.176 / 0.405 / 0.0018 | 0.010 / 0.018 / 0.0005 |
| friction 0.7 @ 0.10 m/s | 0.175 / 0.409 / 0.0018 | 0.010 / 0.018 / 0.0005 |
| friction 0.9 @ 0.10 m/s | 0.176 / 0.412 / 0.0019 | 0.010 / 0.018 / 0.0005 |
| friction 1.1 @ 0.10 m/s | 0.175 / 0.413 / 0.0018 | 0.010 / 0.018 / 0.0005 |

### 5. Windup and its cause (recovery runs)

Share of the peak |d̂_ξ| accumulated in steps with at least one curve-limited wheel (increments d̂_k − d̂_k−1 attributed to row k−1's u/τ; signed toward the peak), and the share of steps up to the peak that were curve-limited; mean over the 6 paths (min – max):

| start | t(peak) [s] | peak d̂_ξ [N] | share of the peak while limited | limited steps until the peak |
|---|---|---|---|---|
| 30 cm, 45° | 0.88 | +3.5 | 1.000 (1.000 – 1.000) | 1.000 |
| 30 cm, 90° | 1.00 | +8.9 | 1.000 (1.000 – 1.000) | 1.000 |
| 30 cm, 135° | 1.41 | +20.9 | 1.000 (1.000 – 1.000) | 1.000 |
| 30 cm, 170° | 1.66 | +28.8 | 1.000 (1.000 – 1.000) | 1.000 |
| 100 cm, 45° | 3.78 | +65.4 | 1.000 (1.000 – 1.000) | 1.000 |
| 100 cm, 90° | 2.23 | +74.1 | 1.000 (1.000 – 1.000) | 1.000 |
| 100 cm, 135° | 3.30 | +97.6 | 1.000 (1.000 – 1.000) | 1.000 |
| 100 cm, 170° | 2.99 | +88.7 | 1.000 (1.000 – 1.000) | 1.000 |

Slip indicator: mean over the steps of the RMS over the wheels of (measured wheel speed − W ν_measured) [rad/s]; transient = until the settling time (whole run if not settled), tracking = after it; mean over the 6 paths × 4 heading errors per distance. Reference: the accuracy runs at 0.10 m/s (pure tracking).

| controller | distance | until the d̂ peak | transient | tracking | curve-limited steps | other steps | accuracy 0.10 m/s |
|---|---|---|---|---|---|---|---|
| LTV-MPC | 30 cm | – | 1.522 | 0.220 | 1.588 | 0.221 | 0.225 |
| LTV-MPC | 100 cm | – | 3.899 | 0.221 | 3.999 | 0.223 | 0.225 |
| NMPC | 30 cm | – | 2.107 | 0.227 | 2.206 | 0.229 | 0.234 |
| NMPC | 100 cm | – | 3.180 | 0.226 | 3.267 | 0.228 | 0.234 |
| OF-NMPC | 30 cm | 2.869 | 0.814 | 0.227 | 2.112 | 0.234 | 0.234 |
| OF-NMPC | 100 cm | 5.122 | 1.636 | 0.226 | 3.158 | 0.236 | 0.234 |
| RL | 30 cm | – | 1.285 | 0.571 | 0.814 | 0.523 | 0.601 |
| RL | 100 cm | – | 1.200 | 0.550 | 0.947 | 0.501 | 0.601 |
| LTV-MPC (NMPC weights) | 30 cm | – | 1.762 | 0.226 | 1.829 | 0.228 | 0.233 |
| LTV-MPC (NMPC weights) | 100 cm | – | 3.993 | 0.226 | 4.053 | 0.229 | 0.233 |

Wheel speed in the curve-limited wheel-steps (recovery, metrics.window rows, 4 heading errors × 6 paths pooled per distance). τ is the applied torque at the last physics substep of the control step, so the speed it belongs to is the next row's w. Actuator model (own_mecanum.py): full 1.95 N m below 2.8 rad/s, 3.0 (1 − |w| / 8.06) N m above, zero from the no-load speed 8.06 rad/s on, for torque toward the motion (braking torque only ≤ 1.95 N m). Shares of the limited wheel-steps with the measured end-of-step speed |w| ≥ 8.06 rad/s, with 2.8 ≤ |w| < 8.06 rad/s, and with the speed implied by the measured body velocity |Wν| ≥ 8.06 rad/s; maximum |w| and |Wν| over the rows:

| controller | distance | limited wheel-steps | |w| ≥ 8.06 | 2.8 ≤ |w| < 8.06 | |Wν| ≥ 8.06 | max |w| [rad/s] | max |Wν| [rad/s] |
|---|---|---|---|---|---|---|---|
| LTV-MPC | 30 cm | 2694 | 0.883 | 0.115 | 0.902 | 40.4 | 28.5 |
| LTV-MPC | 100 cm | 8754 | 0.912 | 0.082 | 0.873 | 59.7 | 33.1 |
| NMPC | 30 cm | 2345 | 0.885 | 0.113 | 0.894 | 50.2 | 27.3 |
| NMPC | 100 cm | 5376 | 0.908 | 0.091 | 0.892 | 85.9 | 37.7 |
| OF-NMPC | 30 cm | 3086 | 0.880 | 0.118 | 0.891 | 50.2 | 31.3 |
| OF-NMPC | 100 cm | 8341 | 0.898 | 0.100 | 0.885 | 85.9 | 37.1 |
| RL | 30 cm | 8485 | 0.821 | 0.179 | 0.839 | 25.6 | 25.8 |
| RL | 100 cm | 11730 | 0.822 | 0.177 | 0.824 | 28.2 | 27.6 |
| LTV-MPC (NMPC weights) | 30 cm | 2625 | 0.864 | 0.133 | 0.878 | 45.7 | 30.9 |
| LTV-MPC (NMPC weights) | 100 cm | 8551 | 0.927 | 0.070 | 0.890 | 69.4 | 32.7 |
| OF-NMPC (until the d̂_ξ peak) | 30 cm | 1966 | 0.886 | 0.111 | 0.885 | 50.2 | 31.3 |
| OF-NMPC (until the d̂_ξ peak) | 100 cm | 4964 | 0.924 | 0.073 | 0.878 | 85.9 | 37.1 |

Figure data:
- (a) `step5_offsetfree/fig_a_circle_s100_timeseries.csv`: lag of NMPC and OF-NMPC [mm]; d̂_ξ, d̂_η, the law and the
  law passed through the estimator's update [N];
- (b) `fig_b_dhat_vs_law_scatter.csv` (every 4th steady sample of all OF-NMPC accuracy and robustness runs);
- tables: `lag_removal.csv`, `dhat_vs_law.csv`, `convergence_s100.csv`, `dhat_noise.csv`, `windup_share.csv`,
  `slip_indicator.csv`, `limited_wheel_speeds.csv`.

Observations:
- **Lag.**
  - The NMPC's mean signed lag is positive (behind the reference) in every group: +1.24 to +1.31 mm at 0.05 m/s,
    +2.68 to +2.86 mm at 0.10 m/s, +3.14 to +3.35 mm at 0.12 m/s.
  - Against the mass scale it rises from +1.89 mm (0.6) to +3.61 mm (1.4).
  - The OF-NMPC's mean lag on smooth paths is +0.04 / +0.43 / +0.62 mm (0.05 / 0.10 / 0.12 m/s); on tight paths it is
    +0.50 / +2.16 / +2.72 mm.
  - Against the mass scale it rises from +0.73 mm to +1.33 mm.
- **d̂ against the law, at the same instant.**
  - Least-squares ratio k_ξ = 0.37–0.90 with R²_ξ = 0.25–0.88. k_η = 0.15–0.88 with R²_η = 0.13–0.88. Both are lowest
    on the tight paths at 0.10 and 0.12 m/s.
  - Mean d̂ and mean law are both within ±0.12 N per axis.
- **d̂ against the law passed through the estimator's own update** (first order, T/λ = 2.5 s, D44e):
  - k_f,ξ = 0.92–1.02 with R²_f,ξ = 0.97–1.00 in every group;
  - k_f,η = 0.86–1.23 with R²_f,η = 0.99–1.00.
- **ψ axis.** d̂_ψ stays within ±0.002 N m on average, while the law's ψ component has an RMS of 0.022–0.040 N m.
  R²_ψ ≤ 0.003 in every group (`dhat_vs_law.csv`, r2_psi).
- **Convergence** (|d̂_ξ − law_ξ| < 20 % of RMS law_ξ until the end, accuracy 0.10 m/s):
  - reached on 7 of 10 paths, at 14.95–61.00 s. This compares with T/λ = 2.5 s and the nominal 3.98 s to 20 %.
  - The law passed through the estimator's update reaches the same band on 6 paths. On five of them it does so at
    exactly the same sample as d̂; on the sixth it is 0.05 s earlier (corners_smooth 23.75 vs 23.80 s).
- **Noise.** RMS of d̂ around its 2 s moving mean, in tracking: ξ 0.006–0.018 N, η 0.007–0.046 N, ψ 0.0003–0.0012 N m.
  The std over the run (handoff 3's measure) is 0.078–0.248 N, 0.206–0.570 N and 0.0012–0.0028 N m.
- **Windup.**
  - In all 48 OF-NMPC recovery runs, every control step from the start up to the |d̂_ξ| peak has at least one
    curve-limited wheel. The share of the peak accumulated in limited steps is therefore 1.000.
  - The peak comes at 0.88–1.66 s (30 cm) and 2.23–3.78 s (100 cm), as means per start.
- **Wheel speeds in the limited wheel-steps** (`limited_wheel_speeds.csv`, all controllers):
  - 82–93 % have an end-of-step wheel speed |w| ≥ 8.06 rad/s, the no-load speed of the motor model, where its torque
    toward the motion is 0;
  - 82–90 % have a speed implied by the measured body velocity |Wν| ≥ 8.06 rad/s;
  - recovery wheel speeds reach 25.6–85.9 rad/s, and |Wν| reaches 25.8–37.7 rad/s.
- **Slip indicator** (RMS of w − Wν):
  - MPCs: 0.220–0.227 rad/s in tracking after settling and 0.225–0.234 rad/s in the accuracy runs, against
    1.588–4.053 rad/s in the curve-limited steps (range over the four MPC variants and both distances);
  - OF-NMPC: 2.869 rad/s (30 cm) and 5.122 rad/s (100 cm) up to the d̂ peak;
  - RL: 0.550–0.571 rad/s in tracking and 0.601 rad/s in accuracy.

## 10. Summary (controller × criterion)

| controller | recovery 30 cm: settling [s] (settled) | recovery 100 cm: settling [s] (settled) | position RMSE 0.10 m/s [mm] | lag RMSE 0.10 m/s [mm] | heading RMSE 0.10 m/s [°] | RMS torque 0.10 m/s [mN m] | Δu RMS 0.10 m/s [mN m] | slope of position RMSE vs mass scale [mm / unit] | compute time mean / max [ms] |
|---|---|---|---|---|---|---|---|---|---|
| LTV-MPC | 2.38 (24/24) | 6.51 (24/24) | 3.30 | 3.17 | 0.078 | 6.90 | 7.77 | +2.20 | 3.96 / 7.72 |
| NMPC | 1.96 (24/24) | 3.90 (24/24) | 3.08 | 2.94 | 0.082 | 7.12 | 8.26 | +2.02 | 1.60 / 2.68 |
| OF-NMPC | 7.70 (24/24) | 13.74 (24/24) | 1.89 | 1.45 | 0.084 | 7.18 | 8.32 | +0.98 | 1.87 / 3.30 |
| RL | 2.24 (24/24) | 6.09 (24/24) | 0.97 | 0.74 | 0.837 | 21.03 | 29.12 | -0.23 | 0.05 / 1.83 |
| LTV-MPC (NMPC weights) | 2.20 (24/24) | 6.81 (16/24) | 3.08 | 2.94 | 0.082 | 7.12 | 8.26 | +2.02 | – (not timed) |

Sources: recovery = step2_recovery/fig_a_settling_vs_heading.csv (mean over all settled runs of the four heading errors × six paths, settled / 24); position and lag RMSE = step4_robustness/fig_robustness.csv (nominal, mean over the ten paths, seed 0); heading RMSE = step3_accuracy/errors_by_type.csv (type means weighted by the number of paths, 4 / 3 / 3); torque = step3_accuracy/effort.csv; slope = step4_robustness/mass_slope.csv; compute time = step6_timing/compute_time.csv (dedicated runs, one at a time).

## 11. Runtime estimates and actual runtimes

| step | estimate (given before the run) | actual |
|---|---|---|
| 1 (4 lanes in parallel) | 55–65 min (D40) | 69 min, plus 3 min for the one lane re-run alone (D41) |
| 6 (one at a time) | ~15 min | 12 min |
| 7 (one at a time) | 70–100 min (D48) | 77 min, plus one start stopped by its reference check before any run (D49) |

## 12. Deviations from the handoff and points to know

- **One Step 1 lane re-run alone (D41).** OF-NMPC 100 cm / 170° had one 40 ms budget hit under the four-lane load. It
  was re-run alone; the alone run is used, and the parallel run is kept (`logs/eval/thesis_rerun/`).
- **Definitions the handoff left open (D42, D44):**
  - the d̂ "tracking level" for the recovery decay;
  - "20 % of law_ξ", read as 20 % of the RMS of law_ξ, because law_ξ crosses zero on curved fixed-heading paths;
  - the ratio d̂/law, taken as the least-squares ratio through the origin, because both means are near zero on closed
    fixed-heading paths;
  - the noise, taken as the RMS around a 2 s moving mean (handoff 3's std is reported next to it);
  - the law's mass scaling (m g × mass_scale, although the plant scales only the base link's mass).
- **Added, not requested (D44e, D45):**
  - the d̂–law comparison against the law passed through the estimator's own first-order update;
  - the wheel-speed breakdown of the curve-limited steps, because the requested windup share is 1 by construction (every
    step up to the d̂ peak is limited).
- **Measurement detail (METRICS.md §0).** `tau` is the torque of the last physics substep of a step, so "curve-limited"
  refers to the end of the step. The TDK used the same column, with a 0.1 mN m threshold instead of 1 mN m.
- **Step 2 figure (b).** The conditional 30 cm / 90° case was not added, because the OF-NMPC is never lost (D42c).
- **Thesis claim on the LTV-MPC's compute time.** The data do not support "about 8 ms per step": the mean is 3.96 ms
  and the max 7.72 ms. "< 0.1 ms of QP" holds for the mean (0.053 ms) and the 99th percentile (0.074 ms), not for the
  max (2.162 ms).
- **Step 6 version record.** Two version lines of the run's `hardware.txt` failed. The versions were recorded right
  after the runs (D47).
- **Step 7 first start (D49).** It was stopped by its own reference check before any run: an awk octal-parsing bug gave
  T = 0.04 s for "050". The bug was fixed and the script restarted. No result is affected.
- **No controller, plant, policy or env change.** The only code change is the two `eval_tracking.py` options of D46,
  whose default path is shown bit-identical (Step 6).

## 13. Files in results/thesis/06_evaluation/

- `METRICS.md`
- `REPORT_evaluation.md`
- `step0/budget_repro_nmpc.csv`
- `step0/budget_repro_nmpc.md`
- `step0/budget_tdk_nmpc.csv`
- `step0/budget_tdk_nmpc.md`
- `step0/repro_columns.csv`
- `step0/repro_metrics.csv`
- `step0/repro_summary.md`
- `step1/budget_new.csv`
- `step1/budget_new.md`
- `step1/budget_rerun.csv`
- `step1/budget_rerun.md`
- `step2_recovery/fig_a_settling_vs_heading.csv`
- `step2_recovery/fig_a_settling_vs_heading.pdf`
- `step2_recovery/fig_a_settling_vs_heading.png`
- `step2_recovery/fig_b_timeseries_circle.csv`
- `step2_recovery/fig_b_timeseries_circle_100cm_135deg.pdf`
- `step2_recovery/fig_b_timeseries_circle_100cm_135deg.png`
- `step2_recovery/table2_settling_mode.csv`
- `step2_recovery/table3_ofnmpc_dhat.csv`
- `step2_recovery/table3_ofnmpc_dhat_per_path.csv`
- `step2_recovery/table4_curve_limited.csv`
- `step2_recovery/tables.md`
- `step3_accuracy/effort.csv`
- `step3_accuracy/errors_by_type.csv`
- `step3_accuracy/fig_a_position_errors.csv`
- `step3_accuracy/fig_a_position_errors.pdf`
- `step3_accuracy/fig_a_position_errors.png`
- `step3_accuracy/fig_b_velocity_yawrate_errors.csv`
- `step3_accuracy/fig_b_velocity_yawrate_errors.pdf`
- `step3_accuracy/fig_b_velocity_yawrate_errors.png`
- `step3_accuracy/fig_c_u_histogram.csv`
- `step3_accuracy/fig_c_u_histogram.pdf`
- `step3_accuracy/fig_c_u_histogram.png`
- `step3_accuracy/seed_spread_s100.csv`
- `step3_accuracy/tables.md`
- `step4_robustness/fig_robustness.csv`
- `step4_robustness/fig_robustness.pdf`
- `step4_robustness/fig_robustness.png`
- `step4_robustness/mass_slope.csv`
- `step4_robustness/tables.md`
- `step5_offsetfree/convergence_s100.csv`
- `step5_offsetfree/dhat_noise.csv`
- `step5_offsetfree/dhat_vs_law.csv`
- `step5_offsetfree/fig_a_circle_s100_timeseries.csv`
- `step5_offsetfree/fig_a_circle_s100_timeseries.pdf`
- `step5_offsetfree/fig_a_circle_s100_timeseries.png`
- `step5_offsetfree/fig_b_dhat_vs_law_scatter.csv`
- `step5_offsetfree/fig_b_dhat_vs_law_scatter.pdf`
- `step5_offsetfree/fig_b_dhat_vs_law_scatter.png`
- `step5_offsetfree/lag_removal.csv`
- `step5_offsetfree/limited_wheel_speeds.csv`
- `step5_offsetfree/slip_indicator.csv`
- `step5_offsetfree/tables.md`
- `step5_offsetfree/windup_share.csv`
- `step6_timing/compute_time.csv`
- `step6_timing/fig_compute_ms_histogram.csv`
- `step6_timing/fig_compute_ms_histogram.pdf`
- `step6_timing/fig_compute_ms_histogram.png`
- `step6_timing/hardware.txt`
- `step6_timing/sqp_iterations.csv`
- `step6_timing/tables.md`
- `step7_horizon/fig_horizon_tradeoff.csv`
- `step7_horizon/fig_horizon_tradeoff.pdf`
- `step7_horizon/fig_horizon_tradeoff.png`
- `step7_horizon/horizon_sampling.csv`
- `step7_horizon/tables.md`
- `step8_reftorques/fig_reference_torques_rose.csv`
- `step8_reftorques/fig_reference_torques_rose.pdf`
- `step8_reftorques/fig_reference_torques_rose.png`
- `step8_reftorques/peak_reference_torque.csv`
- `step8_reftorques/tables.md`
- `step9_tuning_figdata/fig_bo_progress.csv`
- `step9_tuning_figdata/fig_lambda_selection_J_mean.csv`
- `step9_tuning_figdata/fig_lambda_selection_J_per_seed.csv`
- `step9_tuning_figdata/fig_lambda_selection_J_per_start.csv`
- `step9_tuning_figdata/fig_lambda_selection_dhat.csv`
