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

{{INCLUDE step0/repro_summary.md}}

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

{{INCLUDE step1/budget_new.md}}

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

{{TABLES step8_reftorques}}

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

{{TABLES step7_horizon}}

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

{{TABLES step6_timing}}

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

{{TABLES step2_recovery}}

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

{{TABLES step3_accuracy}}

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

{{TABLES step4_robustness}}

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

{{TABLES step5_offsetfree}}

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

{{SUMMARY}}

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

{{FILES}}
