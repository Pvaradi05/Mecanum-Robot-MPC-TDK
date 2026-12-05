# Report: λ selection and BO re-tune of the offset-free NMPC (handoff 3)

**Status:** Step A done (reproducibility check passed exactly; λ* = 0.02 after the edge rule) · Step B done (32 trials,
batch 0 identical to the NMPC run's and reproducing Step A to 4 decimals) · no controller changes · tuning paths only.

## Summary

1. **λ* = 0.02.** With the NMPC's final weights, J rises monotonically with λ: mean over seeds 0–2 is 53.52 (0.02), 59.67
   (0.05), 71.54 (0.1) and 93.51 (0.2). The plain NMPC scores 52.36. The first grid's best was its lower edge, 0.05, so
   the handoff's edge rule added 0.02 (D36). No smaller λ was tried, and the optimum may lie below 0.02.
2. **The BO re-tune did not move the weights.** In the OF-NMPC's run (same procedure as the NMPC stage of
   `tune_bryson_noise.sh`), the best of the 32 trials is batch 0, trial 2: the NMPC's own final weights, J = 53.213. The
   Sobol batch and the two GP batches found nothing better; their best is 61.32. The NMPC's own run behaved the same
   way: its best is also its batch-0 trial 2. So the "re-tuned OF-NMPC" equals "OF-NMPC with the NMPC's weights" (D37).
3. **On the tuning objective the OF-NMPC is about 2 % worse than the NMPC.** J is 53.21 vs 52.23 at the BO trials' seed
   0, and 53.52 ± 0.45 vs 52.36 ± 0.40 over three seeds. It is worse in every seed: paired differences +0.98, +1.22 and
   +1.28.
4. **The total hides two opposite effects.** On the start without an initial error (`track`) the OF-NMPC is clearly
   better: J −22 %, and position RMSE about halved on the smooth and tight paths (1.89 → 0.98 mm, 3.30 → 1.65 mm). On the
   two recovery starts it is worse: J +14 % and +20 %, and settling takes 7–10 s instead of 1.4–2.7 s. The Bryson
   objective averages the three starts geometrically, so these relative changes combine as (0.78 · 1.14 · 1.20)^(1/3) ≈
   1.02.
5. **Why recovery suffers: the estimator winds up during large-error transients.** During a recovery the actuator's
   torque–speed limit and the large initial error make the model-predicted velocity differ from the measured one. The
   estimator puts that mismatch into d̂: peak |d̂_ξ| is 17 N on average (32 N max) at λ = 0.02, against a fluctuation of
   0.17 N while tracking. The wound-up d̂ then biases the target u_s = u_ref − E·d̂.
   - A large λ winds up harder: peaks reach 128 N mean at λ = 0.2, and the torque term of the recovery starts grows ×20.
   - A small λ winds up less, but takes longer to bleed the bias off, which is the slow settling tail.

   Within the controller as specified (no changes allowed in this handoff), no λ in the grid and no weight vector found
   by the BO beats the NMPC on this objective.

## 1. What was run

| Step | What | Where |
|---|---|---|
| Reproducibility | NMPC, seed 0: the NMPC tuning's batch 0 re-run through `tune_mpc_bo.run_batch` | `step_a/nmpc_s0.json` |
| A | NMPC seeds 1, 2 (reference band); OF-NMPC λ ∈ {0.05, 0.1, 0.2} × seeds {0, 1, 2}; edge rule λ = 0.02 × seeds {0, 1, 2} | `step_a/*.json`, `step_a_table.md`, `step_a_summary.json`, `fig_lambda_selection.pdf` |
| B | `logs/runs/tune_ofnmpc_bryson_noise.sh 0.02`: 4 batches × 8, warm start from the LTV-MPC's trials, seed 0, 10 workers | `step_b/trials.jsonl`, `step_b/ofnmpc_bo_bryson_noise_table.md`, `step_b_tables.md`, `step_b_summary.json`, `fig_bo_progress.pdf` |

**How a Step A evaluation is defined (D31).** The observation noise comes from one random generator per Isaac process,
and its draws depend on how many environments run and in what order. A single weight vector evaluated on its own would
therefore see different noise than in its BO trial. Each Step A evaluation instead re-runs the NMPC tuning's whole
batch 0: the same 8 weight vectors in the same order, the same 3 starts and 3 tuning paths, 10 workers, hold 1 s, and
`--obs_noise`. Only `--controller`, `--of_lambda` and the eval `--seed` change. J is computed with
`tune_mpc_bo.objective` for trial index 2, the NMPC's final weights:
Q = diag(10274.7, 10274.7, 1489.69, 26.5071, 26.5071, 0.40873), R = 400.

**What "seed" means (D32).** In Step A, "seed" is `eval_tracking.py --seed`, which sets the env seed and the MPC's
noise generator; the BO trials ran at 0. The BO's own `--seed`, which drives the Sobol and GP proposals, stays 0 in
Step B.

**Reproducibility (D34).** NMPC at seed 0: J(trial 2) = 52.2320, recorded 52.2320. All 8 trials of batch 0 match
exactly.

**Step B matches the NMPC run where it should.**
- Its batch 0 contains exactly the NMPC run's batch-0 weight vectors (checked in `log10`).
- All 8 batch-0 J values equal Step A's λ = 0.02, seed 0 re-run to 4 decimals. Trial 2 is 53.2128 in both.
- Batch 1 uses the same Sobol points as the NMPC run (same seed).
- Batches 2–3 come from the GP, so they differ because the J values they learn from differ.

## 2. Step A: choice of λ

![](fig_lambda_selection.png)

`fig_lambda_selection.pdf` has three panels:
- left: J against λ, with the three seeds as rings and the mean as the line; the NMPC's 3-seed mean is dashed;
- middle: J per start relative to the NMPC;
- right: d̂_ξ fluctuation while tracking, and the peak during recovery.

| controller | J seed 0 | J seed 1 | J seed 2 | J mean ± std | J track | J y30_psi90 | J y30_psi150 |
|---|---|---|---|---|---|---|---|
| NMPC (reference) | 52.232 | 52.815 | 52.041 | 52.363 ± 0.403 | 0.973 | 209.9 | 702.9 |
| OF-NMPC λ = 0.02 | 53.213 | 54.033 | 53.320 | **53.522 ± 0.446** | 0.759 | 237.1 | 852.5 |
| OF-NMPC λ = 0.05 | 59.129 | 59.443 | 60.429 | 59.667 ± 0.678 | 0.718 | 273.9 | 1079.6 |
| OF-NMPC λ = 0.1 | 71.918 | 71.879 | 70.824 | 71.540 ± 0.621 | 0.723 | 334.2 | 1515.1 |
| OF-NMPC λ = 0.2 | 93.071 | 95.138 | 92.309 | 93.506 ± 1.463 | 0.767 | 460.2 | 2316.7 |

No run was lost (0 of 9 runs per trial in all 15 evaluations). The full tables are in `step_a_table.md`: Bryson
components, RMSE, settling and d̂.

**What λ does:**
- **Track start.** All λ remove most of the steady tracking lag. Position RMSE drops from 2.0 / 3.2 / 3.2 mm (NMPC) to
  1.0 / 2.5 / 1.6 mm at λ = 0.02 and 1.0 / 1.3 / 1.1 mm at λ = 0.2. The track-start J is lowest at λ = 0.05–0.1. Above
  that, noise feeding through d̂ starts to cost velocity and torque: Δu RMS rises from 8.4 to 9.1 mN m.
- **Recovery starts.** J grows steeply with λ: ×1.13–1.21 at 0.02 and ×2.2–3.3 at 0.2. The torque component dominates
  the growth (y30_psi150: 37 → 64 → 139 → 311 → 766). This is the wound-up d̂ (peak |d̂_ξ|, mean of the six recovery
  runs: 17, 41, 60, 128 N) acting on the torque target.
- **Settling** (1 cm, 2°, held 2 s) is slowest at the smallest λ: 7–10 s at 0.02, against 3.0–8.8 s at 0.05–0.2 and
  1.4–2.7 s for the NMPC. A small λ winds up less but bleeds the bias off more slowly.
- **The geometric mean is dominated by the recovery penalty.** It treats a −25 % on the track start and a +25 % on a
  recovery start as equal and opposite. Recovery worsens faster with λ than tracking improves, so the smallest λ wins.

## 3. Step B: BO re-tune with λ* = 0.02

![](fig_bo_progress.png)

`fig_bo_progress.pdf` plots J of every trial and the best so far, for the NMPC's run (squares, blue) and the OF-NMPC's
run (rings, orange). Batch 0 is the warm start (identical weights in both runs), batch 1 is Sobol, and batches 2–3 are
GP / expected improvement.

| run | best per batch (0 / 1 / 2 / 3) | median per batch | best trial |
|---|---|---|---|
| NMPC (`bo_nmpc_bryson_noise`) | 52.23 / 63.28 / 73.75 / 52.49 | 53.5 / 103.1 / 82.0 / 70.7 | batch 0, trial 2 (52.232) |
| OF-NMPC (`bo_ofnmpc_bryson_noise`) | 53.21 / 63.96 / 70.58 / 61.32 | 54.0 / 95.6 / 121.3 / 218.4 | batch 0, trial 2 (53.213) |

**What the BO found:**
- The five best OF-NMPC trials all come from batch 0: 53.21, 53.51, 53.78, 53.92 and 54.10. Trial 2, the NMPC's final
  weights, ranks 1 of 32.
- The GP batches of the OF-NMPC run did not find the region the warm start already covered; their medians grew from
  batch 2 to batch 3. In the NMPC's run, batch 3 at least came close (52.49).
- With 4 parameters and 32 trials (handoff budget, not extended), the BO's result is in practice the best warm-start
  point.

**Re-tuned weights (= the NMPC's final weights):**
Q = diag(10274.7, 10274.7, 1489.69, 26.5071, 26.5071, 0.40873), R = 400, S = 0, λ = 0.02.
In `tune_mpc_bo` form: `log10` = (4.012, 3.173, 1.423, −0.389).

### Three-way comparison (tuning paths, eval seed 0 = the BO trials' conditions)

Since the re-tune returned the NMPC's weights, rows 2 and 3 are the same trial.

| | J | J track | J y30_psi90 | J y30_psi150 | Δu RMS track [mN m] | Δu RMS all [mN m] |
|---|---|---|---|---|---|---|
| NMPC (final weights) | 52.232 | 0.963 | 209.3 | 706.9 | 8.32 | 10.23 |
| OF-NMPC, NMPC weights (λ = 0.02) | 53.213 | 0.749 | 238.0 | 845.8 | 8.39 | 10.38 |
| OF-NMPC, re-tuned (λ = 0.02) | 53.213 | 0.749 | 238.0 | 845.8 | 8.39 | 10.38 |

Bryson components (mean over the paths; position, heading, velocity, yaw rate, torque):

| | track | y30_psi90 | y30_psi150 |
|---|---|---|---|
| NMPC | 0.344, 0.012, 0.317, 0.218, 0.073 | 62.4, 122.8, 7.36, 6.66, 10.0 | 162.5, 489.1, 6.92, 10.9, 37.5 |
| OF-NMPC (both rows) | 0.131, 0.008, 0.330, 0.207, 0.073 | 67.8, 139.3, 8.94, 8.07, 13.9 | 195.9, 560.4, 10.3, 16.2, 63.1 |

Tracking error on the track start (RMSE [mm] / max [mm] / heading RMSE [°]):

| | smooth_001 tangent | polygon_000 fixed | tight_000 fixed |
|---|---|---|---|
| NMPC | 1.894 / 3.37 / 0.125 | 3.242 / 5.66 / 0.101 | 3.302 / 5.54 / 0.105 |
| OF-NMPC (both rows) | 0.980 / 2.45 / 0.092 | 2.485 / 6.74 / 0.094 | 1.649 / 5.41 / 0.094 |

Settling time [s] (1 cm, 2°, held 2 s):

| | y30_psi90 smooth / polygon / tight | y30_psi150 smooth / polygon / tight |
|---|---|---|
| NMPC | 1.55 / 1.45 / 1.35 | 2.20 / 2.70 / 2.15 |
| OF-NMPC (both rows) | 7.20 / 7.90 / 7.15 | 10.25 / 10.30 / 10.15 |

d̂ of the OF-NMPC (ξ [N], η [N], ψ [N m]):
- fluctuation RMS while tracking: 0.173, 0.319, 0.004;
- peak |d̂| on the recovery starts: max 32.0, 18.6, 8.3 and mean 17.0, 12.5, 5.8.

No run was lost.

## 4. Observations

1. **The offset-free structure works where it is meant to.** In steady tracking the lag is removed: position term −62 %,
   RMSE on the smooth path halved, with no extra input activity (Δu RMS +0.8 %). The d̂ noise at λ = 0.02 is small
   (0.17 N on ξ).
2. **The cost is entirely in the transients after a large initial error.** That is the S4 effect of handoff 2 seen
   through the tuning objective. The disturbance model treats every model mismatch as a slowly varying force, including
   the actuator torque–speed limit and the nonlinearity of a 30 cm / 90–150° correction. During the transient d̂ winds up
   to about 100× its tracking fluctuation, and afterwards it biases the steady-state target until it decays.
3. **λ trades the size of the windup against how long it takes to unwind.** On this objective the smallest λ tested
   wins, and the trend points towards λ → 0, i.e. back to the NMPC. The edge rule allows only one extension, so whether
   some λ < 0.02 beats the NMPC is open (D36).
4. **Weight tuning does not compensate.** In 32 trials no other weighting beats the NMPC's. The windup comes from the
   estimator, not from the cost weights, and the OF-NMPC's BO landscape away from the warm start is worse than the
   NMPC's (batch medians 121 / 218 vs 82 / 71).
5. **The ranking depends on the objective's mix of starts.** The geometric mean over {track, y30_psi90, y30_psi150} gives
   the two recovery starts two thirds of the weight. On the track start alone the OF-NMPC wins clearly at every λ.
   Steady tracking on the test paths is not part of this handoff (tuning paths only).

**Open questions for the thesis.** None of these was implemented; controller changes were out of scope here.
- Would anti-windup on the estimator fix the recovery? For example: freeze or clip d̂ while a torque limit is active or
  the tracking error is large.
- Would a separate λ per axis help?
- Should the objective weight steady tracking more? That is a design decision about what the controller is for.

## 5. Caveats

- **Seeds.** Step B and the three-way comparison use eval seed 0 only, the BO trials' conditions. The seed spread of J
  is ±0.4–0.7 (Step A). The OF-NMPC − NMPC gap (+0.98 at seed 0, mean +1.16) holds in all three seeds.
- **λ grid.** It is bounded below by the handoff's single edge extension (0.02).
- **Data.** Everything is on the three tuning paths with the three tuning starts; no test path was run. All runs are on
  the GPU (RTX 5070 Ti) with nothing else on the machine (the NMPC has a 40 ms wall-clock budget).
- **Infrastructure options.** `--kit_args "--portable-root …"` is a machine-specific option that does not change the
  evaluation (D33). It appears in Step B's recorded `eval_args`. The reproducibility check and the batch-0 identity
  confirm that it changes nothing.

## 6. Commands

```bash
cd ~/mecanum_tracking_tdk && source env.sh        # PY, KIT_PORTABLE, TMPDIR (env.sh is machine-local, not in git)
export INFRA_EVAL_ARGS="--kit_args '$KIT_PORTABLE'"

# reproducibility check (NMPC, seed 0 = the recorded batch 0)
$PY -u experiments/thesis/t5_lambda_eval.py --controller nmpc --seed 0 --tag nmpc_s0
# Step A: NMPC seeds 1, 2 and OF-NMPC lambda in {0.05, 0.1, 0.2} x seeds {0, 1, 2}, sequentially
bash experiments/thesis/run_t5_stepA.sh
# edge rule (best was 0.05): lambda = 0.02 x seeds {0, 1, 2}
EXTRA_LAMBDAS="0.02" bash experiments/thesis/run_t5_stepA.sh
$PY experiments/thesis/t5_stepA_analyze.py        # step_a_table.md, step_a_summary.json, fig_lambda_selection.pdf

# Step B: the NMPC stage of logs/runs/tune_bryson_noise.sh with --controller ofnmpc --of_lambda 0.02 and its own folder
bash logs/runs/tune_ofnmpc_bryson_noise.sh 0.02 > logs/runs/tune_ofnmpc_bryson_noise.out 2>&1
$PY experiments/thesis/t5_stepB_analyze.py        # step_b/, step_b_tables.md, step_b_summary.json, fig_bo_progress.pdf
```

Step B's call, from the script:
`tune_mpc_bo.py --controller ofnmpc --of_lambda 0.02 --out logs/tune_mpc/bo_ofnmpc_bryson_noise --batches 4
--warm_from logs/tune_mpc/bo_bryson_noise/trials.jsonl --eval_args="--obs_noise $INFRA" --objective bryson --batch 8
--workers 10 --starts track=0,0,0 y30_psi90=0,0.3,90 y30_psi150=0,0.3,150 --paths tune_smooth_001_tangent
tune_polygon_000_fixed tune_tight_000_fixed`.

The NMPC stage it replicates:
`tune_mpc_bo.py --controller nmpc --out logs/tune_mpc/bo_nmpc_bryson_noise --batches 4 --warm_from
logs/tune_mpc/bo_bryson_noise/trials.jsonl` with the same `ARGS`, including `--eval_args=--obs_noise`. Both use seed 0
and R = 400, the defaults.

Runtime: about 9 min per Step A evaluation (15 in total) and 39 min for Step B.

## 7. Files

- **New scripts:**
  - `experiments/thesis/t5_lambda_eval.py`
  - `run_t5_stepA.sh`
  - `t5_stepA_analyze.py`
  - `t5_stepB_analyze.py`
  - `logs/runs/tune_ofnmpc_bryson_noise.sh`
- **Results:** `results/thesis/05_tuning/`, i.e. this report, the two figures (PDF and PNG), the Step A JSONs, tables and
  summary, and Step B's copied `trials.jsonl`, table, tables and summary.
- **Raw logs** (not in git, D35):
  - `logs/tune_mpc/ofnmpc_lambda_select/<tag>/`
  - `logs/tune_mpc/bo_ofnmpc_bryson_noise/`
- **Unchanged:** no controller, tuning or evaluation code was changed, and the existing tuning results in
  `logs/tune_mpc/` were not touched.

## 8. Decisions of this handoff (from `DECISIONS.md`)

- **D31 – a Step A evaluation is a re-run of the NMPC tuning's batch 0.** This keeps the per-process observation noise
  identical; trial index 2 is reported.
- **D32 – seeds.** "Seed" is `eval_tracking.py --seed`; the BO seed stays 0.
- **D33 – infrastructure options** (`--kit_args` Kit root) are appended to the eval args and do not change the
  evaluation.
- **D34 – reproducibility check.** It passed exactly: 52.2320 vs 52.2320, and all 8 batch-0 trials match.
- **D35 – raw logs out of git.** Per-trial metrics are in `results/thesis/05_tuning/`.
- **D36 – λ* = 0.02 by the edge rule.** J is monotonic in λ; no further extension was made; the optimum may lie below
  0.02.
- **D37 – Step B outcome reported as is.** The best trial is the NMPC's final weights; the budget was not extended and
  no second run was made; the comparison is at seed 0, with the seed spread from Step A.
