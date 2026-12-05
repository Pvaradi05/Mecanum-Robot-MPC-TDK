# Report: offset-free NMPC (handoff 2)

**Status:** implementation complete · T1–T4 passed · smoke checks S1–S4 done · BO interface prepared and checked
end-to-end with two weight sets (no tuning run). Branch `thesis-experiments` of `Pvaradi05/Mecanum-Robot-MPC-TDK`.
Decisions D20–D30 are in `results/thesis/DECISIONS.md` (copied in Section 7).

| Run information | |
|---|---|
| Code | implementation `9a21587` (T4 rerun at this commit); tests and check scripts `d40782b` (smoke checks run at it); T4 results `aeae94b` (BO-interface check run at it); `commit.txt` in each run folder |
| Software | Isaac Sim 5.1.0, Isaac Lab 0.54.3, PyTorch 2.7.0+cu128, NumPy 1.26.0, SciPy 1.15.3, Matplotlib 3.10.3, CasADi 3.7.2, acados v0.6.0 (C library, commit 503364817) with acados_template 0.5.1 |
| Hardware | NVIDIA GeForce RTX 5070 Ti 16 GB (driver 580.196.07), Intel Core i7-10700 (16 threads), 31 GB RAM |
| Simulation | `Mecanum-Tracking-Torque-Eval-v0` (the TDK comparison env), Δt_sim = 1/360 s, T = 50 ms, nominal mass and friction, no noise, `cuda:0` |

---

## 1. Files added and changed

**Added**

| File | Summary |
|---|---|
| `source/.../mpc/of_nmpc.py` | `OffsetFreeNMPC` (the NMPC + disturbance model, estimator, shifted target) and `DisturbanceEstimator`; own acados model `mecanum_ofnmpc` and code directory `~/.cache/mecanum_ofnmpc/acados_generated/<hash>` |
| `tests/test_ofnmpc.py` | T1 (consistency with the NMPC), T2 (estimator on the model as plant), T3 (closed loop on the model as plant) |
| `experiments/thesis/t4_offline_checks.py` | runs T1–T3, writes `offline_checks.json`, `fig_t2_estimator.pdf`, `fig_t3_lag_model_plant.pdf` |
| `experiments/thesis/run_t4_regression.sh`, `t4_regression_compare.py` | T4: rerun of the Task 3b NMPC lanes and column-by-column comparison |
| `experiments/thesis/run_t4_smoke.sh`, `t4_smoke_analyze.py` | smoke checks S1–S4 in Isaac and their figures/numbers |

**Changed (new options only; behaviour without them unchanged, see T4)**

| File | Change |
|---|---|
| `scripts/rsl_rl/mpc_controller.py` | kind `ofnmpc` (controller construction, worker processes, log columns `OFNMPC_EXTRA`), option `--of_lambda` (default 0.1), `MPCController.reset(env_ids)` (no-op for the other kinds), worker message `{"reset": ...}` (sent only for `ofnmpc`) |
| `scripts/rsl_rl/eval_tracking.py` | `--controller ofnmpc` (every NMPC option applies), reset of the OF-NMPC's estimator for envs Isaac resets |
| `scripts/tools/tune_mpc_bo.py` | `--controller ofnmpc` (the NMPC's procedure: 4 Q parameters, R fixed), `--of_lambda` (fixed during tuning, recorded in each trial's `eval_args`) |

**Unchanged (rule 1):** `nmpc.py`, `lmpc.py`, `wheel_dynamics.py`, `wheel_dynamics_casadi.py`, `params.py`,
`reference.py`, `tables.py` – `git diff 71b3766 HEAD` on them is empty (71b3766 = the branch before this handoff).
`NonlinearMPC` is neither subclassed, nor modified, nor wrapped. Its private OCP builder could only be reused by
subclassing, so `of_nmpc.py` contains a copy (`OffsetFreeNMPC._build_ocp`) with three marked changes (model name,
parameter `p`, dynamics F(z, u + E p)); everything else is imported read-only (D20).

---

## 2. Mapping

**Specification (handoff Sec. 4) → code** (`of_nmpc.py` unless stated):

| Element | Code |
|---|---|
| 4.1 d ∈ ℝ³ body-frame generalised force, model input u + E d, E = W(WᵀW)⁻¹ | `OffsetFreeNMPC._build_ocp`: `model.p` (l. 162), `disc_dyn_expr = rk4_step(z, u + E p)` (l. 163), `parameter_values = 0` (l. 167); `self.E = p.G_pinv` |
| 4.1 d constant over the horizon, p = d̂_k at stages 0…N | `OffsetFreeNMPC._solve`: `sv.set(j, 'p', d_hat)`, j = 0…N (l. 235, 239) |
| 4.2 d̂₀ = 0, no update at k = 0 | `DisturbanceEstimator.reset` / `update` (l. 89–106) |
| 4.2 z̄_k = F(z_{k−1}, u_{k−1} + E d̂_{k−1}) | `DisturbanceEstimator.update` (l. 102), `wheel_dynamics.rk4_step` |
| 4.2 d_raw = M (ν(z_k) − ν(z̄_k)) / T, d̂_k = d̂_{k−1} + λ d_raw | `DisturbanceEstimator.update` (l. 103–104), M = diag(m_e, m_e, J_e), ν = J3 z[3:6] |
| 4.2 u_{k−1} = the torque sent (after the clip) | `OffsetFreeNMPC.step` → `estimator.store(z, u)` after `_solve` (which clips, l. 275) |
| 4.2 λ parameter, default 0.1, (0, 1] | `DisturbanceEstimator.__init__` (check), `OffsetFreeNMPC(lam=…)`; `--of_lambda` in `mpc_controller.add_mpc_args` |
| 4.3 u_s,j = u_ref,j − E d̂_k in yref and initial guess | `_solve` l. 233 (u_s), 236 (`yref`), 238 (`u` guess); states guess `x_ref` as the NMPC |
| 4.4 same cost, weights, terminal P (nominal Jacobians at x_ref,N−1, u_ref,N−1, warm-started DARE) | `_solve` l. 229–231 (`rk4_jacobians`, `solve_dare`, `cost_set(N, 'W', 2P)`) |
| 4.4 hard bounds on the commanded u | `_build_ocp` `lbu/ubu` (l. 183–184) – on u, not u + E p |
| 4.4 same N, T, heading mapping, solver settings, termination, fallback | `_build_ocp` (copied solver options), `_solve` (heading unwrap, fallback to the last converged plan, stop after 3 failures) |
| 4.5 order: measure → update d̂ → set p, yref, guess → solve → send → store | `OffsetFreeNMPC.step` (l. 204–219) |
| 4.6 log `d_hat_*`, `d_raw_*`, `of_lambda`; NMPC solver columns; estimator inside `compute_ms` | `mpc_controller.OFNMPC_EXTRA`, `MPCController.extra`; `step_ms` measured around the whole `step()` |
| 4.7 `eval_tracking.py --controller ofnmpc --of_lambda` | `eval_tracking.py` l. 38, 70, 175, 224; `mpc_controller._controllers`, `MPCController.__init__` |
| 4.7 BO tuning accepts the new controller, λ fixed | `tune_mpc_bo.py --controller ofnmpc --of_lambda` (l. 387–398) |

**Theory (handoff Sec. 3) → source** (cited in the module docstring of `of_nmpc.py`):

| Element | Source |
|---|---|
| Augmented model x⁺ = F(x, d, u), d⁺ = d, F(x, 0, u) = f(x, u) | Pannocchia, Gabiccini, Artoni (2015), Sec. 2, eqs. 12–13; Morari & Maeder (2012) |
| Observer for a measured state, B_d K_d = I (λ = 1); λ < 1 = smaller gain, error dynamics (1 − λ)ᵏ | Pannocchia et al. (2015), Theorem 15 |
| Target recomputed at every decision time; d̂ fixed over the horizon | Pannocchia et al. (2015), eq. 18 / Remark 11, eq. 19 |
| Force-type disturbance in the translational dynamics, constant over the horizon | Kamel, Burri, Siegwart (2017), Secs. 3, 4.2, 6 |
| Linear foundation | Pannocchia & Rawlings (2003) |
| Specialisation: d on the velocity equations only, input-type (E d), closed-form target u_s = u_ref − E d̂ | thesis derivation, `of_nmpc.py` docstring |

---

## 3. Tests T1–T4

All four pass. `python tests/test_ofnmpc.py` runs T1–T3 with assertions; `experiments/thesis/t4_offline_checks.py`
writes `offline_checks.json` and the figures.

**T1 – consistency with the NMPC** (D27). 192 instants of the Task 3b NMPC logs (fixed and aligned tangent heading;
horizon rebuilt from the reference tables, matching the logged reference point to 5·10⁻⁷ m). OF-NMPC with d̂ forced to 0
(`_solve(…, d̂ = 0)`, estimator bypassed for the test only) vs the NMPC on identical inputs, TDK final NMPC weights:

| Check | Result |
|---|---|
| max \|Δu\| over 192 instants | **0.0 N m** (bit-identical, not just solver precision) |
| terminal weight P | **identical** (max \|ΔP\| = 0.0) |
| SQP iteration count / status | identical at every instant |
| F(x, u + E·0) vs F(x, u), NumPy (`rk4_step`), 200 random (x, u) | max \|Δ\| = 0.0 |
| same in the CasADi model of the compiled OF-NMPC solver (`model.disc_dyn_expr` with p = 0) vs the NMPC's `wheel_dynamics_casadi.rk4_step` | max \|Δ\| = 0.0 |

**T2 – estimator on the model as plant** (D28). Plant `rk4_step(z, u + E d_true)`, a bounded torque sequence (three
sines per wheel, 0.01 N m each), d̂₀ = 0, 60 steps.

| Case | λ | max \|(d̂_k − d_true) − (1 − λ)ᵏ(d̂₀ − d_true)\| | error after 1 update |
|---|---|---|---|
| pure translation (no yaw torque, d_true = [−0.4 N, −0.8 N, 0]) | 0.1 | 1.4·10⁻¹⁵ | [0.36, 0.72, 0] |
| | 0.5 | 3.7·10⁻¹⁵ | [0.20, 0.40, 0] |
| | **1** | 7.3·10⁻¹⁵ | **[3·10⁻¹⁶, −1·10⁻¹⁶, 1·10⁻¹⁷] – converged in one step** |
| with rotation (d_true = [−0.4 N, −0.8 N, −0.1 N m]; the yaw moment spins the open-loop robot up to 9.3 rad/s) | 0.1 | 9.9·10⁻³ (2.5 % of \|d\|) | [0.361, 0.719, 0.090] |
| | 0.5 | 6.5·10⁻³ (1.6 %) | [0.203, 0.397, 0.050] |
| | 1 | 6.1·10⁻³ (1.5 %) | [0.0061, −0.0055, 0.0] |

The geometric law holds to rounding when the velocity equations have no state dependence; with rotation the μ ψ̇ v
coupling terms of the model (which differ between the plant with d_true and the estimator's prediction with d̂_{k−1})
cause deviations of ≤ 2.5 % of |d|, already at the first update. ψ is estimated exactly in one step for λ = 1 (it does
not enter the coupling terms). Figure: `fig_t2_estimator.pdf`.

**T3 – closed loop on the model as plant** (D29). Straight line along +ξ at 0.1 m/s (2 s cosine start ramp), plant
`rk4_step(z, u + E d_true)` with d_true = [−0.4 N, −0.8 N, −0.1 N m], TDK final NMPC weights, 20 s; steady values over the
last 5 s:

| Controller | steady lag | steady deviation | steady heading error | d̂ at the end |
|---|---|---|---|---|
| NMPC | **1.95 mm** | −3.82 mm | −0.61° | – |
| OF-NMPC, λ = 0.1 | **4·10⁻⁶ mm** | −1·10⁻⁵ mm | −4·10⁻⁶ ° | [−0.400, −0.800, −0.100] |
| OF-NMPC, λ = 1 | **−2·10⁻⁶ mm** | −3·10⁻¹⁰ mm | −3·10⁻¹³ ° | [−0.400, −0.800, −0.100] |

The offset disappears completely for both gains; λ = 0.1 converges in ~3 s (time constant ≈ T/λ = 0.5 s in d̂), λ = 1
within a few steps with a short initial transient (peak lag 0.5 mm, deviation −1 mm). Figure:
![fig_t3_lag_model_plant](fig_t3_lag_model_plant.png)

**T4 – regression of the existing controllers** (D30).
- `git diff 71b3766 HEAD` on `nmpc.py`, `lmpc.py`, `wheel_dynamics.py`, `wheel_dynamics_casadi.py`, `params.py`,
  `reference.py`, `tables.py`: **empty**. The only changed files are `eval_tracking.py`, `mpc_controller.py`,
  `tune_mpc_bo.py` (new options) and the new `of_nmpc.py`.
- The Task 3b NMPC lanes were rerun with the current code without the new option (`run_t4_regression.sh`: all 10
  fixed-heading and all 7 aligned tangent-heading paths, as the original lanes) and compared with
  `closed_loop_logs/` column by column except `compute_ms`/`qp_ms` (`t4_regression_compare.py`,
  `t4_regression.json`): **all 17 paths are bit-identical**, including the solver columns (status, iterations,
  acados status, KKT residual, first-iteration torques). The NMPC's wall-clock budget therefore caused no difference in
  this rerun (the original logs already contained a few capped steps; they recur identically).

---

## 4. Smoke checks S1–S4

Common settings (D24, D25): `Mecanum-Tracking-Torque-Eval-v0`, nominal mass and friction, no noise, 0.1 m/s, TDK final
NMPC weights for both controllers, λ = 0.1; run `smoke/20261205_113333/` (`run_t4_smoke.sh`, analysis
`t4_smoke_analyze.py`, numbers in `smoke_checks.json`). No run was lost. Lag > 0 = behind the reference; steady window
shaded in the figures. In the S1–S3 runs the OF-NMPC needed 2.31 ms per step on average (NMPC 2.04 ms) and fewer SQP
iterations (2.2 vs 3.1 per step: its initial guess (x_ref, u_s) is closer to the solution).

**S1 – d̂ convergence on constant body velocity** (`fig_s1_circle_tangent.pdf`, `fig_s1_straight_stop_go.pdf`)

![fig_s1_circle_tangent](fig_s1_circle_tangent.png)

| Path | NMPC steady lag | OF-NMPC steady lag (RMS) | d̂ (mean, steady) | Task 2 body law, −w_rr at the measured ν (not used) |
|---|---|---|---|---|
| circle, tangent heading (5–49 s) | 1.82 mm | −0.03 mm (0.14 mm) | [−0.388 N, −0.015 N, −0.027 N m] | [−0.414 N, −0.001 N, −0.048 N m] |
| straight line, first forward sprint (2.2–7.0 s) | 2.03 mm | −0.007 mm (0.10 mm) | [−0.423 N, −0.015 N, −0.001 N m] | [−0.423 N, 0.001 N, −0.000 N m] |

d̂_ξ converges within ~3 s to −0.39 N (circle) / −0.42 N (straight), as expected (≈ −0.42 N at 0.1 m/s), and the NMPC's
steady lag of ~2 mm disappears (mean lag ≈ 0, RMS ≤ 0.14 mm, the remainder is roller ripple). On the straight line the
estimate equals the independently identified body-frame resistance to 0.1 %; on the circle (tangent heading) d̂_ξ is
6 % smaller and d̂_ψ about half of the law's value, consistent with F2 of the Steps 1–3 report (the body law
over-predicts the yaw resistance in combined motion). At the end of the reference (deceleration ramp, t > 48 s) d̂_η
and d̂_ξ swing to +0.24 N / +0.11 N while the robot stops.

**S2 – sharp corners** (`fig_s2_corners_sharp_square.pdf`, fixed heading)

![fig_s2_corners_sharp_square](fig_s2_corners_sharp_square.png)

The true disturbance changes axis at every corner (forward legs: ξ, lateral legs: η). d̂ follows with a ~1–1.5 s
transient and settles at ±0.42 N (ξ) and ±0.87 N (η), matching the Task 2 resistance of forward and lateral motion. The
NMPC's lag steps between 2 mm (forward legs) and 4 mm (lateral legs), mean 2.99 mm; the OF-NMPC's mean lag is 0.16 mm
(RMS 0.53 mm). At each corner, while d̂ still holds the previous leg's value, the OF-NMPC's error grows: lag peak
2.6 mm, deviation peak −2.9 mm, decaying over ~2 s (the NMPC's deviation spikes reach 3.6 mm but decay within ~0.5 s).
Deviation RMS over the window: OF-NMPC 0.66 mm, NMPC 0.40 mm; lag RMS 0.53 vs 3.18 mm.

**S3 – start from rest and low-speed petal tips** (`fig_s3_rose_tangent_aligned.pdf`, tangent heading, aligned)

![fig_s3_rose_tangent_aligned](fig_s3_rose_tangent_aligned.png)

From rest, d̂_ξ grows to about −0.45 N within ~2 s (OF-NMPC lag peak 1.5 mm at 0.4 s; the NMPC reaches 2.7 mm at ~2 s). Afterwards d̂_ξ varies
smoothly between −0.08 and −0.45 N and d̂_ψ between −0.05 and −0.18 N m with the speed and turn rate along the petals,
i.e. it tracks the speed-dependent resistance with the delay of λ. **No stick-slip and no oscillation of d̂** is visible
at the petal tips (≈ 0.024 m/s); no solver cap was hit. Lag mean −0.001 mm (RMS 0.34 mm) vs NMPC 1.36 mm (RMS
1.49 mm); heading error RMS 0.14° vs 0.75°; deviation RMS 0.09 vs 0.13 mm.

**S4 – initial-offset recovery, 30 cm / 90°** (`fig_s4_recovery_circle_30cm_90deg.pdf`, circle, fixed heading)

![fig_s4_recovery_circle_30cm_90deg](fig_s4_recovery_circle_30cm_90deg.png)

| | settling time (1 cm, 5°, 2 s) | heading overshoot | position RMS after settling | d̂ peak | moved away beyond the start |
|---|---|---|---|---|---|
| NMPC | **1.45 s** | 0.3° | 3.06 mm | – | 0 mm |
| OF-NMPC, λ = 0.1 | **3.85 s** | **53.3°** | 0.81 mm | **[40.4 N, 39.8 N, 16.3 N m]** at ~1 s | 0 mm |

During the first ~2 s the OF-NMPC's estimate grows to ~40 N / 16 N m, about 100× the steady resistance; the robot then
turns past the reference heading by 53° and the position error, already down to 20 mm, rises again to ~140 mm at 2 s,
before it settles (3.85 s, after which it tracks with 0.81 mm RMS instead of the NMPC's 3.06 mm). The cause is visible in
the logs: in this transient the wheels turn at up to 43 rad/s, far above the motor's no-load speed of 8.06 rad/s, so the
simulated XM430 torque–speed curve cuts the applied torque – the motor delivered **13 % (NMPC) and 5 % (OF-NMPC) of the
commanded torque** in the first 2.5 s, while the commanded torques stayed below the ±1.95 N m box (max ≈ 1.4 N m, so
**no box saturation** occurred). The estimator sees the missing torque as a disturbance, and the shifted target then asks
for even more torque, which keeps the wheels above the no-load speed longer (49 of the first 51 steps vs 26 for the
NMPC). d̂ returns to ≈ −0.1 N within ~4 s. Reported, not mitigated (handoff Sec. 5 and 9).

---

## 5. Commands

Once per shell, from the repository root: `source env.sh` (or `source experiments/thesis/env_thesis.sh`).

```bash
R=results/thesis/03_model_validation/closed_loop_logs/20261205_092015/refs_fixed   # any reference folder
NMPC_W="--mpc_Q 10274.7 10274.7 1489.69 26.5071 26.5071 0.40873 --mpc_R 400"         # the NMPC's TDK final weights
# the NMPC (unchanged)
$PY scripts/rsl_rl/eval_tracking.py --controller nmpc $NMPC_W --traj_dir $R --out logs/eval/nmpc_run --headless \
    --kit_args "$KIT_PORTABLE"
# the offset-free NMPC (same options + the estimator gain)
$PY scripts/rsl_rl/eval_tracking.py --controller ofnmpc $NMPC_W --of_lambda 0.1 --traj_dir $R --out logs/eval/ofnmpc_run \
    --headless --kit_args "$KIT_PORTABLE"
# later, the BO tuning of the OF-NMPC with the NMPC's procedure (NOT run in this handoff), e.g. as logs/runs/tune_nmpc_bo.sh:
#   $PY scripts/tools/tune_mpc_bo.py --controller ofnmpc --of_lambda 0.1 --objective bryson --out logs/tune_mpc/bo_ofnmpc ...
# tests and checks of this handoff
$PY tests/test_ofnmpc.py
$PY experiments/thesis/t4_offline_checks.py
bash experiments/thesis/run_t4_regression.sh && $PY experiments/thesis/t4_regression_compare.py --new <its output folder>
bash experiments/thesis/run_t4_smoke.sh && $PY experiments/thesis/t4_smoke_analyze.py --run <its output folder>
```

(`--kit_args "$KIT_PORTABLE"` and `TMPDIR` are only needed because the Isaac Lab env belongs to another account on this
machine, see `env.sh`.)

---

## 6. Open questions and deviations from the specification

1. **Actuator torque–speed limit (S4).** The largest effect seen is not the rolling resistance but the motor's torque–speed
   curve during aggressive transients (FACTS mismatch M3): the plant applies 5–13 % of the commanded torque while the
   wheels exceed 8.06 rad/s, and the OF-NMPC's estimator integrates this into d̂ ≈ 40 N, with a 53° heading overshoot and
   2.4 s slower settling than the NMPC. Neither MPC models this limit (the soft wheel-speed limit was switched off in the
   TDK on 2026-10-28). How to treat it in the thesis (report as a limitation; or evaluate the recovery scenario with a
   wheel-speed limit, which would change both MPCs) is your decision; no mitigation was added.
2. **Corner transients (S2).** With λ = 0.1 the estimate needs ~1–1.5 s to switch axis at a sharp corner; the deviation
   transient at the corners is larger and slower than the NMPC's (peak −2.9 mm over ~2 s vs 3.6 mm over ~0.5 s). A
   larger λ would shorten it; λ was not varied in Isaac (out of scope).
3. **T2 with rotation.** The handoff's d_true with a constant yaw moment produces an open-loop spin up to 9.3 rad/s; the
   (1 − λ)ᵏ law then holds only to 2.5 % of |d| because of the model's state dependence (as the handoff anticipates).
   Exact (10⁻¹⁵) in pure translation.
4. **Resets in `eval_tracking.py`.** The NMPC has no episode state, the OF-NMPC does; `eval_tracking.py` now resets the
   OF-NMPC's estimator for envs that Isaac resets (only with `--controller ofnmpc`). In the current protocol an env is
   not logged after its first termination, so this never affects a logged result. `play_shapes.py` (videos) has no
   `ofnmpc` option (D26).
5. **BO interface.** Checked end-to-end without tuning: `eval_tracking.py --controller ofnmpc --of_lambda 0.1
   --mpc_trials <2 weight sets> --mpc_workers 2` (exactly what one BO batch runs) completes, writes the new columns, and
   `tune_mpc_bo.path_metrics` computes the Bryson objective from those logs
   (`bo_interface_check/20261205_114237/`). `tune_mpc_bo.py --controller ofnmpc` itself was not run.
6. **Specification matched otherwise.** No element of Sec. 5 was added. The only deviations in form: the OCP builder is
   a copy (it cannot be reused without subclassing, D20); d_raw is logged as NaN at k = 0 (no update), d̂ = 0.

---

## 7. Decisions of this handoff (copy from `DECISIONS.md`)

Approved before the implementation (the six points of the pre-implementation summary):

- **D20 – separate controller, copied OCP builder.** `PKG/mpc/of_nmpc.py`, class `OffsetFreeNMPC` (+
  `DisturbanceEstimator`), acados model `mecanum_ofnmpc`, code directory `~/.cache/mecanum_ofnmpc/acados_generated/<hash>`.
  It imports read-only from `nmpc.py` (acados loading, `NX`, `NU`, `wrap`, the status constants), `wheel_dynamics(_casadi)`,
  `dare`, `params`, `weights`. `NonlinearMPC._build_ocp` is a private method that could only be reused by subclassing or
  wrapping, so it is copied into `of_nmpc.py` with three changes (model name, parameter `p`, dynamics F(z, u + E p)).
  λ is not part of the OCP, so it is not in the solver hash (one compiled solver for every λ).
- **D21 – resets.** `OffsetFreeNMPC.reset()` (d̂ = 0, no previous measurement) is called at construction and, in
  `eval_tracking.py`, for the environments Isaac resets (`MPCController.reset`, worker message `{"reset": ...}`); both
  only for `--controller ofnmpc`, so the NMPC code path is unchanged and d̂ is never carried across episodes.
- **D22 – T1 test hook.** `step()` = estimator update + `_solve(z, x_r, u_r, d̂)` + store; T1 calls `_solve` with d̂ = 0
  (the estimator is bypassed for the test only).
- **D23 – u_{k−1}.** The estimator uses the torque the controller itself sent (stored after its clip), not the adapter's
  `u_applied` argument (equal in `eval_tracking.py`; the NMPC ignores that argument too).
- **D24 – S1 straight line.** No test set has a straight path at 0.1 m/s, so `stop_go` of `gen_dynamic_references.py
  --speed 0.1` is used (forward / backward / forward sprints of 0.7 m along +X, fixed heading, accelerations 1 m/s²,
  3 m/s² and a step); the analysis uses the constant-speed part of the first forward sprint.
- **D25 – S4.** As in `logs/runs/eval_final_recovery.sh` (`--start_offset 0 0.3 1.5708`, `--max_deviation 2.0`) on its
  circle (`test_shapes/circle.csv`), but without observation noise (the handoff's common smoke settings). Settling as in
  the TDK: position < 1 cm and heading < 5° for 2 s.
- **D26 – `play_shapes.py`** (videos) is not among the handoff's entry points and is left unchanged.

Taken during the work:

- **D27 – T1 inputs.** 192 instants (every 40th step while the reference moves, ≤ 12 per path) of the Task 3b NMPC logs:
  the fixed-heading lane of `20261205_092015` and the aligned tangent lane of `20261205_095622_aligned`. The horizon
  (x_ref,0..N, u_ref,0..N−1) is rebuilt from the reference tables at t_k + jT with `tables.horizon_from_rows` (the logs
  store only the current reference point; the rebuilt point matches the logged one to 5·10⁻⁷ m). Both controllers get the
  same sequence of instants, so their warm-started DARE solutions follow the same history.
- **D28 – T2 set-up and tolerance.** Torques: a sum of three sines per wheel (0.3, 0.7, 1.3 Hz, amplitude 0.01 N m each).
  Two cases: (i) pure translation (no yaw torque, d_true = [−0.4, −0.8, 0]) where the velocity equations have no state
  dependence – the geometric law must hold to rounding; (ii) the handoff's d_true = [−0.4 N, −0.8 N, −0.1 N m] with yaw
  torques – the constant yaw moment spins the open-loop robot up to 9.3 rad/s, and the μ ψ̇ v coupling terms of the model
  make the estimate deviate from (1 − λ)ᵏ by up to 2.5 % of |d| (test tolerance 2.5 % of max |d|, also while
  |ψ̇| ≤ 1 rad/s, where the deviation already appears at the first update).
- **D29 – T3 set-up.** Straight line along +X (ψ = 0) from rest: 2 s cosine speed ramp to 0.1 m/s, then constant;
  u_ref = E [m_e Δv/T, 0, 0] (step-averaged inverse dynamics, zero at constant speed); plant `rk4_step(z, u + E d_true)`;
  20 s; steady values = means over the last 5 s; NMPC's TDK final weights for both controllers.
- **D30 – T4 rerun.** Whole lanes (all 10 fixed / 7 aligned tangent paths in one process each, as in Task 3b), so that the
  number of environments matches the stored runs; compared column by column except `compute_ms` and `qp_ms`.
