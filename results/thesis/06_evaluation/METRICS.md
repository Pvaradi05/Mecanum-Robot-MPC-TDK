# Metric definitions as implemented (thesis Section 3.7)

Every number in `REPORT_evaluation.md` comes from these functions. Paths are relative to the repository root:
- TDK report code: `scripts/tools/metrics.py`, `scripts/tools/report_accuracy.py`, `scripts/tools/report_recovery.py`,
  `scripts/tools/report_robustness.py`. It is used unchanged.
- Handoff 4 additions: `experiments/thesis/evalcore.py`.

## 0. Logged signals and the sampling grid

`scripts/rsl_rl/eval_tracking.py` writes one row per control step (T = 50 ms) for each robot (one Isaac env per path).
Each row holds:
- the state and the reference at the **same instant**, before the step: `x, y, yaw, vx, vy, wz` (world frame, base
  link) and `x_ref … wz_ref`;
- the commanded wheel torques `u_0..3` after the action clip, held over the 18 physics substeps of the step;
- `tau_0..3`, the actuator model's `applied_torque` read **after** `env.step`, i.e. the torque of the **last** physics
  substep of the control step (not a step average);
- the wheel speeds `w_0..3` **before** the step, in the MPC's sign convention. The speed at the end of step k, at which
  `tau` of row k was computed, is therefore the next row's `w`;
- `compute_ms`, the `failed` flag (the run is lost) and the solver columns.

The OF-NMPC also logs `d_hat_xi, d_hat_eta, d_hat_psi`. With `--obs_noise`, the controllers get noisy observations; the
logged state is noise-free.

A run is **lost** when the position error exceeds `--max_deviation`: 2 m for recovery, the default 1 m otherwise (the
env's deviation termination). The log stops at that step.

## 1. Sample windows

**`metrics.window(log)`.** Rows from the start to the end of the reference motion: the last row in which a reference
velocity component (`vx_ref, vy_ref, wz_ref`) is non-zero (|·| > 1e-9). Rows after a failure are excluded. This drops
the `--hold` second recorded after the reference stops.

**Accuracy samples, `report_accuracy.run_series(log, corner_s=1.0)`.** These are the `metrics.window` rows, minus two
sets:
- **Corners.** A corner is a step where the direction φ = atan2(vy_ref, vx_ref) of the reference velocity turns by
  more than 30° between two consecutive control steps, with |v_ref| > 1 mm/s on both. The `corner_s` = 1 s after each
  corner is excluded, because the lag/deviation split is undefined there.
- **Standing reference.** Samples with |v_ref| ≤ 1 mm/s are excluded.

**Steady samples for d̂, `evalcore.steady_mask(log, skip=3 s)`.** These are the accuracy samples that also satisfy:
- t ≥ 3 s;
- constant reference speed: |Δ|v_ref|| / T < 5 mm/s² over the step, which excludes the start/stop ramps and the speed
  changes before corners.

For the convergence time (Step 5.3), the same mask is used with `skip = 0`.

## 2. Recovery: settling time, position / heading settling, d_away

These come from `report_recovery.runs(eval_dir, ctl, d, a)`. `evalcore.recovery_runs(folder)` is the same code for
folders with other names.

- **Settling time.** `metrics.settling_time(log, pos_tol=0.01 m, yaw_tol=5°, hold=2 s)`: on the `metrics.window` rows,
  the first instant from which the position error ‖(x, y) − (x_ref, y_ref)‖ < 1 cm **and** the heading error
  |wrap(ψ − ψ_ref)| < 5° hold for 2 s. That is the first index i with all 40 rows i … i + 39 inside both bands. A later
  short excursion, for example at a sharp corner, does not undo it. If this never happens, or the run is lost, the run
  is **not settled** (NaN).
- **Aggregation over the six paths.** The mean of the settled paths' settling times, shown as "(settled / 6)". A lost
  run never settles.
- **Position settling and heading settling.** `report_recovery.held(ok, t)`: the same 2 s hold rule applied to each
  band alone. The table gives the mean over the paths where that band settles.
- **d_away.** The largest move-away distance: `1e3 · (max_t e(t) − e(0))` [mm] over the whole log, where e is the
  position error. The table gives the maximum over the six paths.
- **Bands.** 1 cm and 5° with a 2 s hold. These are the TDK's final-evaluation bands. The tuning objective of
  handoff 3 used 2°.

## 3. Lag/deviation and the velocity decomposition

These are computed by `report_accuracy.run_series`, at every sample. The path tangent is the reference velocity
direction φ:

- **Position error.** e = (x − x_ref, y − y_ref).
  - lag = −(cos φ · e_x + sin φ · e_y); positive means the robot is **behind** the reference point.
  - deviation = −sin φ · e_x + cos φ · e_y; positive means left of the path.
  - e² = lag² + deviation².
- **Velocity error.** e_v = (vx − vx_ref, vy − vy_ref).
  - along = cos φ · e_vx + sin φ · e_vy;
  - across = −sin φ · e_vx + cos φ · e_vy;
  - total = ‖e_v‖.
- **Heading error.** wrap(ψ − ψ_ref), in degrees.
- **Yaw-rate error.** wz − wz_ref, in degrees per second.

## 4. RMSE, temporal std, max, and the aggregation over paths and types

- **Per path and series, `report_accuracy.stats(x)`.**
  - RMSE = √(mean x²);
  - temporal std = std(x) over the samples (population std);
  - max = max |x|.
- **Per path type, `report_accuracy.type_stats`.** RMSE and std are the **mean** over the type's paths; max is the
  **largest** over them.
  - smooth: circle, figure eight, rounded square, smooth corner path;
  - sharp corners: the two sharp squares, straight + turn;
  - tight: small circle, rose, slalom.
- **Robustness and the horizon study.** Position RMSE and lag RMSE per path, then the mean over the ten paths
  (`t6_step4_robustness.cond`, `t6_step7_horizon`). This is the same position RMSE as `report_robustness.position`.
- **Seed spread.** The type RMSE above for seeds 0, 1 and 2, reported as mean, std (ddof = 1) and range.
- **Mass slope.** The least-squares slope of the mean position (or lag) RMSE against the mass scale over
  {0.6, 0.8, 1.0, 1.2, 1.4}, in mm per unit mass scale.

## 5. Control effort and the curve-limited flag

`evalcore.effort(log)` works on the `metrics.window` rows, using commanded torques u:

- **RMS torque.** √(mean u²) over all wheels and samples.
- **Δu RMS.** √(mean (u_k − u_{k−1})²) over all wheels and the pairs of consecutive rows that are both in the window.
- **Peak |u|.** max |u| over all wheels and samples.
- **Curve-limited share.** The share of samples in which at least one wheel is curve-limited.
- **Aggregation over paths (per speed).** RMS and Δu RMS: mean over the ten paths. Peak: maximum over them.
  Curve-limited share: pooled over all steps.

**Curve-limited flag, `evalcore.curve_limited(log)`.** Per wheel, |τ_i| < |u_i| − 1 mN m: the actuator model applied
less torque than commanded at the end of the step (τ is the last substep's torque, section 0). This happens because of
the XM430 torque–speed curve of `robots/own_mecanum.py`, since the box limit is already in u: for torque toward the
motion |τ| ≤ min(1.95, 3.0 (1 − |w| / 8.06)) N m, i.e. 1.95 N m below 2.8 rad/s, falling to 0 at the no-load speed
8.06 rad/s; braking torque is limited only by 1.95 N m.
- Recovery reports the share of steps and the total limited time over the six paths, steps × 50 ms
  (`t6_step2_recovery`).
- The TDK accuracy table used a looser test, |τ − u| > 0.1 mN m; the thesis numbers use the 1 mN m rule above.

**|u| histogram (Fig. 7-3 data).** All wheels on the accuracy samples. Bins of 2 mN m from 0 to 200 mN m, and one bin
from 200 to 2000 mN m. The "reference" rows are the reference torques at the same samples.

## 6. Offset-free analysis (d̂)

- **Resistance law.** `evalcore.law_force_on_robot(ν, s)` = −w_rr(ν). The body-frame fit of
  `results/thesis/02_rolling_resistance/fit_coefficients.json` is used through `model_rr.body_law_from_fit` and
  `model_rr.body_resistance`:
  - w_rr,i = a_i (s·m g) tanh(ν_i / ε_i) + b_i (s·m g) ν_i, for i ∈ {ξ, η, ψ} (thesis eq. 4.25 with smoothed sgn);
  - m g = m_s g, nominal;
  - s = the run's mass scale;
  - ε as in decision D17.
- **Sign matching.** ν is the **measured** body velocity, ν = (R(ψ)ᵀ(vx, vy), wz) (`evalcore.body_velocity`). d̂ is a
  generalised force acting on the robot ([F_ξ, F_η, τ] = Wᵀu + d, `mpc/of_nmpc.py`). The law gives the resistance
  against the motion. The compared quantity is therefore d̂ against −w_rr.
- **Per group, on steady samples.**
  - mean d̂ and mean law per axis;
  - k = Σ d̂·law / Σ law², the least-squares ratio through the origin, pooled over the group's paths, with the std of
    the per-path k;
  - R² of d̂ ≈ k·law.

  A ratio of means is not used because both means cancel over closed fixed-heading paths, where the body-frame
  velocity turns.
- **Filtered law, `t6_step5_offsetfree.law_filtered(law)`.** The law passed through the estimator's own update
  (`mpc/of_nmpc.py`: d̂_k = d̂_{k−1} + λ d_raw,k, with d_raw,k ≈ d − d̂_{k−1}): f_0 = 0,
  f_k = f_{k−1} + λ (½(law_{k−1} + law_k) − f_{k−1}), λ = 0.02, time constant T/λ = 2.5 s. The half-sum is used because
  d_raw,k is the residual of the transition k−1 → k. k_f and R²_f are k and R² with f in place of the law.
- **Convergence (accuracy 0.10 m/s).** The first time from which |d̂_ξ − law_ξ| < 0.2 · RMS(law_ξ) holds until the end
  of the samples. RMS(law_ξ) is taken over the run's steady samples. The test runs on the constant-speed samples
  outside the corner windows, without the 3 s skip (`evalcore.held_from`). The result is compared with T/λ = 2.5 s
  and with the nominal time to 20 %, T · ln 0.2 / ln(1 − λ) = 3.98 s. The same test is also applied to the filtered law
  f in place of d̂ (no simulation): the time at which the estimator's first-order dynamics alone would enter the band.
- **d̂ noise (steady samples).**
  - the std of d̂ over the run, per axis (handoff 3's measure);
  - the RMS of d̂ minus its centred 2 s (41-sample) moving mean;
  - both as the mean over the group's paths.
- **Recovery d̂ (Step 2).**
  - Peak |d̂| per axis over the `metrics.window` rows.
  - The time from which |d̂_ξ| (and |d̂_η|) stays below 2× its tracking level until the end of the reference motion.
    The tracking level is the RMS of d̂ on the OF-NMPC's 0.10 m/s accuracy run of the byte-identical reference, on the
    accuracy samples with t ≥ 3 s.
- **Windup share.** For each recovery run:
  - the d̂_ξ increments Δ_k = d̂_k − d̂_{k−1} are attributed to the step k−1 → k, i.e. to row k−1's u and τ, because
    d̂_k uses the transition from z_{k−1} under u_{k−1};
  - the share is Σ_{k ≤ k\*, row k−1 curve-limited} Δ_k · sgn(d̂_{k\*}) / |d̂_{k\*}|, where k\* is the row of the peak
    |d̂_ξ|.
- **Slip indicator, `evalcore.slip_rms(log)`.** √(mean over the 4 wheels of (w_i − (Wν)_i)²) [rad/s]. W = `params.W`
  holds the rolling constraints, so Wν are the wheel speeds the measured body velocity implies without slip.
  - Averaged over the steps up to the d̂ peak, over the transient (t < settling time; the whole run if not settled),
    over the tracking phase (t ≥ settling time), and over the curve-limited and the other steps.
  - The pure-tracking reference value comes from the accuracy runs.
- **Wheel speed in the curve-limited wheel-steps (`limited_wheel_speeds.csv`).** For every wheel-step with the
  curve-limited flag (recovery, `metrics.window` rows), the end-of-step speed (next row's w, section 0) is classed as
  |w| ≥ 8.06 rad/s (beyond the no-load speed) or 2.8 ≤ |w| < 8.06 rad/s (on the falling part of the curve). The speed
  implied by the measured body velocity, |Wν| at the end of the step, is classed in the same way. The maxima of |w| and
  |Wν| are over all window rows. "OF-NMPC (until the d̂_ξ peak)" restricts the rows to those before the peak.

## 7. Solver and timing statistics

`t6_step0c_budget.lane_stats` and `evalcore.solver_stats` count every logged control step:

- **Budget hit.** acados status 7 (ACADOS_TIMEOUT): the 40 ms `timeout_max_time` of `mpc/nmpc.py` / `of_nmpc.py`, or
  0.8 T in Step 7.
- **Iteration-cap hit.** acados status 2 (ACADOS_MAXITER, 10 SQP iterations).
- In both cases the last iterate is applied (status NOT_CONVERGED).
- **compute_ms.**
  - For the MPCs: the controller's whole step, `info["step_ms"]` (state mapping, DARE terminal weight, QP or SQP,
    bookkeeping).
  - For the RL: the single-observation CPU forward pass of the exported policy.
- **qp_ms.**
  - LTV-MPC: the quadprog solve.
  - NMPC / OF-NMPC: acados `time_tot`, the whole SQP solve.
- **Statistics.** Mean, median, 95th and 99th percentile, and max over all steps of the ten paths. The margin is
  50 ms minus p99 or max.
- **Histogram.** Bins of 0.25 ms up to 60 ms, plus one overflow bin.
- **Horizon study (Step 7).** compute_ms statistics over the accuracy and the recovery run of a configuration together;
  the overrun count is the number of steps with compute_ms above that configuration's own period T.
