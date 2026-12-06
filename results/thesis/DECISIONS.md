# Decisions log (thesis steps 1–3)

Every design choice that affects how the experiments are run or evaluated. D1–D4 were proposed in the Task 0 summary
and approved by Péter on 2026-12-05 ("implement the plan … with the decisions as suggested"). Choices made later,
during the work, are listed after them with the reason; they are copied into `REPORT_steps1-3.md`.

## Approved before the experiments

- **D1 – instrument rate.** The measurement instruments (per-wheel speed PI in Task 1, body-velocity PI in Task 2) run
  at the controllers' rate: updated every T = 50 ms, torque held (zero-order hold) for the 18 physics steps, clipped to
  ±u_max, applied through the same action/actuator path (`XM430Motor`). Logging is at the physics rate (360 Hz) and
  decimated to 50 ms. Gains are chosen once from the nominal model (closed-loop poles stated in the report) and not
  tuned on the plant.
- **D2 – simulation driver.** The experiments build the TDK comparison environment itself
  (`MecanumTrackingTorqueEnvCfg_EVAL`, i.e. `Mecanum-Tracking-Torque-Eval-v0`), so the robot, materials, physics step,
  solver settings and actuator are identical to the TDK runs; the experiment scripts then step the physics themselves
  (the same calls `ManagerBasedEnv.step` makes in its decimation loop: set effort target → `scene.write_data_to_sim()` →
  `sim.step()` → `scene.update(dt)`), so that every physics step can be logged. The command/observation/reward managers
  are not used.
- **D3 – per-environment mass and friction.** Body-mass scale and roller friction are set per environment with the
  same functions the TDK robustness test uses (`randomize_rigid_body_mass`, operation "scale", on `base_link` only,
  inertia rescaled; `randomize_rigid_body_material`, static = dynamic friction, on all robot bodies), applied to
  individual env ids. The ablation (contact damping ×0.5 / ×2, roller-joint damping 0) changes the materials/actuator
  config of the environment in memory through a script flag; the asset files and `own_mecanum.py` are not modified.
- **D4 – closed-loop runs for Task 3b.** The existing `scripts/rsl_rl/eval_tracking.py`, unchanged, with the TDK final
  weights (LTV-MPC `--mpc_Q 8110.79 8110.79 104960 13.4842 13.4842 128.802 --mpc_R 400`, NMPC
  `--mpc_Q 10274.7 10274.7 1489.69 26.5071 26.5071 0.40873 --mpc_R 400`, from `logs/eval/*_bo_bryson_noise_table.md` as
  in `logs/runs/eval_final_*.sh`), nominal mass and friction, **no observation noise** (so that the logged state is the
  true state the model is compared with), 0.1 m/s. Paths: fixed heading – the ten TDK test paths of
  `eval_final_accuracy.sh` (circle, figure-eight, rounded square, sharp square, corners sharp_square/smooth/
  straight_turn, small circle, rose, slalom); tangent heading – `refs/test_tangent` (circle, ellipse, figure-eight,
  rounded square) and the tight curves (small circle, rose, slalom) regenerated with `--heading tangent`. The sharp-corner
  paths have no tangent variant (a yaw step at each corner).

## Made during the work

- **D5 – instrument gains (D1 detail).** Closed-loop time constant τ = 0.25 s on the nominal model, integral corner
  Ki/Kp = 2 s⁻¹. Per-wheel speed PI: Kp = 1.840·10⁻³ N m s/rad, Ki = 3.681·10⁻³ N m/rad (from the common-mode wheel
  acceleration A₂ + C₂ = 1970 rad s⁻² N⁻¹ m⁻¹). Body-velocity PI: Kp = (8.029 N s/m, 8.029 N s/m, 0.1100 N m s/rad),
  Ki = 2Kp. Discrete closed-loop poles on the model: |z| ≤ 0.915 (per-wheel loop: 0.505–0.915 plus one pole at 1, the
  integrators acting along the null space n, which the model cannot see); body loop 0.909 ± 0.100j on every axis.
  Anti-windup by conditional integration; the body loop scales the torque vector (keeps its direction) at the limit.
- **D6 – run timing.** Every run starts with 0.5 s of zero torque (the robot spawns 1 mm above the ground), then the
  command is ramped linearly over 1 s and held. Task 1: hold 10 s, the first 3 s after the start of the ramp are
  discarded (8 s analysed). Task 2: hold 10 s, steady window from 5 s after the start of the ramp to the end (6 s,
  i.e. 4 s after the ramp).
- **D7 – Task 1 measures.** "Slip" s = 1 − |v_act|/|v_kin| with v_kin = W⁺ φ̇_actual. A negative s means the robot moves
  faster than the kinematic model predicts (not physical slip); the forward/lateral/rotation gains are additionally
  explained by an effective projected roller angle δ′ fitted from forward and lateral motion (`t1_analyze.py`,
  `effective_roller_angle`). Ripple: relative RMS of the linearly detrended signal over the steady window; spectra with
  a Hann window over the 8 s window (0.125 Hz resolution). All Task 1 wheel speeds are the actual joint velocities.
- **D8 – Task 2 averaging and fits.** Per configuration: means of the commanded torque (= applied, checked) and of the
  period means (all 18 physics steps) of the joint velocities over the steady window. Laws fitted on the per-wheel steady
  points of forward motion, all mass scales, nominal friction, both directions; ordinary least squares, 95 % CI from the
  t distribution. sgn(φ̇) is smoothed as tanh(φ̇ / 0.1 rad/s) (wheels at rest, e.g. wheels 1 and 4 in diagonal motion,
  get no resistance; at the slowest grid speed 0.02 m/s the wheel speed is 0.66 rad/s → tanh = 0.99999). Recommended law:
  the simplest one whose AIC is within 2 of the best (parsimony). N_i = m_s g/4 with m_s = s·m₀ + 4m₁ of the
  configuration.
- **D14 – steady configurations (Task 2).** At the lowest speeds the instrument loop limit-cycles (break-away: at
  0.02 m/s lateral ~5 mN m per wheel does not start the robot, ~3.4 mN m keeps it rolling, then a ±0.13 rad/s yaw
  oscillation with ~4 s period). A configuration counts as steady when, over the steady window, the mean speed along the
  commanded direction is within 5 % of the command, its standard deviation is < 30 % of the command (roller ripple of
  rotation in place alone reaches ~22 %), and for translations the RMS yaw rate is < 0.05 rad/s. The law fits, the
  cross-motion check and the figures use the steady configurations (297 of 384); the fit on all configurations is
  reported next to it in `fit_coefficients.json` (`fits_forward_all_configurations`). The table keeps every
  configuration with its `steady` flag. (A first pass with a 20 % limit was replaced because it also rejected the
  rotation runs at 0.06 m/s, whose mean error is < 2 %.)
- **D15 – body-frame law.** Because the per-wheel forward law underpredicts the other motions, a body-frame law per
  motion is fitted as well (y = a·m_s g + b·m_s g·v on the main component), for use by the offset-free MPC.
- **D9 – ablation baseline.** The ablation variants are compared with a baseline ablation run of the same script
  (same cases, no override), not with the grid, so that only the override differs.
- **D10 – Task 3a sequences.** Feedforward: the step-averaged u_ref of `test_tangent/circle.csv` and
  `test_tangent/figure8.csv`, first 5 s, from rest (these start with the 2 s cosine speed ramp). Excitation: cosines
  (zero-mean velocity response) in F_ξ, F_η, τ, three frequencies per axis (0.23/0.61/1.07, 0.31/0.73/1.19,
  0.41/0.83/1.31 Hz), mapped with eq. 4.16, 10 s, amplitudes scaled on the nominal model to peak |v_ξ|, |v_η| = 0.10 m/s
  and |ψ̇| = 0.8 rad/s (‖v‖ ≤ 0.14 m/s). After a shorter sequence the torque is zero. Multisine rather than PRBS:
  smooth, band-limited, keeps the robot in the operating range.
- **D11 – Task 3b/3c evaluation.** Prediction starts only while the reference moves (|v_ref| > 1 mm/s or
  |ψ̇_ref| > 0.01 rad/s at k) and with k + 40 inside the log. Lag/deviation use the reference velocity direction at
  k + j. Velocity error = translational body-frame velocity error; yaw-rate error reported separately. Statistics pooled
  over all paths and both controllers (the model and the plant are the same; the controllers only differ in the
  excitation), and also per controller and heading mode. Split |ψ̇_ref(k)| < / ≥ 0.1 rad/s. The 3c model applies the
  recommended Task 2 law at the nominal load as a torque opposing each wheel's rotation, in a separate function
  (`model_rr.f_rr_batch`); the batched model matches `wheel_dynamics.f` to 2.7·10⁻¹² and `rk4_step` to 2.3·10⁻¹³.
- **D12 – Task 3b scheduling.** The four closed-loop lanes (LTV/NMPC × fixed/tangent) run in parallel as in the TDK
  (`eval_final_accuracy.sh`), but only after Task 2 has finished, so that CPU load from other experiments does not
  change the NMPC's wall-clock-capped iterations (`--nmpc_time_budget 0.04`).
- **D13 – Fig. 4-3.** Rose, 0.1 m/s, tangent heading (largest visible variation among the test paths); ±u_max given as
  text because it is ~250× the peak reference torque.
## Follow-up after the review (2026-12-05)

- **D16 – tangent heading = travel along +ξ.** `gen_dynamic_references.py --heading tangent` set ψ = φ − φ[0] without
  rotating the path, so the rose and the slalom were driven at a constant −150.0° / +57.5° to the body axis (small circle
  0.0°; the `test_tangent` shapes from `mpc/reference.py` were already 0.0°). New flag `--align_start` (default off,
  default output byte-identical) rotates each curve so that it starts along +x; with tangent heading the body-frame
  direction of travel is then 0° (|β| ≤ 0.014° on all three dynamic paths, `check_heading.py`). Used for the tangent
  tight curves of Task 3b (`run_t3b.sh --align_tangent --tangent_only`) and for Fig. 4-3 (`fig_reference_torques.py`,
  on by default for tangent heading; `--no_align` reproduces the first version). The fixed-heading lanes of the first
  run (`closed_loop_logs/20261205_092015/{ltv,nmpc}_fixed`) are reused unchanged; the tangent lanes of that run are kept
  but superseded by the aligned run.
- **D17 – body-frame law as a model.** w_rr,i = a_i m_s g sgn(ν_i) + b_i m_s g ν_i for i = ξ, η, ψ, with (a, b) from the
  forward, lateral and rotation fits of D15, entering eq. 4.12 as a generalised force (`model_rr.f_rr_batch`, kind
  "body"); nominal mass. sgn smoothed as tanh(ν_i/ε_i) with the per-wheel smoothing expressed per axis:
  ε_ξ = ε_η = 0.1 rad/s · R = 3.03 mm/s, ε_ψ = 0.1 rad/s · R/(ρ+l) = 0.0140 rad/s. The diagonal motion is not fitted: it
  is predicted by superposing the ξ and η laws (the check of follow-up 2).
- **D18 – first-version outputs kept.** Before the follow-up recomputation the first 3b/3c table, summary and figure
  were copied to `03_model_validation/v1_before_followup/` and the first Fig. 4-3 to `00_facts/v1_before_followup/`.

- **D19 – Task 3a with three models.** The open-loop figures and `table_openloop.csv` compare Isaac with the nominal
  model, the per-wheel law (d) and the body-frame law (D17), with the names and colours of
  fig_prediction_error_vs_horizon (blue dashed / orange dash-dot / green dotted); offline from the existing run
  `runs/20261205_091946_openloop`. Table columns renamed to `pos_err_mm_<model>`, `heading_err_deg_<model>`,
  `model_distance_mm_<model>`; the first-version figures/table are in `03_model_validation/v1_before_followup/`.

## Handoff 2: offset-free NMPC (2026-12-05)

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

## Handoff 3: λ selection and BO re-tune of the OF-NMPC (2026-12-05)

- **D31 – a Step A evaluation = a re-run of the NMPC tuning's batch 0** (approved before the runs). The observation
  noise comes from one generator per Isaac process whose draws depend on the number of envs and their order, so only the
  same batch composition reproduces a trial's noise. Every Step A evaluation therefore runs the NMPC's batch-0 weight
  vectors (8, same order; its `log10` entries, rebuilt with `tune_mpc_bo.weights`) through `tune_mpc_bo.run_batch` with the
  same starts, paths (`--paths` links), 10 workers, hold 1 s, default `--max_deviation`, eval_args `--obs_noise` (+
  `--of_lambda λ`, + `--seed s` for s ≠ 0), and reports trial index 2 (the NMPC's final weights); J by
  `tune_mpc_bo.objective`. Script `experiments/thesis/t5_lambda_eval.py`.
- **D32 – seeds.** "Seed" in Step A is `eval_tracking.py --seed` (the env seed and the MPC input-noise generator); the BO
  trials used the default 0. `tune_mpc_bo.py --seed` (Sobol / GP proposals) stays 0 in Step B.
- **D33 – infrastructure options in eval_args.** `--kit_args "--portable-root …"` (this account cannot write the Isaac
  env's Kit folder) is appended to the eval_args of every run (Step A: `INFRA_EVAL_ARGS`, not part of the recorded
  `eval_args`; Step B: inside `--eval_args`, so it appears in the trials' `eval_args` string). It does not change the
  evaluation (the reproducibility check reproduces all 8 recorded J of the NMPC's batch 0 exactly).
- **D34 – reproducibility check result.** NMPC, seed 0, batch-0 re-run: J(trial 2) = 52.2320 vs recorded 52.2320, and all
  8 trials of batch 0 identical to 0.0000 % – the conditions are those of the NMPC's tuning.
- **D35 – raw logs out of git.** A batch writes ~22 MB of logs; Step A raw logs go to
  `logs/tune_mpc/ofnmpc_lambda_select/<tag>/` and Step B to `logs/tune_mpc/bo_ofnmpc_bryson_noise/` (both ignored by git,
  like the existing tuning folders); the per-trial metrics are in `results/thesis/05_tuning/` (Step A JSONs, a copy of
  Step B's `trials.jsonl` and table).

- **D36 – λ* = 0.02 by the edge rule.** On the grid {0.05, 0.1, 0.2} the best mean J was at 0.05 (59.67), so the
  handoff's edge rule added 0.02 (seeds 0–2): mean J 53.52 ± 0.45, the lowest, hence λ* = 0.02. J rises monotonically
  with λ over {0.02, 0.05, 0.1, 0.2}; the handoff allows one extension only, so no smaller λ was tried. The minimum may
  lie below 0.02 (λ → 0 is the plain NMPC, mean J 52.36 ± 0.40 with these weights). Step B uses λ = 0.02.

- **D37 – Step B outcome reported as is.** The OF-NMPC's BO run (λ = 0.02, 4 × 8 trials) found nothing better than its
  batch-0 trial 2, i.e. the NMPC's final weights (J 53.2128; next best 53.5115, also batch 0). The "re-tuned" OF-NMPC is
  therefore identical to "OF-NMPC with the NMPC's weights" (the NMPC's own BO run likewise kept its batch-0 trial 2).
  Per the handoff the budget was not extended and no second run was made. The three-way comparison is at eval seed 0
  (the BO trials' conditions); the seed spread comes from Step A.

## Handoff 4: final evaluation (2026-12-05)

- **D38 – TDK results reused (Step 0).** 0a: every TDK raw log exists (recovery 6 CSVs per lane, accuracy and robustness
  10), RL checkpoint `2026-10-31_14-06-12_torque_turn_seed0/model_325.pt`. `fbf82f0` only adds classes, tasks, URDFs and
  report code; the plant (MECANUM_CFG), the torque action and the -Torque-Eval-v0 task are unchanged. 0b: LTV-MPC, NMPC
  and RL re-run on recovery 100 cm / 135° and accuracy 0.10 m/s (`logs/runs/eval_thesis_repro.sh`): all 48 CSVs have the
  same rows and every non-timing column bit-identical (max |diff| = 0), the report metrics identical
  (`06_evaluation/step0/`). The TDK logs of LTV-MPC, NMPC, RL and LTV-MPC (NMPC weights) are therefore used as they are;
  the last was not re-run (same code path and plant as the LTV-MPC, other weights).
- **D39 – parallel lanes (Step 0c).** The TDK NMPC logs (4 lanes in parallel) have 0 budget hits in 135 119 steps; the
  iteration-cap hits (1.39 %, recovery only) are deterministic (the re-run reproduces them exactly). New evaluation lanes
  run 4 in parallel, as the TDK; timing (Step 6) and horizon (Step 7) runs alone. Budget/cap hits of every NMPC/OF-NMPC
  lane are reported (`t6_step0c_budget.py`).
- **D40 – Step 1 layout.** `logs/runs/eval_thesis_ofnmpc.sh` writes new lanes into `logs/eval/thesis_{recovery,accuracy,
  robustness}/` and links the TDK lanes and reference folders there (relative links), so the TDK report code reads
  all controllers from one folder. Seed runs are `<ctl>_seed{1,2}_s100` (the four thesis controllers; the supplementary
  LTV-MPC with the NMPC's weights has seed 0 only). Runtime estimate before the run: ~6 min per run with 4 lanes (Step
  0b: 2 runs per lane in 12 min with 3 lanes), lanes of 8 / 8 / 6 / 5 runs -> ~55–65 min. Actual: 69 min (22:56 → 00:05,
  2026-12-05/06), no failed run.
- **D41 – Step 1 budget audit, one lane re-run alone.** Over the 24 new NMPC/OF-NMPC lanes (164 219 steps,
  `06_evaluation/step1/budget_new.md`) there was **one** 40 ms budget hit: OF-NMPC recovery 100 cm / 170°, slalom,
  t = 13.65 s, after 3 SQP iterations in 24 ms (typically ~3 ms), i.e. CPU contention under the four-lane load. Because
  a timeout makes the result depend on timing (TDK baseline: 0 hits), that lane was re-run alone with the identical
  command (`logs/runs/eval_thesis_rerun_alone.sh` → `logs/eval/thesis_rerun/ofnmpc_y100_psi170`, 0 budget hits,
  `step1/budget_rerun.md`). Five of six paths are bit-identical to the parallel run; the slalom differs from row 273 on
  (max 0.32 mm in position, 2.0 mN m in torque). The analysis uses the alone run: `thesis_recovery/ofnmpc_y100_psi170`
  now links to it, and the parallel run is kept as `thesis_rerun/ofnmpc_y100_psi170_parallel`. The iteration-cap hits
  (2.0 % of all steps; 1.3–15.8 % per recovery start, 0 in accuracy and robustness) are deterministic (identical count,
  623, in both runs of that lane) and are part of the controller's behaviour, as in the TDK.
- **D42 – Step 2 definitions not fixed by the handoff.** (a) The d̂ "tracking level" for the recovery decay time is the
  RMS of d̂ on the OF-NMPC's 0.10 m/s accuracy run of the byte-identical reference (accuracy samples, t ≥ 3 s), per path;
  "below 2×" must hold until the end of the reference motion. (b) Curve-limited means |τ| < |u| − 1 mN m per wheel (the
  handoff's threshold; the TDK table used 0.1 mN m). (c) Figure (b) shows the circle at 100 cm / 135°; the conditional
  30 cm / 90° case is not added, because the OF-NMPC is not lost there (no recovery run of any controller except the
  supplementary LTV-MPC with the NMPC's weights is lost). Cross-check: the TDK controllers' settling numbers equal
  `logs/eval/final_recovery_table.md` (same code).
- **D43 – Step 3 effort metrics.** RMS torque, Δu RMS (consecutive steps both inside the window), peak |u| and the
  curve-limited share are computed on the `metrics.window` rows (start to the end of the reference motion) of the
  commanded torques, all wheels. The |u| histogram uses 2 mN m bins to 200 mN m plus one 200–2000 mN m bin on the
  accuracy samples, with the reference torques at the same samples. Cross-check: the TDK controllers' accuracy and
  robustness numbers equal `logs/eval/final_{accuracy,robustness}_table.md`.
- **D44 – Step 5 d̂ vs law.** (a) Sign: d̂ is a force on the robot ([F_ξ, F_η, τ] = Wᵀu + d), the law is the resistance
  against the motion, so d̂ is compared with −w_rr(ν_measured). (b) mass_scale scales only the base link's mass in the
  plant; the law is evaluated with m g × mass_scale (eq. 4.25's m/m₀ factor), which slightly overstates the change of
  the total mass (wheels and rollers are not scaled). (c) The ratio d̂/law is the least-squares ratio through the
  origin, Σ d̂·law / Σ law², not a ratio of means, because on closed fixed-heading paths both means are near zero (the
  body-frame velocity rotates). (d) Convergence: "20 % of law_ξ" is read as 20 % of the RMS of law_ξ over the run's
  steady samples, because law_ξ crosses zero on curved fixed-heading paths. (e) Added, not requested: the same ratio and
  convergence test against the law passed through the estimator's own first-order update (`law_filtered`), to show
  from the data how much of the d̂–law gap is the estimator's lag. (f) Noise: the handoff's "fluctuation around its
  steady value" is reported as the RMS around a centred 2 s (41-sample) moving mean, next to handoff 3's std over the
  run.
- **D45 – Step 5 windup analysis.** τ is the applied torque of the last physics substep (`eval_tracking.py` reads
  `applied_torque` after `env.step`), so the curve-limited flag of row k refers to the end of step k and the matching
  wheel speed is w of row k+1. The windup share attributes d̂_k − d̂_{k−1} to row k−1 (d_raw,k uses the transition from
  row k−1 under u_{k−1}). Since every step up to the d̂ peak is curve-limited in all 48 OF-NMPC recovery runs, the share
  is 1 by construction; the end-of-step wheel speeds of the limited steps (beyond / below the no-load speed, measured
  and implied by the body motion) were added as the finer, fact-only breakdown.
- **D46 – new CLI options of `eval_tracking.py` (for Step 7).** `--mpc_N` sets the command's `preview_steps` (= the
  MPC's N, which `mpc_controller.MPCController` reads from it); `--decimation` sets `env_cfg.decimation`,
  `sim.render_interval` and the command's `preview_dt` = decimation × 1/360 s (= the MPC's T and the control period,
  which `MPCController` checks against each other). Both default to None (code path unchanged) and are refused for the
  policy. Identical-output check of the default path: the four Step 6 timing runs were made with the patched script
  and are bit-identical to the TDK / Step 1 accuracy lanes in every column except compute_ms and qp_ms
  (`step6_timing/tables.md`, max |diff| = 0). The explicit `--mpc_N 10` path is checked in Step 7 against the TDK's
  100 cm / 90° recovery lanes. RL timing needed no option: `eval_tracking.py` already logs the CPU forward pass.
- **D47 – Step 6 runs and versions.** Ran one at a time, 00:17–00:29 on 2026-12-06, no other GPU process, load < 6
  (only the run itself). `--mpc_workers 0` (the evaluation's setting). `hardware.txt`'s casadi and acados_template lines
  failed in the run (nmpc.py adds `$ACADOS_SOURCE_DIR/python` to sys.path itself); the versions were recorded right
  after in `hardware_versions.txt` (casadi 3.7.2, acados_template 0.5.1, acados v0.6.0) and both are merged, with the
  home path replaced by `~`, into `step6_timing/hardware.txt`. The thesis claim "about 8 ms per step for the LTV-MPC,
  < 0.1 ms of QP" is checked against these runs in the report.
- **D48 – Step 7 runtime estimate (before the run).** 22 runs, one at a time: per controller N ∈ {5, 20, 30} accuracy
  (N = 10 accuracy = the Step 6 run), N ∈ {5, 10, 20, 30} recovery 100 cm / 90°, T ∈ {25, 100} ms accuracy and recovery.
  Step 6 alone: ~3 min per accuracy run; recovery ~3 min (Step 1 re-run). T = 25 ms doubles the control steps (~5–6 min
  per run), T = 100 ms halves them (~2 min); every new N / T compiles a new acados solver for the NMPC (~1 min).
  Estimate: 14 × ~3.3 + 4 × ~5.5 + 4 × ~2 + ~5 (compiles, references) ≈ 80 min, range 70–100 min. The T variant is run
  because it is clean (no controller or env code change): `--decimation`, the MPC's discretisation step from the
  command's `preview_dt`, references regenerated with the TDK generators' `--T` (the T = 50 ms set is checked
  byte-identical to the TDK's before any run), NMPC budget 0.8 T via the existing `--nmpc_time_budget`.
- **D49 – Step 7 first start stopped by its own check (no run made).** The first start of
  `logs/runs/eval_thesis_horizon.sh` stopped at the reference check: the regenerated "T = 50 ms" tables differed from the
  TDK's in the torque columns only. Cause: `awk "BEGIN { print 050 / 1000 }"` reads the zero-padded `050` as octal
  (0.04; `025` → 0.021), so the generators got `--T 0.04` / `0.021`; the NMPC budget for T = 25 ms would have been
  wrong the same way. With `--T 0.05` (and without `--T`) the generators reproduce the TDK tables byte-identically. Fixed
  with `$((10#$TT))`; the folder of the failed start (references only) was deleted and the script restarted. The other
  awk calls of the thesis run scripts never see a zero-padded number (angles 45–170, distances 30 / 100, decimal
  factors), so Steps 0–1 are unaffected.
- **D50 – Steps 7–9 reporting.**
  - Step 7 runtime: 77 min (00:32–01:49, 2026-12-06), within the estimate. compute_ms is per scenario pair
    (accuracy + recovery). The overrun column counts steps over the configuration's own period T (not 50 ms). The
    trade-off figure shows the N points at T = 50 ms; the T points are in the CSV. At N = 20 / 30 the LTV-MPC process
    ran multi-threaded (numpy BLAS; load average ~16 in the run log). This is the controller's own behaviour on this
    machine, not another process, and it is stated next to the numbers.
  - Step 8 uses the generator the MPCs' tables come from (the u_ref they read); the fixed-heading table regenerated
    byte-identically.
  - Step 9: `REPORT_evaluation.md` is assembled by `experiments/thesis/t6_report.py` from
    `report_evaluation_template.md` (commands and fact-only observations written by hand, each number checked against
    the step tables) and the step scripts' `tables.md` files. The summary table is computed from the step CSVs, so the
    report's tables are exactly the script outputs.

- **Infrastructure (no effect on results).** Isaac Sim's Kit data folder and `/tmp/IsaacLab` belong to Bence's account,
  so the runs use `--kit_args "--portable-root ~/.cache/isaacsim_portable"` and `TMPDIR=~/.cache/isaaclab_tmp` (README,
  "Másik felhasználó"). The NVIDIA kernel modules were reloaded on 2026-12-05 (580.178 → 580.196, matching the
  user-space libraries installed by the unattended upgrade of 2026-12-04); all reported runs are on the GPU
  (RTX 5070 Ti, `cuda:0`). Short CPU-physics debug runs made before that were deleted and are not used anywhere.

## Handoff 5: pictures for the thesis (2026-12-06)

- **D51 – Script changes (no controller, plant, env, policy or model change).**
  - `scripts/rsl_rl/render_training_scene.py`: `--cam_azim` (default 0 = the old front camera; for 0 the new eye /
    look-at formula gives bit-identical vectors, checked numerically for elevations 35 / 50° and look-at shifts
    0 / 0.7 m), `--prefix` (default the old file name), `--settle_renders` (default 0 = the old capture right after the
    step), a printout of the camera and of the robot positions, `flush=True` on the prints (Kit's exit dropped them).
  - `scripts/rsl_rl/play_shapes.py`: `--controller ofnmpc` (eval_tracking.py's controller and options; a fresh
    controller per shape, so d̂ starts at 0); the other choices unchanged.
  - `scripts/tools/compose_recovery_video.py`, `compose_demo_recovery.py`: an "OF-NMPC" colour (purple) added.
  - New: `scripts/tools/render_urdf_geometry.py` (Tasks B2, D), `experiments/thesis/t7_b1_wheel_geometry.py` (B1),
    `t7_c_example_paths.py` (C), `t7_report.py` (report); run scripts `logs/runs/figures_thesis_scene.sh`,
    `figures_thesis_geometry.sh`, `video_thesis_ofnmpc.sh`.
- **D52 – Task A.** The scene is the training task as `render_training_scene.py` builds it (training randomisation on:
  friction and base-mass events at startup, random start pose and start point on the path, random initial errors,
  observation noise; only the speed curriculum off and time scale 1, as in the TDK picture). The ground is the
  task's own ground (Isaac Lab's default grid material), kept as in the TDK picture: it is the training scene, not
  a viewport grid helper. The painted reference window (green), the current reference point (red) and the look-ahead
  (blue) are the script's display, as in the TDK picture. `--settle_renders 30` was added after the first renders
  showed faint ghosts of earlier robot positions (temporal anti-aliasing history); the robots do not move during
  these renders. Camera parameters were iterated on preview renders until every robot was inside the frame
  (the close variant: azimuth 60°, checked by projecting the logged robot positions); the TDK picture's camera
  (front, 50°) was not used.
- **D53 – Task B2 / D method.** Isaac Sim 5.1 RTX path tracing (256 spp, OptiX denoiser), consistent with Task A
  but not through the URDF importer: the URDF is parsed and its visual meshes (STL), the hub's visual cylinder and the
  collision spheres are placed with the URDF's joint and element poses into a plain USD stage. The hub cylinder and
  the spheres are written as finely tessellated meshes of the URDF dimensions (256 sides; icosphere level 5), because
  RTX draws USD cylinder / sphere primitives with ~10 sides. Colours: the URDF `<material>` colours (chassis
  0.2/0.35/0.6, hub 0.15 grey, roller 0.85/0.55/0.1), spheres 0.05/0.35/0.80, ground 0.93 grey; linear tonemap,
  no auto exposure, one light setting for all views (calibrated so that a horizontal ground renders ~240/255).
  Background pixels (no geometry hit, from the depth buffer) are set to white; views looking down at a large ground
  have the light-grey ground as background. `roller_spheres`: the spheres and the solid roller mesh are rendered
  separately with the same camera and composited (spheres, the roller as a 30 % tint, the roller's silhouette as a
  0.15 mm line): RTX's own transparency (UsdPreviewSurface opacity: a grey refracting shell; OmniPBR cutout opacity:
  speckled) did not show the spheres inside the barrel clearly. `wheel_all_spheres` uses OmniPBR cutout opacity 0.3.
- **D54 – Task C.** All 200 fixed-heading training paths were measured; one per kind chosen by a fixed rule (smooth:
  tightest radius closest to the 0.2 m limit among the paths of median or shorter length; tight: most separate turns
  below 0.1 m; polygon: largest turning angle), excluding the TDK figure's three. Turn radius: 3-point circumradius at
  ±5 mm arc length (exact on circles); polygon turning angle: direction change summed over one corner of the stored
  table. Fixed-heading versions, as the TDK figure. The preview is drawn with the TDK's `plot_training_paths.py`.
- **D55 – Task D cameras.** Perspective: 85 mm lens (36 mm film, 23.9° horizontal), azimuth 45° (front-left),
  elevation 30°; top and side (from the right, −y) orthographic. The first perspective render (1.0 m) cut the robot;
  re-rendered at 1.45 m.
- **D56 – Task E.** Recorded alone on the machine, one run at a time, with the TDK video tools; the overlays are in
  Hungarian like the existing `thesis_media/videos/` (the compose tools' labels). The play_shapes.py logs of all three
  runs are bit-identical to the handoff-4 evaluation logs of the same cases (thesis_accuracy/{nmpc,ofnmpc}_s100
  shapes_circle, thesis_recovery/ofnmpc_y100_psi135 circle; x, y, torques, d̂ over all rows). The first recovery
  recording passed the heading as 2.35619449… rad instead of the evaluation's 2.356194 and diverged from row 2 (up to
  4 cm); it was re-recorded with 2.356194 (the first raw folder is kept as `_try1`). The MP4s (5.9 and 1.6 MB) are
  committed in `thesis_media/videos/` like the TDK's videos (§2.6 keeps only large videos out of git).
