# Report: thesis steps 1–3 (simulation verification, rolling resistance, model validation)

**Status:** Task 0 complete · Task 1 complete · Task 2 complete (incl. ablation) · Task 3a complete ·
Task 3b/3c complete · **review follow-ups F1 (tangent heading), F2 (body-frame law) and F3 (Task 3a consistency) complete**. All runs on the GPU.

Branch `thesis-experiments` of `Pvaradi05/Mecanum-Robot-MPC-TDK`. Everything below is reproducible from the commands in
Section 1; every number has its source file in `results/thesis/`.

## Follow-up (review of 2026-12-05)

All follow-ups are done; the numbers below **supersede** the tangent-heading values, the pooled 3b/3c values,
Fig. 4-3 and the Task 3a model comparison of the first version (kept in `*/v1_before_followup/`). The fixed-heading
closed-loop logs, the Task 3a Isaac run and everything in Tasks 1 and 2 are unchanged. New decisions: D16–D19
(Section 7).

### F3 – Task 3a with the body-frame law (consistency)

`t3a_analyze.py` now overlays all three models (nominal / per-wheel law (d) / body-frame law, same names and colours as
fig_prediction_error_vs_horizon) in both open-loop figures and `table_openloop.csv`, offline from the existing Task 3a
run (D19). Nominal and per-wheel values are unchanged. Body-frame law: feedforward sequences as the per-wheel law
(5 s error 33 mm, heading 0.6–0.8°); multisine 2.1 mm / −1.2° after 0.5 s (per-wheel 5.5 mm / 0.25°), RMS
body-velocity error 8.5 mm/s (per-wheel 17.0, nominal 60.2), RMS yaw-rate error 4.5 deg/s (per-wheel 3.7). Updated
numbers in the Task 3a section.

### F1 – tangent-heading references

- **Problem confirmed.** `gen_dynamic_references.py --heading tangent` used ψ = φ − φ[0] on an unrotated path, so the
  body-frame direction of travel β = atan2(v_η, v_ξ) was constant but not zero: **rose −150.0°, slalom +57.5°**, small
  circle 0.0° (it starts along +x). The `test_tangent` shapes (circle, ellipse, figure-eight, square, from
  `mpc/reference.py`) were already at 0.0°, so the Task 3a open-loop sequences were not affected.
- **Fix.** New flag `--align_start` (default off; default output byte-identical, checked for fixed and tangent tables)
  rotates each curve so that it starts along +x; then ψ = φ and the robot travels along +ξ throughout (thesis
  Sec. 3.6). `experiments/thesis/check_heading.py` measures β on any table.
- **Verification** (body-frame direction of travel over all moving samples, `heading_check_tangent_refs.json`):

  | Path (tangent heading) | before: β mean / range | after `--align_start`: β mean / max \|β\| |
  |---|---|---|
  | small circle | 0.000° / −0.008…0.010° | −0.002° / 0.014° |
  | rose | −150.001° / −150.007…−149.993° | −0.002° / 0.006° |
  | slalom | 57.518° / 57.510…57.526° | 0.000° / 0.006° |
  | circle, ellipse, figure-eight, square (`test_tangent`) | 0.000° | unchanged (0.000°) |

- **Reruns on the GPU.** Rose, slalom and small circle regenerated with `--align_start`; the two tangent lanes rerun
  (`run_t3b.sh --align_tangent --tangent_only`, unchanged `eval_tracking.py`, TDK final weights, no noise):
  `closed_loop_logs/20261205_095622_aligned/{ltv,nmpc}_tangent`, 7 paths each, none lost.
- **Fig. 4-3 redone** with the aligned rose (24.5 s): **peak |u_ref| = 6.08 mN m (0.31 % of u_max)**, per wheel 4.56 /
  6.08 / 4.55 / 6.08 mN m at the start/stop accelerations; **≤ 2.38 mN m in between**; ψ̇ up to 0.90 rad/s.
  (First version, misaligned: 7.74 mN m.)

### F2 – Task 3c with the body-frame law

**Model** (D17): w_rr,i = a_i m_s g sgn(ν_i) + b_i m_s g ν_i for i = ξ, η, ψ from the forward, lateral and rotation fits
of D15 (a = 1.44·10⁻³, 2.96·10⁻³, 1.16·10⁻³ m; b = 0.188, 0.383 s/m, 8.76·10⁻³ m s/rad), entering eq. 4.12 as a
generalised force, [F_ξ, F_η, τ] = Wᵀu − w_rr; sgn smoothed with ε = 3.03 mm/s (ξ, η) and 0.0140 rad/s (ψ). Separate
function `model_rr.f_rr_batch` (kind "body"); the controllers' model is untouched.

**Superposition check on the Task 2 diagonal runs** (`02_rolling_resistance/body_law_check.json`; steady runs, all
mass scales; measured Wᵀu_ss vs prediction from the measured steady ν):

| Motion | body-frame law: measured/predicted, R², mean error | per-wheel law (d): measured/predicted, R², mean error |
|---|---|---|
| forward (fitted) | 1.000, 0.999, +1.5 % | 1.000, 0.999, +1.5 % |
| lateral (fitted) | 1.000, 0.997, −2.5 % | 1.880, 0.778, −48.3 % |
| **diagonal (superposition, not fitted)** | **0.943, 0.982, +5.8 %** | 1.447, 0.838, −26.5 % |
| rotation (fitted) | 1.000, 0.999, +1.4 % | 1.167, 0.978, −14.5 % |

At 0.10 m/s, nominal mass, diagonal: measured F_ξ = 0.331 N, F_η = 0.579 N; body-frame law 0.311 N (−6 %), 0.632 N
(+9 %); per-wheel law 0.314 N, 0.319 N (−45 % in η). **The ξ and η laws superpose to within ~6–9 % per component.**

**Prediction error** (fixed-heading lanes of the first run + aligned tangent lanes; 25 052 starts: 13 726 fixed,
11 326 tangent; pooled over LTV-MPC and NMPC; RMS / 95th percentile; `table_prediction_error.csv`):

| Heading | j | nominal: position [mm] / heading [deg] | per-wheel law (d) | body-frame law |
|---|---|---|---|---|
| fixed | 1 | 0.37 / 0.57 · 0.041 / 0.089 | 0.17 / 0.33 · 0.041 / 0.090 | 0.11 / 0.18 · 0.047 / 0.10 |
| fixed | **10** | **36.5 / 49.6 · 1.24 / 2.36** | **11.7 / 18.6 · 0.52 / 0.98** | **2.05 / 3.80 · 0.21 / 0.40** |
| fixed | 20 | 145 / 197 · 3.80 / 7.26 | 36.4 / 57.3 · 0.93 / 1.79 | 4.60 / 8.37 · 0.32 / 0.60 |
| fixed | 40 | 572 / 788 · 12.2 / 24.2 | 96.3 / 154 · 1.64 / 3.34 | 9.58 / 17.3 · 0.50 / 1.00 |
| tangent | 1 | 0.22 / 0.32 · 0.17 / 0.37 | 0.08 / 0.15 · 0.044 / 0.087 | 0.08 / 0.14 · 0.057 / 0.11 |
| tangent | **10** | **21.2 / 24.4 · 16.4 / 37.7** | **2.40 / 3.82 · 0.65 / 1.33** | **1.92 / 3.55 · 1.51 / 2.43** |
| tangent | 20 | 81.8 / 95.6 · 65.0 / 149* | 6.76 / 9.84 · 1.26 / 2.46 | 5.50 / 9.50 · 3.37 / 5.20 |
| tangent | 40 | 289 / 378 · 91.2 / 158* | 17.5 / 24.6 · 2.31 / 4.53 | 15.8 / 23.3 · 6.98 / 10.7 |
| all | **10** | 30.5 / 48.9 · 11.0 / 30.3 | 8.84 / 18.1 · 0.58 / 1.16 | 1.99 / 3.69 · 1.03 / 2.23 |

\* heading error wrapped to ±180°. Velocity error at j = 10 (RMS): fixed 146 / 41.2 / 6.7 mm/s, tangent 88.6 / 8.1 /
6.7 mm/s (nominal / per-wheel / body-frame). LTV-MPC and NMPC agree within 3 % for every model and heading
(j = 10 position: fixed 36.5/36.4, 11.7/11.7, 2.06/2.05 mm; tangent 21.1/21.2, 2.40/2.40, 1.95/1.89 mm).

![fig_prediction_error_vs_horizon](03_model_validation/fig_prediction_error_vs_horizon.png)

**Observations.**
- **Position: the body-frame law is best in both heading modes.** At the MPC horizon (j = 10) the position error is
  2.05 mm (fixed) and 1.92 mm (tangent), against 11.7 / 2.40 mm with the per-wheel law and 36.5 / 21.2 mm nominal; the
  fixed-heading gain is large because those paths drive in every body direction, where the per-wheel law (fitted on
  forward motion) underestimates the resistance by up to ×1.9.
- **Tangent heading after the fix:** with the robot now travelling along +ξ, the per-wheel law predicts the tangent
  paths much better than before (j = 10: 2.40 mm, first version 4.1 mm), because forward motion is where it was
  fitted.
- **Heading on tangent paths: the per-wheel law is better (0.65° vs 1.51° at j = 10).** The body-frame law
  over-predicts the yaw resistance during combined translation and rotation: its signed yaw-rate error at j = 10
  (along ψ̇_ref, |ψ̇_ref| > 0.1 rad/s) is −4.0 deg/s (predicts too little rotation), the per-wheel law's +1.0 deg/s,
  the nominal model's +67 deg/s. Likely cause: the Coulomb part does not superpose. While the robot also translates,
  each wheel's direction of rotation is set by the translation, so the per-wheel Coulomb torques cancel in the yaw
  moment; the body-frame law adds its full a_ψ m_s g = 0.024 N m regardless. (Its viscous parts superpose by
  construction, because a viscous per-wheel law gives a diagonal body-frame law: b WᵀW = b (4/R²) diag(1, 1, (ρ+l)²).)
- **Recommendation for the offset-free MPC:** body-frame law for translation (ξ, η) and the per-wheel law, or the
  body-frame law with its yaw Coulomb term applied only when translation is negligible, for rotation. Alternatively
  leave the yaw remainder (≈ 2–4 deg/s) to the disturbance estimator.
- **Fixed heading, nominal: unchanged** (these logs are the first run's); the nominal model's tangent-heading heading
  error (16.4° at j = 10) is the same mechanism as before: the MPCs hold a steady yaw moment against the rotational
  resistance, which the nominal model integrates into a spin.

---

---

## 1. Run information

| Item | Value |
|---|---|
| Code | branch `thesis-experiments`; run scripts, source, asset unchanged since commit `def3686` (the "dirty" flag in some `meta.json` files only reflects analysis-script edits during the runs; checked with `git diff def3686 HEAD`) |
| Base | TDK `main` @ `16cb348` + Bence's uncommitted 2026-12-03 work (`peter/dev` @ `2d395a6`; it only adds new task variants) |
| Isaac | Isaac Sim 5.1.0, Isaac Lab 0.54.3, PhysX GPU pipeline, PyTorch 2.7.0+cu128 |
| Other | Python 3.11.15, NumPy 1.26.0, SciPy 1.15.3, Matplotlib 3.10.3, quadprog 0.1.13 (LTV-MPC), acados 0.5.1 + CasADi (NMPC) |
| Hardware | NVIDIA GeForce RTX 5070 Ti 16 GB (driver 580.196.07), Intel Core i7-10700 (16 threads), 31 GB RAM |
| Simulation | task `Mecanum-Tracking-Torque-Eval-v0` (the TDK comparison env), Δt_sim = 1/360 s, decimation 18 (T = 50 ms), all runs on `cuda:0` |
| Parallel envs | Task 1: 16 · Task 2 grid: 384, ablations: 8 each · Task 3a: 3 · Task 3b: one env per path (10 fixed / 7 tangent) per lane |

Environment once per shell: `source ~/mecanum_tracking_tdk/env.sh` (sets `$PY`, `PYTHONPATH`, `ACADOS_SOURCE_DIR`,
`TMPDIR`, `$KIT_PORTABLE`). Then, from the repository root:

```bash
# Task 0
$PY experiments/thesis/facts_parameters.py
$PY experiments/thesis/facts_roller_geometry.py
$PY experiments/thesis/fig_reference_torques.py
# Task 1
$PY experiments/thesis/t1_sim_verification.py --headless --kit_args "$KIT_PORTABLE"
$PY experiments/thesis/t1_analyze.py --run results/thesis/01_sim_verification/runs/20261205_091349
# Task 2 (grid + 4 ablation runs), then the analysis
bash experiments/thesis/run_t2.sh
D=results/thesis/02_rolling_resistance/runs
$PY experiments/thesis/t2_analyze.py --grid $D/20261205_091552_grid --ablation baseline=$D/20261205_091646_abl_baseline \
    contact_damping_x0.5=$D/20261205_091723_abl_cd050 contact_damping_x2=$D/20261205_091800_abl_cd200 \
    roller_damping_0=$D/20261205_091837_abl_roller0
# Task 3a
$PY experiments/thesis/t3a_openloop.py --headless --kit_args "$KIT_PORTABLE"
$PY experiments/thesis/t3a_analyze.py --run results/thesis/03_model_validation/runs/20261205_091946_openloop
# Task 3b/3c (first version: all four lanes, tangent tight curves NOT aligned)
bash experiments/thesis/run_t3b.sh
# Follow-up F1: aligned tangent tight curves, tangent lanes only; F2: three models
bash experiments/thesis/run_t3b.sh --align_tangent --tangent_only
$PY experiments/thesis/fig_reference_torques.py
$PY experiments/thesis/t2_body_law_check.py
C=results/thesis/03_model_validation/closed_loop_logs
$PY experiments/thesis/t3_prediction.py --lanes $C/20261205_092015/ltv_fixed $C/20261205_092015/nmpc_fixed \
    $C/20261205_095622_aligned/ltv_tangent $C/20261205_095622_aligned/nmpc_tangent
```

Raw data: `results/thesis/<task>/runs/<id>/raw.npz` (+ `meta.json` with commit, versions, hardware, arguments).

---

## 2. Decisions

All design choices are in `results/thesis/DECISIONS.md` (copied here in Section 7). D1–D4 were approved before the
runs; D5–D15 were taken during the work; D16–D19 belong to the review follow-ups.

---

## 3. Results per task

### Task 0 – facts sheet (`00_facts/FACTS.md`)

![fig_reference_torques](00_facts/fig_reference_torques.png)

- Repository map, simulation loop, contact parameters with file:line, parameter table and generator limits are in
  `FACTS.md`; `model_parameters.csv` has the Sec. 4.4 table.
- **The code integrates exactly the thesis model:** eq. 4.10 (k₂, A₂, C₂) vs the code's body-frame model, max relative
  difference of the wheel accelerations 3·10⁻¹⁵ on 10⁴ random states/inputs. W, n, wheel numbering, T, N, Δt_sim match.
- **Roller orientation** (URDF): contact rollers of wheels 1 and 4 along [1, −1]/√2, of wheels 2 and 3 along [1, 1]/√2,
  as in eq. 4.2. **In the simulator** (Task 1): a forward command moves +X, lateral +Y, diagonal along +X+Y, rotation
  turns in +ψ; all signs as in handoff Sec. 3.
- Mismatches (none blocking): **M1** total mass 2134 g (not 2137 g; body 1927.4 g); **M2** C is the `base_link` origin,
  the CoG is 0.95 mm behind it; **M3** the motor model also limits the torque by the XM430 torque–speed curve above
  2.8 rad/s; **M4** the TDK final runs used their own MPC weights (used here); **M5** the reference torques are 0.07–0.4 %
  of u_max; **M6** the 0.5/0.1 m/s² limits of thesis Sec. 3.6 hold for the training set only.
- Fig. 4-3 (redone in F1): rose, 0.1 m/s, tangent heading with travel along +ξ; peak |u_ref| = 6.08 mN m (0.31 % of
  u_max), ≤ 2.38 mN m between the start and stop accelerations. (First version, with the −150° offset: 7.74 mN m.)

### Task 1 – simulator verification (`01_sim_verification/`)

![fig_elementary_paths](01_sim_verification/fig_elementary_paths.png)
![fig_wheel_ripple](01_sim_verification/fig_wheel_ripple.png)

**Setup.** Per-wheel speed PI (D1, D5: Kp = 1.84·10⁻³ N m s/rad, Ki = 3.68·10⁻³ N m/rad, 50 ms ZOH, clip ±1.95 N m)
commanding φ̇_ref = W ν_cmd: forward, lateral, diagonal 45°, rotation in place (ψ̇ = v/(ρ+l)), both directions,
v = 0.05 and 0.10 m/s. 0.5 s at rest, 1 s linear ramp, 10 s hold; first 3 s discarded (8 s analysed). Nominal mass and
friction. Logged at 360 Hz. Wheel speeds = actual Isaac joint velocities unless stated.

**Key numbers** (means of both directions; `table_elementary_motions.csv`):

| Motion | v | dir. error | k = \|v_act\|/\|v_kin\| | R_eff | heading drift | cond. residual RMS | wheel ripple 360 Hz / 50 ms | body ripple | steady wheel torque |
|---|---|---|---|---|---|---|---|---|---|
| forward | 0.10 | ≤ 0.09° | 1.049 (s = −4.9 %) | 31.76 mm | ≤ 1.24 °/m | 0.20 rad/s (6.1 %) | 7.9 % / 8.8 % | 1.6 % | 3.33 mN m |
| lateral | 0.10 | ≤ 0.04° | 0.958 (s = +4.2 %) | 29.02 mm | ≤ 0.56 °/m | 0.33 rad/s (9.9 %) | 6.9 % / 6.7 % | 4.9 % | 6.30 mN m |
| diagonal | 0.10 | ≤ 0.67° | 0.974 (s = +2.6 %) | 29.50 mm | ≤ 0.90 °/m | 0.23 rad/s (4.8 %) | 3.4 % / 3.3 % | 1.7 % | 4.34 mN m* |
| rotation | 0.10 | – | 1.017 (s = −1.7 %) | 30.80 mm | – | 0.33 rad/s (10.0 %) | 8.6 % / 8.8 % | 8.7 % | 3.86 mN m |
| forward | 0.05 | ≤ 0.18° | 1.048 | 31.74 mm | ≤ 0.61 °/m | 0.20 rad/s (12.1 %) | 22.8 % / 24.5 % | 6.3 % | 1.86 mN m |
| lateral | 0.05 | ≤ 0.08° | 0.965 | 29.22 mm | ≤ 0.56 °/m | 0.17 rad/s (10.1 %) | 22.2 % / 22.9 % | 11.4 % | 3.66 mN m |
| diagonal | 0.05 | ≤ 0.53° | 0.975 | 29.52 mm | ≤ 0.86 °/m | 0.12 rad/s (5.3 %) | 8.5 % / 8.9 % | 3.8 % | 2.06 mN m* |
| rotation | 0.05 | – | 1.013 | 30.68 mm | – | 0.28 rad/s (16.8 %) | 21.3 % / 21.5 % | 20.3 % | 2.34 mN m |

\* mean over all four wheels; in diagonal motion wheels 2, 3 carry ~7 mN m and the resting wheels 1, 4 ~0.4–2 mN m.
k: ratio of the actual speed of C to the kinematic prediction W⁺φ̇ from the actual joint velocities; s = 1 − k;
R_eff = R(1 − s), R = 30.28 mm. Cond. residual: φ̇₄ − (φ̇₁ + φ̇₂ − φ̇₃), in % of the largest mean wheel speed.

**Observations.**
- **Directions match Mecanum theory:** direction errors ≤ 0.7° (largest for diagonal), heading drift ≤ 1.3°/m, the
  centre of a rotating robot moves ≤ 0.35 mm/s.
- **The kinematic gain is direction dependent, not a single rolling radius.** Forward motion is 4.9 % *faster* than
  W predicts (k > 1, i.e. negative "slip", R_eff = 31.76 mm > R), lateral 4.2 % slower (R_eff = 29.02 mm). Both are
  explained together by an **effective projected roller angle δ′ = 47.5°** (instead of 45°) with an unchanged radius
  (fitted scale 1.002): this predicts k_rot = 1.021 for rotation in place (measured 1.015). Diagonal motion is not
  explained by δ′ (predicted 1.003, measured 0.975): there is genuine slip of ~2.8 %, with only two wheels driving
  against the rolling resistance of the two resting wheels' rollers. A likely geometric cause of δ′ > 45° is the finite
  roller: away from its bottom position the contact roller's axis is tilted, its ground projection is steeper than 45°,
  and the contact point lies off the roller centre (not checked further).
- **Contact sag** 0.19 mm (0.205 mm in diagonal motion, two wheels loaded more) → R − sag = 30.09 mm (−0.6 %). The sag
  alone would make every motion 0.6 % slower; it is small compared with the ±4–5 % direction-dependent gain.
- **Lateral is not the worst motion for slip in this simulation:** forward/lateral errors are kinematic (δ′), the only
  genuine slip is diagonal (2.6 %). Lateral needs the largest torque (6.3 mN m vs 3.3 mN m forward at 0.10 m/s).
- **Inter-wheel slip:** the wheel-speed condition (4.4) is violated by 0.12–0.33 rad/s RMS (5–17 % of the wheel speed);
  this is mostly the roller ripple of the individual wheels (the mean residual is small).
- **Roller ripple:** clear spectral peaks at f_roll = 9|φ̇|/(2π) and its second harmonic (forward 0.10 m/s: f_roll =
  4.76 Hz, peak at 5.00 Hz; lateral 4.72 Hz, peak 4.62 Hz; rotation 4.71 Hz, peak 4.88 Hz; diagonal 6.70 Hz, peak
  6.62 Hz). Relative wheel-speed ripple 3–9 % at 0.10 m/s and 8–24 % at 0.05 m/s (the amplitude in rad/s is similar,
  the mean halves). The body velocity is smoother (1.6–8.7 % at 0.10 m/s), worst for rotation in place. The 50 ms
  samples carry the same ripple RMS as the 360 Hz signal (aliased), i.e. a controller sampling at 20 Hz sees it as noise.

### Task 2 – rolling-resistance identification (`02_rolling_resistance/`)

![fig_resistance_vs_speed](02_rolling_resistance/fig_resistance_vs_speed.png)
![fig_resistance_vs_mass](02_rolling_resistance/fig_resistance_vs_mass.png)

**Setup.** Body-velocity PI (D1, D5: Kp = 8.03 N s/m (ξ, η), 0.110 N m s/rad (ψ), Ki = 2Kp; u = W(WᵀW)⁻¹w, clip
±1.95 N m, 50 ms ZOH). Grid: 4 motions × 2 directions × v ∈ {0.02, …, 0.12} m/s × body-mass scale {0.6, 0.8, 1.0, 1.2,
1.4} (roller friction 0.9) + at mass 1.0 roller friction {0.3, 0.7, 1.1}: 384 configurations in one process. Largest
commanded wheel speed 5.60 rad/s (diagonal 0.12 m/s) < 8.06 rad/s. 0.5 s rest, 1 s ramp, 10 s hold; steady window
5–11 s. 297 of 384 configurations are steady (D14); the non-steady ones are all v = 0.02 m/s, rotation at
v ≤ 0.06 m/s and some lateral runs at 0.04 m/s (break-away and limit cycles at low speed, see below).
Checks: null-space component nᵀu/‖n‖ ≤ 4·10⁻⁸ mN m (none, as intended); applied = commanded torque exactly; steady
speed error ≤ 4.4 %.

**Key numbers.**
- **Nominal (mass 1.0, friction 0.9, 0.10 m/s):** forward **3.19 mN m per wheel** (c_rr = τ/(R N) = 0.0201),
  lateral 6.6 mN m, diagonal 7.0 mN m on the two driven wheels, rotation in place 3.8 mN m (ablation baseline). TDK
  Sec. 7.3: "about 4 mN m per wheel" from closed-loop tracking on mixed paths; consistent in magnitude (the TDK value is
  a path-averaged mix of directions).
- **Body frame at 0.10 m/s, nominal mass:** forward F_ξ = 0.42 N, lateral F_η = 0.87 N, diagonal 0.64 N, rotation
  τ = 0.109 N m (at ψ̇ = 0.46 rad/s).
- **Roller friction has no effect:** forward 0.10 m/s, mass 1.0: 3.21 / 3.18 / 3.19 / 3.15 mN m at μ = 0.3 / 0.7 / 0.9 /
  1.1 (as in the TDK).
- **Mass:** resistance grows almost linearly with the mass (fig_resistance_vs_mass); forward force 0.25 → 0.59 N for
  m_s 1.36 → 2.91 kg (×2.3 for ×2.1 mass).

**Law fits** (per wheel, forward, steady configurations, n = 196 points, 95 % CI; `fit_coefficients.json`):

| Law | Parameters | R² | RMSE | AIC |
|---|---|---|---|---|
| (a) Coulomb ∝ load, τ = c_rr N R sgn φ̇ | c_rr = 0.01675 [0.01601, 0.01749] | 0.911 | 0.85 mN m | −2769 |
| (b) viscous, τ = b φ̇ | b = 1.018·10⁻³ [0.977, 1.058]·10⁻³ N m s/rad | 0.926 | 0.77 mN m | −2807 |
| (c) combined | c_rr = 0.00789 [0.00659, 0.00918], b = 5.81·10⁻⁴ [5.03, 6.59]·10⁻⁴ N m s/rad | 0.958 | 0.59 mN m | −2914 |
| **(d) combined, viscous ∝ load** | **c_rr = 0.00146 [0.00119, 0.00172], b_N = 1.805·10⁻⁴ [1.775, 1.835]·10⁻⁴ N m s/(rad N)** | **0.9988** | **0.10 mN m** | **−3610** |

**Recommended: law (d)**, τ_rr,i = c_rr N_i R sgn(φ̇ᵢ) + b_N N_i φ̇ᵢ: almost purely viscous and proportional to the normal
load (at nominal load b = b_N N = 9.45·10⁻⁴ N m s/rad; the Coulomb part is 0.23 mN m, the viscous part 3.1 mN m at
0.10 m/s). Fitted on all 240 mass-grid configurations (incl. the non-steady ones) the same law gives c_rr = 0.0059,
b_N = 1.35·10⁻⁴, R² = 0.986.

**Does the forward law predict the other motions?** Only rotation, roughly. Measured / predicted body-frame
resistance: lateral **1.88**, diagonal **1.45**, rotation **1.17** (R² of the prediction 0.78 / 0.84 / 0.98). The
per-wheel law is therefore direction dependent. **Body-frame law per motion** (D15; y = a·m_s g + b·m_s g·v, steady,
nominal friction):

| Motion | a | b | R² | at 0.10 m/s, nominal |
|---|---|---|---|---|
| forward (F_ξ) | 1.44·10⁻³ [1.04, 1.84]·10⁻³ | 0.188 [0.183, 0.193] s/m | 0.996 | 0.42 N |
| lateral (F_η) | 2.96·10⁻³ [0.98, 4.93]·10⁻³ | 0.383 [0.360, 0.406] s/m | 0.976 | 0.87 N |
| diagonal | 1.32·10⁻³ [0.50, 2.15]·10⁻³ | 0.295 [0.285, 0.305] s/m | 0.993 | 0.64 N |
| rotation (τ) | 1.16·10⁻³ [0.98, 1.35]·10⁻³ m | 8.76·10⁻³ [8.33, 9.18]·10⁻³ m s/rad | 0.993 | 0.109 N m |

**Physical cause – ablation** (nominal mass, 0.10 m/s; mean wheel torque of the turning wheels relative to the
baseline run; `ablation.csv`):

| Variant | forward | lateral | diagonal | rotation |
|---|---|---|---|---|
| baseline (mN m) | 3.18 | 6.63 | 6.99 | 3.76 |
| contact damping × 0.5 | 0.65 | 0.80 | 0.72 | 0.67 |
| contact damping × 2 | 1.60 | 1.33 | 1.09 / 1.44 (±) | 1.57 |
| roller-joint damping = 0 | 1.00 | 0.58 | 0.74 | 0.93 |

- **Forward resistance is the damper of the compliant roller contact** (110 N s/m): it scales with the contact damping
  (≈ d^0.65) and does not depend on the roller-joint damping. In pure forward motion the rollers do not spin, so the
  roller joints dissipate nothing. Dissipation in the contact damper grows with the normal load and the rolling speed,
  which is the form of law (d).
- **In lateral and diagonal motion the roller joints add the rest:** without the roller-joint damping (10⁻⁵ N m s/rad)
  the lateral resistance drops to 0.58 × (3.8 mN m ≈ 1.2 × forward). At 0.1 m/s lateral the contact rollers spin at
  ≈ √2 v / r_roller ≈ 21 rad/s, so even this tiny damping dissipates a share comparable to the contact. This explains
  why the forward law underpredicts lateral (×1.88) and diagonal (×1.45) motion.
- **Low-speed break-away:** at 0.02 m/s the robot first sticks (≈ 5 mN m per wheel does not start lateral motion,
  ≈ 3.4 mN m keeps it rolling) and the instrument then limit-cycles in yaw (±0.13 rad/s, ~4 s period). The simulated
  roller contact has a static resistance larger than the rolling one; law (d) describes only the rolling part.

### Task 3a – open-loop overlays (`03_model_validation/fig_openloop_*.pdf`, `table_openloop.csv`)

![fig_openloop_overlay](03_model_validation/fig_openloop_overlay.png)
![fig_openloop_excitation](03_model_validation/fig_openloop_excitation.png)

**Setup.** Same torque sequence (ZOH 50 ms) to Isaac and to the model (the controllers' RK4 map F, from Isaac's
measured initial state at rest): (1) u_ref of the circle and of the figure-eight with tangent heading, first 5 s (the
2 s cosine start ramp + constant speed); (2) multisine in F_ξ, F_η, τ (D10; amplitudes 0.631 N, 0.766 N, 0.113 N m;
model peaks 0.10 m/s, 0.8 rad/s), 10 s. Three models, named and coloured as in fig_prediction_error_vs_horizon (D19):
nominal model, per-wheel law (d), body-frame law (D17). The comparison is offline from the one Isaac run
`runs/20261205_091946_openloop`; the first version (nominal + per-wheel law only) is in `v1_before_followup/`.

Position / heading error of the model against Isaac (`table_openloop.csv`):

| Sequence, model | after 0.5 s | after 1 s | after 2 s | at the end | distance travelled (end) |
|---|---|---|---|---|---|
| u_ref circle – Isaac | | | | | 5.6 mm |
| nominal model | 1.2 mm / 0.43° | 13.8 mm / 2.83° | 97.9 mm / 9.69° | 398 mm / 34.5° (5 s) | 403 mm |
| per-wheel law (d) | 0.6 mm / 0.03° | 3.3 mm / 1.26° | 27.8 mm / 1.94° | 34.1 mm / 1.97° | 39.3 mm |
| body-frame law | 0.6 mm / −0.07° | 3.4 mm / 0.85° | 28.8 mm / 0.87° | 33.3 mm / 0.77° | 38.8 mm |
| u_ref figure-eight – Isaac | | | | | 5.6 mm |
| nominal model | 1.2 mm / 0.28° | 13.8 mm / 1.50° | 97.9 mm / 1.96° | 403 mm / 0.32° (5 s) | 409 mm |
| per-wheel law (d) | 0.6 mm / −0.03° | 3.3 mm / 0.84° | 27.7 mm / 0.76° | 31.4 mm / 0.65° | 37.0 mm |
| body-frame law | 0.6 mm / −0.08° | 3.5 mm / 0.78° | 28.8 mm / 0.71° | 33.0 mm / 0.58° | 38.6 mm |
| multisine – Isaac | | | | | 18.8 mm (net) |
| nominal model | 15.2 mm / 10.26° | 49.0 mm / 21.54° | 111.9 mm / 13.08° | 84.0 mm / 3.04° (10 s) | 89.7 mm |
| per-wheel law (d) | 5.5 mm / 0.25° | 10.3 mm / 0.87° | 2.2 mm / −3.21° | 21.1 mm / −4.85° | 19.6 mm |
| body-frame law | **2.1 mm / −1.19°** | **3.3 mm / 0.75°** | 2.2 mm / −0.47° | 17.4 mm / −5.31° | 21.3 mm |

Over the whole 10 s multisine: max position error 172 / 21.1 / 17.4 mm, RMS body-velocity error 60.2 / 17.0 / 8.5 mm/s,
RMS yaw-rate error 20.7 / 3.67 / 4.49 deg/s, max heading difference 22.4° / 9.9° / 10.4° (nominal / per-wheel law (d) /
body-frame law).

**Observations.**
- **Feedforward alone does not move the plant:** Isaac creeps 5–6 mm in the first ~1 s and stops, because the
  reference torques (≤ 1.5 mN m) are below the rolling resistance (3.2 mN m forward) and below the break-away torque,
  while the nominal model drives 400 mm in 5 s. This is the plant drift the MPCs must remove by feedback.
- Both resistance models stop too, but later (~2 s) and after ~35–40 mm, because the smoothed sgn and the small Coulomb
  part cannot hold them at rest (no stiction in either law). On these nearly forward sequences the two laws give the
  same position (within 2 mm); the body-frame law's heading is closer to Isaac's (0.77° vs 1.97° on the circle at 5 s).
- **Under the multisine** the nominal model overpredicts every wheel speed and the yaw rate by roughly a factor of 2.
  With the per-wheel law the wheel speeds and yaw rate follow Isaac, but the lateral motion is overpredicted (Y in
  fig_openloop_excitation; the law underestimates lateral resistance ×1.88). **The body-frame law follows Isaac's Y
  closely and halves the body-velocity error** (8.5 vs 17.0 mm/s RMS; position 2.1 vs 5.5 mm after 0.5 s, 3.3 vs
  10.3 mm after 1 s).
- **Heading remains the weak point of both laws:** their yaw-rate swings are slightly too large in one direction, so the
  heading drifts below Isaac's by up to ~10° within 10 s (−4.9° / −5.3° at the end); the body-frame law's yaw-rate error
  is somewhat larger (4.49 vs 3.67 deg/s RMS), consistent with its over-predicted yaw resistance in combined motion (F2).
- The kinematic reconstruction (50 ms, from the body velocity) and the actual joint velocities agree closely; the
  differences are the roller ripple.

### Task 3b/3c – N-step prediction error (`03_model_validation/`)

> **First version.** The tangent-heading values in this section come from the first tangent lanes, where the rose and
> the slalom were driven at −150° / +57.5° to the body axis, and only the per-wheel law (d) is evaluated. The fixed-heading
> values are still valid. The current numbers (aligned tangent lanes, three models, split by heading) are in the
> Follow-up section F2 at the top; the first-version table and figure are in `03_model_validation/v1_before_followup/`.

![fig_prediction_error_vs_horizon, first version](03_model_validation/v1_before_followup/fig_prediction_error_vs_horizon.png)

**Setup.** The existing `scripts/rsl_rl/eval_tracking.py`, unchanged (D4): LTV-MPC and NMPC with the TDK final weights,
nominal mass and friction, no observation noise, 0.1 m/s, robot starting on the reference. Fixed heading: the ten TDK
test paths (regenerated; all ten byte-identical to the TDK's `logs/eval/final_accuracy/refs_s100`); tangent heading:
`test_tangent` circle, ellipse, figure-eight, rounded square + small circle, rose, slalom regenerated with
`--heading tangent`. 4 lanes × (10 or 7) paths = 34 closed-loop runs, none lost. Logs every 50 ms in
`closed_loop_logs/20261205_092015/` (kept for later reuse; `weights.txt`, `refs_vs_tdk.txt`, generator log there too).
Offline (D11): from every logged instant k while the reference moves, the model starts at z_k = from_world(x_k)
(wheel speeds reconstructed from the body velocity, as in the controllers) and is propagated with the logged torques
for j = 1…40 steps; 25 148 start points per model (12 574 per controller: 6 863 fixed, 5 711 tangent heading).
3c: the same with law (d) of Task 2 as a torque opposing each wheel's rotation (nominal load), in a separate model
function. Checks: commanded = applied torque except ≤ 3 single physics steps per path where a wheel-speed spike reached
the XM430 curve (the logged `tau` is the last physics step only); the NMPC hit its iteration/time cap (status 3) in
≤ 9 steps per path.

**Key numbers** (pooled over both controllers and all 17 paths; RMS / 95th percentile; `table_prediction_error.csv`):

| j (time) | model | position [mm] | lag [mm] | deviation [mm] | heading [deg] | velocity [mm/s] | yaw rate [deg/s] |
|---|---|---|---|---|---|---|---|
| 1 (0.05 s) | nominal | 0.31 / 0.53 | 0.30 / 0.52 | 0.08 / 0.17 | 0.11 / 0.29 | 12.9 / 21.7 | 4.6 / 12.0 |
| 1 | + rolling resistance | 0.14 / 0.29 | 0.12 / 0.26 | 0.08 / 0.17 | 0.04 / 0.09 | 5.8 / 12.0 | 1.5 / 3.1 |
| **10 (0.5 s = N T)** | nominal | **31.0 / 48.9** | 30.2 / 48.8 | 6.9 / 15.2 | **10.9 / 30.0** | 125 / 197 | 43.5 / 120 |
| **10** | + rolling resistance | **9.1 / 18.1** | 8.0 / 17.9 | 4.3 / 9.3 | **0.57 / 1.14** | 31.9 / 63.7 | 2.0 / 4.1 |
| 20 (1 s) | nominal | 122 / 195 | 118 / 195 | 33.5 / 78.0 | 43.2 / 120 | 251 / 391 | 86 / 240 |
| 20 | + rolling resistance | 28.2 / 56.1 | 24.8 / 56.0 | 13.3 / 28.9 | 1.08 / 2.08 | 43.9 / 87.7 | 2.1 / 4.2 |
| 40 (2 s) | nominal | 469 / 780 | 438 / 779 | 178 / 433 | 62.7 / 138* | 472 / 781 | 167 / 478 |
| 40 | + rolling resistance | 74.3 / 151 | 65.6 / 151 | 36.6 / 83.4 | 1.99 / 3.88 | 49.9 / 101 | 2.2 / 4.4 |

\* the heading error is wrapped to ±180°, so the nominal model's 95th percentile saturates beyond j ≈ 22.

Per controller and heading mode at j = 10 (position RMS / heading RMS):

| | nominal model | + rolling resistance |
|---|---|---|
| LTV-MPC, fixed heading | 36.5 mm / 1.23° | 11.7 mm / 0.51° |
| NMPC, fixed heading | 36.4 mm / 1.26° | 11.7 mm / 0.53° |
| LTV-MPC, tangent heading | 22.6 mm / 16.1° | 4.1 mm / 0.65° |
| NMPC, tangent heading | 22.7 mm / 16.0° | 4.1 mm / 0.62° |

**Observations.**
- **Over one MPC horizon (N T = 0.5 s) the nominal model's position error is 31 mm RMS (49 mm 95th pct.), almost all
  of it along the path (lag 30 mm vs deviation 7 mm).** The cause is the rolling resistance: in closed loop the MPCs
  apply ~3–6 mN m per wheel to hold the speed, and the nominal model turns that torque into acceleration (velocity
  error 125 mm/s after 0.5 s at a path speed of 100 mm/s). This is the mechanism behind the steady lag of the MPCs in
  the TDK (Sec. 7.2–7.3).
- **With law (d) the position error at j = 10 drops by 3.4× to 9.1 mm RMS, the heading error by 19× to 0.57°, the
  yaw-rate error from 43.5 to 2.0 deg/s.** The identified mismatch explains most of the prediction error; what remains
  grows roughly linearly with j (constant-velocity error ~30–50 mm/s), consistent with the forward law
  underestimating the lateral/diagonal resistance (fixed-heading paths, 11.7 mm, are worse than tangent-heading paths,
  4.1 mm, which drive more along ξ).
- **Heading:** with fixed heading the nominal heading error is only 1.2° at j = 10, but with tangent heading it is
  16°: the MPCs apply a steady yaw moment against the rotational resistance, which the nominal model integrates into a
  spin (yaw-rate error 64 deg/s at j = 10). Split by the reference yaw rate at k: |ψ̇_ref| < 0.1 rad/s → 1.7° (nominal)
  / 0.50° (with resistance); ≥ 0.1 rad/s → 20.0° / 0.72°.
- **LTV-MPC vs NMPC:** identical within 1 % (same model, same plant; the controllers only change the excitation).
- **Validity range:** with the nominal model, a 10 mm position error is reached after ~6 steps (0.3 s) and 1° heading
  error after ~3 steps on tangent paths; with the resistance law 10 mm is reached after ~11 steps (0.55 s) and 1° after
  ~19 steps (0.95 s).

---

## 4. Figures

| File | Suggested caption | Thesis section |
|---|---|---|
| `00_facts/fig_reference_torques.pdf` | Reference torques of the four wheels along the three-petal rose reference (0.1 m/s, tangent heading). The torque bound ±u_max = ±1.95 N m lies far outside the plotted range. | 4.5 (Fig. 4-3) |
| `01_sim_verification/fig_elementary_paths.pdf` | Paths of the centre of the robot for the four elementary motions at 0.10 m/s in both directions (11 s each); grey arrows: commanded direction; short lines: heading. | 3.5 |
| `01_sim_verification/fig_wheel_ripple.pdf` | Speed of wheel 1 during forward (top) and lateral (bottom) motion at 0.10 m/s: 2 s of the actual joint velocity at 360 Hz with its 50 ms samples and the command (left), and its amplitude spectrum with the roller-passing frequency f_roll and its harmonics (right). | 3.5 |
| `02_rolling_resistance/fig_resistance_vs_speed.pdf` | Steady wheel torque needed to hold a constant velocity: forward motion for five body-mass scales with the fitted load-proportional law (left); all four motions at nominal mass compared with the forward law (right). Error bars: standard deviation over the steady window. | 4.8 |
| `02_rolling_resistance/fig_resistance_vs_mass.pdf` | Body-frame rolling resistance at 0.10 m/s as a function of the body-mass scale: force for the translations (left), moment for rotation in place (right); filled/open markers: positive/negative direction. | 4.8 |
| `03_model_validation/fig_openloop_overlay.pdf` | Open-loop response to the feedforward torques of the circle (left) and the figure-eight (right) with tangent heading: Isaac Lab, the nominal model, the model with the per-wheel rolling-resistance law and the model with the body-frame law, from the same initial state at rest. | 4.7 |
| `03_model_validation/fig_openloop_excitation.pdf` | Open-loop response to a combined translation–rotation multisine excitation: pose, wheel speeds and yaw rate of Isaac Lab (joint velocities and kinematic reconstruction), the nominal model, the model with the per-wheel rolling-resistance law and the model with the body-frame law. | 4.7 |
| `03_model_validation/fig_prediction_error_vs_horizon.pdf` | N-step-ahead prediction error of the control-oriented model on closed-loop data of the LTV-MPC and the NMPC, fixed heading (top, 10 paths) and tangent heading (bottom, 7 paths): RMS (solid) and 95th percentile (dashed) of the position (left) and heading (right) error versus the number of prediction steps, for the nominal model, the model with the per-wheel rolling-resistance law and the model with the body-frame law. The dotted line marks the MPC horizon N = 10. | 4.7 |

---

## 5. Facts and numbers for the text

Simulation and model (Task 0)
- Total mass 2134 g (body 1927.4 g, wheel 51.65 g incl. 9 rollers × 2.118 g); m_e = 2.2147 kg, J_e = 0.030353 kg m²,
  J_C = 0.026567 kg m²; R = 30.28 mm, ρ = 64 mm, l = 152.6 mm; A₂ = 2670.7, C₂ = −700.9 (kg m²)⁻¹, k₂ = 0.03368.
- The code's model equals eq. 4.10 to 3·10⁻¹⁵ (relative); u_max = 1.95 N m; ω_max = 8.06 rad/s (77 rpm, 12 V).
- Contact: 6 spheres per roller (radii 5.0–6.6 mm), compliant contact 2.5·10⁴ N/m, 110 N s/m, friction 0.9, roller-joint
  damping 10⁻⁵ N m s/rad, PhysX TGS, 8/1 solver iterations, Δt = 1/360 s.
- Peak reference torque on the test paths 1.3–10 mN m (0.07–0.5 % of u_max); 6.08 mN m on the tangent rose (Fig. 4-3).

Simulator verification (Task 1)
- Direction error of the elementary motions ≤ 0.7° (forward ≤ 0.09°, lateral ≤ 0.04°, diagonal ≤ 0.67°); heading drift
  ≤ 1.3°/m; the centre moves ≤ 0.35 mm/s during rotation in place.
- Kinematic gain |v_act|/|v_kin| at 0.10 m/s: forward 1.049, lateral 0.958, diagonal 0.974, rotation 1.017 (slip
  −4.9 %, +4.2 %, +2.6 %, −1.7 %); effective roller angle δ′ = 47.5° explains forward, lateral and rotation (radius
  scale 1.002); genuine slip only in diagonal motion (~2.8 %).
- R_eff (from slip): forward 31.8 mm, lateral 29.0 mm, diagonal 29.5 mm, rotation 30.8 mm; static contact sag 0.19 mm
  (R − sag = 30.09 mm, −0.6 %).
- Wheel-speed condition (4.4) residual 0.12–0.33 rad/s RMS (5–17 % of the wheel speed), mainly roller ripple.
- Roller ripple at f_roll = 9|φ̇|/(2π) (4.7 Hz at 0.10 m/s) and 2 f_roll; relative wheel-speed ripple 3–9 % at
  0.10 m/s, 8–24 % at 0.05 m/s; body-velocity ripple 1.6–8.7 % at 0.10 m/s (rotation worst); 50 ms samples see the
  same RMS (aliased).

Rolling resistance (Task 2)
- Nominal, 0.10 m/s: forward 3.19 mN m per wheel (c_rr = 0.020), lateral 6.6, diagonal 7.0 (driven wheels), rotation
  3.8 mN m; body frame F_ξ = 0.42 N, F_η = 0.87 N, diagonal 0.64 N, τ = 0.109 N m. TDK: ~4 mN m.
- Recommended law: τ_rr,i = c_rr N_i R sgn φ̇ᵢ + b_N N_i φ̇ᵢ, c_rr = 0.00146 [0.00119, 0.00172],
  b_N = 1.805·10⁻⁴ [1.775, 1.835]·10⁻⁴ N m s/(rad N), R² = 0.9988, RMSE 0.10 mN m (forward, 196 points);
  at nominal load b = 9.45·10⁻⁴ N m s/rad: the resistance is ~93 % viscous at 0.10 m/s.
- Scales with mass (forward force ×2.3 for ×2.1 total mass); independent of roller friction 0.3–1.1 (±1 %).
- The forward law underestimates lateral ×1.88, diagonal ×1.45, rotation ×1.17; body-frame laws per motion
  y = a m_s g + b m_s g v fit with R² = 0.976–0.996.
- Ablation: contact damping ×0.5 / ×2 → forward resistance ×0.65 / ×1.60; roller-joint damping 0 → forward ×1.00,
  lateral ×0.58, diagonal ×0.74, rotation ×0.93.
- Break-away at 0.02 m/s: ~5 mN m per wheel does not start lateral motion, ~3.4 mN m keeps it rolling.

Model validation (Task 3; values after the follow-up)
- Position prediction error after N = 10 steps (0.5 s), RMS: nominal 36.5 mm (fixed heading) / 21.2 mm (tangent);
  per-wheel law 11.7 / 2.40 mm; body-frame law 2.05 / 1.92 mm.
- Heading prediction error after 10 steps, RMS: nominal 1.24° / 16.4°; per-wheel law 0.52° / 0.65°; body-frame law
  0.21° / 1.51°.
- Superposing the ξ and η body-frame laws predicts the diagonal resistance within 6 % (R² = 0.982); the per-wheel law
  underestimates it by 27 %.
- Tangent-heading references: body-frame direction of travel |β| ≤ 0.014° after the fix (rose was −150°, slalom +57.5°).

First-version values (tangent lanes not aligned, per-wheel law only):
- Feedforward torques alone (circle, figure-eight, tangent heading, from rest): Isaac moves 5.6 mm in 5 s, the nominal
  model 403–409 mm; with either resistance law the 5 s error is 31–34 mm.
- Multisine (‖v‖ ≤ 0.14 m/s, |ψ̇| ≤ 0.8 rad/s): error after 0.5 s 15.2 mm / 10.3° (nominal), 5.5 mm / 0.25° (per-wheel
  law), 2.1 mm / 1.2° (body-frame law); RMS body-velocity error over 10 s 60.2 / 17.0 / 8.5 mm/s.
- Closed-loop logs, position prediction error after N = 10 steps (0.5 s): RMS 31.0 mm (95th pct. 48.9 mm) nominal,
  9.1 mm (18.1 mm) with rolling resistance; after 1 step 0.31 / 0.14 mm; after 40 steps 469 / 74 mm.
- Heading prediction error after 10 steps: 10.9° (nominal; 1.2° fixed heading, 16° tangent heading) vs 0.57° with
  rolling resistance; yaw-rate error 43.5 vs 2.0 deg/s.
- The position error is mostly lag (j = 10: lag 30.2 mm vs deviation 6.9 mm, nominal).

---

## 6. Limitations and open questions

- **Simulation only.** The contact parameters (stiffness, damping, friction) are guesses in `own_mecanum.py`; the
  identified resistance is a property of the simulated compliant contact and of the roller-joint damping, not a
  measurement of the real robot. Its size scales sub-linearly with the contact damping (≈ d^0.65).
- **Direction dependence.** Law (d) is fitted on forward motion and underestimates lateral (×1.88), diagonal (×1.45) and
  rotational (×1.17) resistance. The body-frame law (F2) fixes translation (diagonal by superposition within 6 %) but
  over-predicts the yaw resistance during combined translation and rotation (Coulomb terms do not superpose; −4 deg/s
  yaw-rate bias at j = 10 on tangent paths). For the offset-free MPC: body-frame law for ξ, η and the per-wheel law (or
  a translation-gated yaw Coulomb term) for ψ, or leave the remainder to the disturbance estimator.
- **Break-away is not modelled.** At ≤ 0.02 m/s the plant shows static resistance above the rolling one; the smoothed
  sgn in law (d) cannot hold the model at rest (Task 3a: the model with resistance still drifts 31–34 mm from rest).
  87 of 384 Task 2 configurations are low-speed limit cycles and are excluded from the fits (D14).
- **The kinematic model is off by ±5 % depending on direction** (effective roller angle 47.5°). This is a separate
  mismatch from the resistance; it is not corrected in the 3c model and shows up as velocity-dependent position drift.
  Whether the controllers should use an effective δ′ is an open question.
- **Instrument effects (Task 1).** The per-wheel PI's integrators can act along the null space n (the model cannot see
  it): measured n-components up to ~1 mN m, i.e. the front/rear torque split in Task 1 is partly the instrument's; the
  resistance numbers come from Task 2, whose body-velocity loop has no n-component (≤ 4·10⁻⁸ mN m). At 20 Hz the
  instruments do not reject the roller ripple (by design, D1).
- **Closed-loop data (3b).** Inputs and states are correlated through the feedback; the prediction error depends on
  the excitation the controllers generate (here 0.1 m/s, starting on the reference). Statistics are pooled over paths
  and both controllers; heading errors wrap at ±180°, so the nominal model's long-horizon heading percentiles saturate.
- **TDK comparison.** The TDK's "~4 mN m per wheel" came from closed-loop tracking on mixed paths; here forward is
  3.2 mN m, lateral 6.6, rotation 3.8, so the TDK value is consistent as a path-mixed average but not a single number.
- **Thesis text to update:** total mass 2134 g (M1); C is the base_link origin, not exactly the CoG (M2); the motor's
  torque–speed curve (M3); the training-set acceleration limits of Sec. 3.6 (M6); "lateral slip is expected to be
  worst" does not hold here: lateral needs the largest torque, but only diagonal motion slips.

---

## 7. Decisions (copy of `DECISIONS.md`)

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

- **Infrastructure (no effect on results).** Isaac Sim's Kit data folder and `/tmp/IsaacLab` belong to Bence's account,
  so the runs use `--kit_args "--portable-root ~/.cache/isaacsim_portable"` and `TMPDIR=~/.cache/isaaclab_tmp` (README,
  "Másik felhasználó"). The NVIDIA kernel modules were reloaded on 2026-12-05 (580.178 → 580.196, matching the
  user-space libraries installed by the unattended upgrade of 2026-12-04); all reported runs are on the GPU
  (RTX 5070 Ti, `cuda:0`). Short CPU-physics debug runs made before that were deleted and are not used anywhere.
