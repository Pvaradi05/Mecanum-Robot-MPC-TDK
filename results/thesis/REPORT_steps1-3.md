# Report: thesis steps 1–3 (simulation verification, rolling resistance, model validation)

**Status:** Task 0 complete · Task 1 complete · Task 2 complete (incl. ablation) · Task 3a complete ·
Task 3b/3c __T3B_STATUS__

Branch `thesis-experiments` of `~/mecanum_tracking_tdk` (local commits, not pushed). Everything below is reproducible
from the commands in Section 1; every number has its source file in `results/thesis/`.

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
# Task 3b/3c
bash experiments/thesis/run_t3b.sh
$PY experiments/thesis/t3_prediction.py --logs results/thesis/03_model_validation/closed_loop_logs/__T3B_ID__
```

Raw data: `results/thesis/<task>/runs/<id>/raw.npz` (+ `meta.json` with commit, versions, hardware, arguments).

---

## 2. Decisions

All design choices are in `results/thesis/DECISIONS.md` (copied here in Section 7). D1–D4 were approved before the
runs; D5–D15 were taken during the work.

---

## 3. Results per task

### Task 0 – facts sheet (`00_facts/FACTS.md`)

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
- Fig. 4-3: rose, 0.1 m/s, tangent heading; peak |u_ref| = 7.74 mN m (0.40 % of u_max), ≤ 1.71 mN m between the start
  and stop accelerations.

### Task 1 – simulator verification (`01_sim_verification/`)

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

**Setup.** Same torque sequence (ZOH 50 ms) to Isaac and to the model (the controllers' RK4 map F, from Isaac's
measured initial state at rest): (1) u_ref of the circle and of the figure-eight with tangent heading, first 5 s (the
2 s cosine start ramp + constant speed); (2) multisine in F_ξ, F_η, τ (D10; amplitudes 0.631 N, 0.766 N, 0.113 N m;
model peaks 0.10 m/s, 0.8 rad/s), 10 s. The model with the Task 2 law (d) is overlaid as well.

| Sequence | after 0.5 s: pos / heading error | after 1 s | after 2 s | at the end | distance Isaac / model |
|---|---|---|---|---|---|
| u_ref circle, nominal model | 1.2 mm / 0.43° | 13.8 mm / 2.8° | 98 mm / 9.7° | 398 mm / 34.5° (5 s) | 5.6 / 403 mm |
| u_ref circle, + rolling resistance | 0.6 mm / 0.03° | 3.3 mm / 1.3° | 28 mm / 1.9° | 34 mm / 2.0° | |
| u_ref figure-eight, nominal | 1.2 mm / 0.28° | 13.8 mm / 1.5° | 98 mm / 2.0° | 403 mm / 0.3° | 5.6 / 409 mm |
| u_ref figure-eight, + rr | 0.6 mm / 0.03° | 3.3 mm / 0.8° | 28 mm / 0.8° | 31 mm / 0.6° | |
| multisine, nominal | 15.2 mm / 10.3° | 49.0 mm / 21.5° | 112 mm / 13.1° | 84 mm / 3.0° (10 s) | |
| multisine, + rr | 5.5 mm / 0.25° | 10.3 mm / 0.87° | 2.2 mm / 3.2° | 21 mm / 4.8° | |

**Observations.**
- **Feedforward alone does not move the plant:** Isaac creeps 5–6 mm in the first ~1 s and stops, because the
  reference torques (≤ 1.5 mN m) are below the rolling resistance (3.2 mN m forward) and below the break-away torque,
  while the model drives 400 mm in 5 s. This is the plant drift the MPCs must remove by feedback.
- With law (d) the model stops too, but later (~2 s) and after ~35 mm, because the smoothed sgn and the small Coulomb
  part cannot hold it at rest (no stiction in the law).
- Under the multisine the nominal model overpredicts every wheel speed and the yaw rate by roughly a factor of 2
  (fig_openloop_excitation); with the resistance the wheel speeds and the yaw rate follow Isaac closely and the
  position error stays ≤ 21 mm over 10 s. The remaining mismatch is in the heading: the model's negative yaw-rate swings
  are slightly larger than Isaac's, so its heading drifts below Isaac's by up to ~8° within the 10 s (−4.8° at the end).
  The forward-fitted law underestimates the resistance of lateral and rotational motion by 17–88 % (Task 2), so a
  direction-dependent law would be the next refinement.
- The kinematic reconstruction (50 ms, from the body velocity) and the actual joint velocities agree closely; the
  differences are the roller ripple.

### Task 3b/3c – N-step prediction error (`03_model_validation/`)

__T3B_SECTION__

---

## 4. Figures

| File | Suggested caption | Thesis section |
|---|---|---|
| `00_facts/fig_reference_torques.pdf` | Reference torques of the four wheels along the three-petal rose reference (0.1 m/s, tangent heading). The torque bound ±u_max = ±1.95 N m lies far outside the plotted range. | 4.5 (Fig. 4-3) |
| `01_sim_verification/fig_elementary_paths.pdf` | Paths of the centre of the robot for the four elementary motions at 0.10 m/s in both directions (11 s each); grey arrows: commanded direction; short lines: heading. | 3.5 |
| `01_sim_verification/fig_wheel_ripple.pdf` | Speed of wheel 1 during forward (top) and lateral (bottom) motion at 0.10 m/s: 2 s of the actual joint velocity at 360 Hz with its 50 ms samples and the command (left), and its amplitude spectrum with the roller-passing frequency f_roll and its harmonics (right). | 3.5 |
| `02_rolling_resistance/fig_resistance_vs_speed.pdf` | Steady wheel torque needed to hold a constant velocity: forward motion for five body-mass scales with the fitted load-proportional law (left); all four motions at nominal mass compared with the forward law (right). Error bars: standard deviation over the steady window. | 4.8 |
| `02_rolling_resistance/fig_resistance_vs_mass.pdf` | Body-frame rolling resistance at 0.10 m/s as a function of the body-mass scale: force for the translations (left), moment for rotation in place (right); filled/open markers: positive/negative direction. | 4.8 |
| `03_model_validation/fig_openloop_overlay.pdf` | Open-loop response to the feedforward torques of the circle (left) and the figure-eight (right) with tangent heading: Isaac Lab, the nominal model and the model with rolling resistance, from the same initial state at rest. | 4.7 |
| `03_model_validation/fig_openloop_excitation.pdf` | Open-loop response to a combined translation–rotation multisine excitation: pose and wheel speeds of Isaac Lab (joint velocities and kinematic reconstruction), the nominal model and the model with rolling resistance. | 4.7 |
| `03_model_validation/fig_prediction_error_vs_horizon.pdf` | __T3B_FIGCAP__ | 4.7 |

---

## 5. Facts and numbers for the text

__FACTS__

---

## 6. Limitations and open questions

__LIMITS__

---

## 7. Decisions (copy of `DECISIONS.md`)

__DECISIONS__
