# Facts sheet: repository, simulation loop, parameters (handoff Task 0)

Generated 2026-12-05 on branch `thesis-experiments` (base `peter/dev` @ 2d395a6, which is TDK `main` @ 16cb348 + Bence's
uncommitted 2026-12-03 work; that work only adds new robot/task variants and does not change the TDK plant or
controllers). Paths are relative to the repository root. `PKG` = `source/mecanum_tracking_ws/mecanum_tracking_ws`.

Numbers in this sheet are reproduced by `experiments/thesis/facts_parameters.py` (→ `model_parameters.csv/.json`),
`experiments/thesis/facts_roller_geometry.py` and `experiments/thesis/fig_reference_torques.py`.

---

## 1. Repository map

| What | Where | One line |
|---|---|---|
| Robot asset (URDF → USD at start-up) | `assets/robots/own_mecanum/robot_measured.urdf` | 41 links: chassis, 4 hubs, 36 rollers; weighed masses; Isaac Lab converts it to USD on every launch (`UrdfFileCfg`, `make_instanceable`, `merge_fixed_joints`). |
| Robot / actuator / material config | `PKG/robots/own_mecanum.py` (`MECANUM_CFG`) | Contact material, roller damping, XM430 torque-mode actuator, solver iterations. |
| Motor model | `PKG/robots/actuators.py` (`XM430Motor`) | Command clipped to ±1.95 N m and to the linear torque–speed curve 3.0 (1 − \|φ̇\|/8.06) N m (never reversed). |
| Environment (scene, sim settings, tasks) | `PKG/tasks/manager_based/mecanum_tracking/tracking_env_cfg.py` | `MecanumTrackingTorqueEnvCfg(_EVAL)` = the TDK comparison task (`Mecanum-Tracking-Torque-Eval-v0`). |
| Torque action (ZOH) | `PKG/tasks/.../mdp/torque_actions.py` | Clip ±u_max, hold for the 18 physics steps of one control period. |
| Reference command (preview rows) | `PKG/tasks/.../mdp/trajectory_command.py`, `traj_utils.py` | Tabulated reference (10 ms grid), anchored to the start pose, current row + N = 10 preview rows at T = 50 ms. |
| Model parameters from the URDF | `PKG/mpc/params.py` (`from_urdf`, `RobotParams`) | m_s, J_C, J1, R, ρ, l; properties `W`, `G = Wᵀ`, `G_pinv = W(WᵀW)⁻¹`, `m_e`, `J_e`. |
| Continuous model **f** and RK4 map **F** | `PKG/mpc/wheel_dynamics.py` (`f`, `rk4_step`, `rk4_jacobians`) | State z = [X, Y, ψ, φ̇₁, φ̇₂, φ̇₃]; body-frame form eq. 4.12 written for the wheel speeds; used by both MPCs. (`dynamics.py`: the same model with the world velocity state, used only by `--mpc_state world`.) |
| CasADi copy of f (NMPC) | `PKG/mpc/wheel_dynamics_casadi.py` | Same equations for acados. |
| Kinematic reconstruction of the state | `wheel_dynamics.from_world` (default), `from_encoders` (option) | Wheel speeds from the measured body velocity via W (default), or from the 4 joint velocities projected with W⁺. |
| Inverse dynamics, u_ref | `PKG/mpc/reference.py` (`Reference`), `PKG/mpc/tables.py` (`path_table`, `reference_table`) | w_ref from eq. 4.12/4.14, u_ref = W(WᵀW)⁻¹ w_ref, step-averaged over T (eq. 4.19). |
| Trajectory generators | `scripts/tools/gen_shape_references.py`, `gen_corner_references.py`, `gen_dynamic_references.py`, `gen_training_trajectories.py` | Test sets (shapes, corners, tight curves) and training sets; all write t, X, Y, θ, vx, vy, ω, τ₁…τ₄ tables. |
| Reference sets | `PKG/tasks/.../refs/` | `test_shapes`, `test_corners_*`, `test_dynamic(_slow)`, `test_fixed`, `test_tangent`, `tune_mpc`, training sets (not in git, regenerable). |
| LTV-MPC | `PKG/mpc/lmpc.py` (`LinearMPCv2`) | RK4-Jacobian LTV model along the reference, DARE terminal weight, QP with quadprog, hard torque box. |
| NMPC | `PKG/mpc/nmpc.py` (`NonlinearMPC`) | acados multiple-shooting SQP (Gauss–Newton, HPIPM), same cost/constraints as the LTV-MPC. |
| MPC ↔ env adapter | `scripts/rsl_rl/mpc_controller.py` (`MPCController`) | One controller per env, state reconstruction, weights, optional worker processes. |
| Closed-loop evaluation (all controllers) | `scripts/rsl_rl/eval_tracking.py` | One env per trajectory, writes the common 50 ms CSV log (below). |
| TDK final runs | `logs/runs/eval_final_{accuracy,recovery,robustness}.sh` | Exact commands and weights of the TDK results. |
| RL policy | `scripts/rsl_rl/train.py`, `logs/rsl_rl/mecanum_tracking_torque/*_torque_turn_seed0/` | Out of scope (not touched). |
| Metrics | `scripts/tools/metrics.py` | Lag/deviation decomposition, RMSE, settling time. |
| Tests | `tests/test_mpc.py`, `tests/test_nmpc.py`, `tests/test_traj_utils.py`, `tests/test_metrics.py` | All pass on this branch (2026-12-05). |

**How a controller is called each step** (`eval_tracking.py`, loop over k): read the ground-truth state
x = [X, Y, ψ, Ẋ, Ẏ, ψ̇] of the `base_link` origin (`mpc_controller.robot_state`) and the 11 preview rows →
`MPCController.__call__` reconstructs z = [X, Y, ψ, φ̇₁…φ̇₃] (`from_world`) and calls `ctrl.step(z, z_ref, u_ref, u_prev)`
per env → u (4 torques, N m) → action = u / 0.25 → `env.step` (clip ±1.95 N m, ZOH 18 physics steps).

**What is logged today** (one CSV per trajectory, every 50 ms): `t, x, y, yaw, vx, vy, wz` (state before the step,
world frame), `x_ref … wz_ref`, `u_0..3` (commanded torque after the clip), `tau_0..3` (torque the motor model applied at
the last physics step of the period), `w_0..3` (actual wheel joint velocities from Isaac), `compute_ms`, `failed`, and the
solver columns (`qp_ms, status, slack_max, dare_iters` for the LTV-MPC; `iterations, kkt, acados_status, …` for the
NMPC). Nothing is logged at the physics rate.

---

## 2. Simulation loop (for thesis Sec. 3.4)

- **Language / libraries:** Python 3.11; Isaac Sim 5.1.0 (PhysX 5, GPU pipeline) + Isaac Lab 0.54.3; PyTorch 2.7.0 (env
  tensors on the GPU); NumPy for the controllers; LTV-MPC QP: quadprog; NMPC: CasADi + acados 0.5.1 (generated C code,
  HPIPM); RL: rsl-rl 5.0.1 (not used here).
- **Components and rates:**
  1. *Reference generator* (offline): tables at 10 ms with (X, Y, ψ, Ẋ, Ẏ, ψ̇) and step-averaged u_ref (N m).
  2. *Reference command* (Isaac Lab command term, 20 Hz): current row + N = 10 preview rows at T = 50 ms, anchored to the
     start pose, world frame.
  3. *State measurement* (20 Hz, ground truth): pose (X, Y in m, ψ in rad) and body velocity of the `base_link` origin
     from PhysX; the wheel speeds (rad/s) are reconstructed from the body velocity with W (eq. 4.3), not read from the
     joints (option `--mpc_wheel_meas encoder` exists).
  4. *Controller* (20 Hz, CPU, synchronous: the simulation waits for it): z, z_ref,0..N, u_ref,0..N−1, u_prev → u (N m).
  5. *Zero-order hold*: the torque action is applied unchanged for 18 physics steps (`decimation = 18`).
  6. *Actuator* (360 Hz): `XM430Motor` clips the command to ±1.95 N m and to the torque–speed curve (above 2.8 rad/s the
     bound is 3.0 (1 − \|φ̇\|/8.06) N m; reached only above ~0.08 m/s wheel-rim speed and only for torques ≫ the ones used).
  7. *Plant* (PhysX, Δt_sim = 1/360 s, TGS solver): articulated rigid bodies (chassis, hubs, rollers), compliant
     sphere–plane contacts.
- **Signals:** controller → actuator: u ∈ ℝ⁴ in N m; plant → controller: (X, Y, ψ, Ẋ, Ẏ, ψ̇) in m, rad, m/s, rad/s;
  reference → controller: x_ref (same units) and u_ref (N m).
- **Order within one control period** (Isaac Lab `ManagerBasedRLEnv.step`): action processed → 18 × (actuator + PhysX
  step) → terminations → resets → command update → observations. The state the controller reads is the one at the
  start of the period, the reference row is the one for that same instant.
- **Parallelism:** one env per trajectory (or configuration) on the GPU; the MPCs run one after the other (or in
  `--mpc_workers` processes) on the CPU.

---

## 3. Simulation and contact parameters (for thesis Sec. 3.3)

| Parameter | Value | Where |
|---|---|---|
| Physics step | 1/360 s | `tracking_env_cfg.py:508` |
| Control period / decimation | 50 ms / 18 physics steps | `tracking_env_cfg.py:54,56` |
| Solver | PhysX TGS (Isaac Lab default `solver_type = 1`) | `IsaacLab/.../sim/simulation_cfg.py` (default, not overridden) |
| Solver iterations | 8 position, 1 velocity (articulation) | `own_mecanum.py:139` |
| Gravity | 9.81 m/s² | Isaac Lab default |
| Rollers per wheel / angle | 9 / 45° | URDF (generator `robot_config.json`) |
| Collision spheres | 6 per roller (216 total), radii 5.045, 6.097, 6.641, 6.641, 6.097, 5.045 mm at 2.55, 7.65, 12.75 mm either side of the roller centre; hub has no collider | URDF |
| Roller envelope radius R | 30.28 mm | from the sphere envelope (`params.from_urdf`) |
| Contact model | compliant (spring–damper) on the ground material; stiffness 2.5·10⁴ N/m, damping 110 N s/m | `own_mecanum.py:96,98,114` (ground), also on the robot material `own_mecanum.py:103` |
| Friction | roller 0.9 (static = dynamic) × ground 1.0, combine mode *multiply* → 0.9 | `own_mecanum.py:100,106,119`; ground `ground_material()` |
| Restitution | 0 (not set; PhysX default), combine *multiply* | `own_mecanum.py:107` |
| Contact/rest offsets | PhysX defaults (not set) | — |
| Roller joints | passive revolute, no limits, damping 1·10⁻⁵ N m s/rad, no friction | URDF `<dynamics damping="1e-05"/>`; actuator `own_mecanum.py:86` (`ImplicitActuatorCfg`, stiffness 0) |
| Wheel joints | no damping, no friction, no armature (torque-driven) | `own_mecanum.py:150-157` |
| Actuator limits | \|u\| ≤ 1.95 N m; torque–speed curve 3.0 N m stall, 8.06 rad/s no-load | `own_mecanum.py:72,74,76`, `actuators.py` |
| Max depenetration velocity | 1.0 m/s | `own_mecanum.py:137` |
| Self-collisions | off | `own_mecanum.py:139` |
| Spawn height | R − z_axle + 1 mm | `own_mecanum.py:90` |

Estimated static contact sag (nominal load N = m_s g/4 = 5.23 N on one sphere): 5.23 / 2.5·10⁴ = 0.21 mm (0.7 % of R);
with two spheres in contact it halves. This is the R_eff reduction to look for in Task 1.

Candidate dissipation sources for Task 2: (i) the contact damper (110 N s/m, the only large one), (ii) roller-joint
damping (10⁻⁵ N m s/rad), (iii) roller transitions (the contact moves between rollers and spheres), (iv) PhysX friction
solver; there is no wheel-joint damping or friction.

---

## 4. Model parameters (for thesis Sec. 4.4)

From `results/thesis/00_facts/model_parameters.csv` (URDF `robot_measured.urdf`):

| Symbol | Value | Unit | Origin |
|---|---|---|---|
| R | 0.0302801 | m | CAD (60.6 mm wheel); roller-sphere envelope |
| ρ | 0.064 | m | CAD |
| l | 0.1526 | m | CAD |
| ρ + l | 0.2166 | m | derived |
| δ | 45 | ° | CAD |
| m₀ | 1.9274 | kg | measured |
| m₁ | 0.05165 | kg | measured (hub 32.59 g + 9 × 2.118 g rollers, split from CAD) |
| m_s | 2.1340 | kg | derived (m₀ + 4m₁) |
| J₀ | 0.0208587 | kg m² | CAD (homogeneous density, at the weighed mass), about the vertical through C |
| J₁ | 1.84963·10⁻⁵ | kg m² | CAD (hub + rollers about the axle) |
| J₂ | 1.28500·10⁻⁵ | kg m² | CAD (hub + rollers about the vertical through the wheel centre) |
| J_C | 0.0265674 | kg m² | derived (eq. 4.7) |
| m_e | 2.21469 | kg | derived (eq. 4.12) |
| J_e | 0.0303531 | kg m² | derived (eq. 4.12) |
| A | 2.95525·10⁻⁴ | kg m² | derived (eq. 4.11) |
| B | 3.24508·10⁻⁵ | kg m² | derived |
| C | 2.12127·10⁻⁴ | kg m² | derived |
| A₂ | 2670.71 | 1/(kg m²) | derived |
| C₂ | −700.855 | 1/(kg m²) | derived |
| k₂ | 0.0336759 | – | derived |
| u_max | 1.95 | N m | datasheet |
| ω_max | 8.063 | rad/s | datasheet (77 rpm) |

Cross-checks: J_C from eq. 4.7 vs code 1·10⁻¹⁷; m_e, J_e exact; **eq. 4.10 (k₂, A₂, C₂) vs the code's body-frame model:
max relative difference of the wheel accelerations 3·10⁻¹⁵ over 10⁴ random states/inputs** → the code integrates
exactly the thesis model.

TDK Table 5-1 has symbols and units only (no values), so there is nothing numerical to compare; TDK Sec. 4.1 gives
2134 g total, which agrees with the code (see the mismatch list for the thesis's 2137 g).

---

## 5. Trajectory-generator limits

| Set | v_max | Acceleration limits | Wheel-speed limit |
|---|---|---|---|
| Test shapes (`gen_shape_references.py`, `mpc/reference.py`) | 0.10 m/s | cosine speed ramps of 2 s at both ends (peak tangential 0.0785 m/s²); no lateral limit (circle 0.75 m, figure-eight, squares) | checked against ω_max = 8.06 rad/s (`Reference.check_limits`) |
| Corner set (`gen_corner_references.py`) | 0.10 m/s (TDK runs `--speed`) | \|dv/dt\| ≤ 0.3 m/s² | ω_max (8.06 rad/s) when `--speed` is not given |
| Tight curves (`gen_dynamic_references.py`, `test_dynamic_slow`) | 0.10 m/s | tangential ≤ 0.3 m/s² (`--a_max 0.3`) | ≤ 0.9 ω_max |
| Training (`gen_training_trajectories.py --own`) | 0.10 m/s | lateral ≤ 0.5 m/s², tangential ≤ 0.1 m/s² | ω_max / 1.2 = 6.72 rad/s (top of the speed curriculum) |

Source of ω_max: XM430-W210-T no-load speed 77 rpm at 12 V (`mpc/motor.py:17`, `own_mecanum.py:72`). At 0.1 m/s the
reference wheel speeds of the test sets stay ≤ 5.6 rad/s (fixed heading) and ≤ 7.3 rad/s (tangent heading, tight
curves).

---

## 6. Consistency check: code vs handoff Section 3 / thesis

| Item | Code | Status |
|---|---|---|
| Wheel numbering 1 FL, 2 FR, 3 RL, 4 RR | `params.WHEELS = (front_left, front_right, rear_left, rear_right)` | ✅ |
| Roller orientation: 1 & 4 alike, 2 & 3 alike, γ₁ = γ₄ = [1, −1]/√2 | URDF: the contact roller of each wheel has exactly this axis (`facts_roller_geometry.py`, \|cos\| = 1.000000) | ✅ |
| W signs (eq. 4.3) | `params.W` = (1/R)[[1, −1, −L], [1, 1, L], [1, 1, −L], [1, −1, L]] | ✅ |
| φ̇₄ = φ̇₁ + φ̇₂ − φ̇₃, n = [1, 1, −1, −1] | `wheel_dynamics.all_wheels`, `params.NULL_TORQUE`, Wᵀn = 0 | ✅ |
| Wheel joint signs | all four joint axes +y, `WHEEL_JOINT_SIGNS = (1, 1, 1, 1)`: positive joint velocity rolls forward | ✅ (to confirm in the simulator, first step of Task 1) |
| State x = [X, Y, ψ, φ̇₁, φ̇₂, φ̇₃] | `wheel_dynamics` z, the MPC default since 2026-10-29 | ✅ |
| Body-frame dynamics eq. 4.12 / wheel form eq. 4.10 | `wheel_dynamics.f`; numerically identical to eq. 4.10 | ✅ |
| u = W(WᵀW)⁻¹ w (eq. 4.16) | `params.G_pinv` | ✅ |
| T = 50 ms, 18 physics steps, ZOH | `COMPARE_T`, `COMPARE_DECIMATION`, torque action | ✅ |
| N = 10 | `COMPARE_N` = preview steps = MPC horizon | ✅ |
| u_max = 1.95 N m | clip in the action and in the motor model; MPC box | ✅, **but** see M3 |
| Δt_sim = 1/360 s | `sim.dt` | ✅ |
| Wheel speeds for the controller from the body velocity (thesis 3.2) | default `--mpc_wheel_meas kinematic` | ✅ |

**Mismatches (none of them blocks the experiments):**

- **M1 – total mass.** Thesis Sec. 3.1 and handoff: 2137 g (body 1.93 kg). Code/URDF and TDK Sec. 4.1: body 1927.4 g,
  total **2134.0 g**. 2137 g is 1.93 + 4 × 0.05165 with the rounded body mass; the thesis should say 2134 g (body
  1927 g). All experiments use 2134 g.
- **M2 – reference point C.** Thesis: C is the centre of gravity. Code: C is the `base_link` origin (the centre of the
  four wheels, `params.py` docstring); the body CoM is 1.05 mm behind and 0.13 mm left of it, so the robot's CoG is
  0.95 mm behind C. The measured pose and the model both use the `base_link` origin; effect negligible, but the thesis
  definition is not exactly what the code does.
- **M3 – torque bound.** Thesis: \|u_i\| ≤ 1.95 N m only. The simulated motor additionally limits the torque to
  3.0 (1 − \|φ̇\|/8.06) N m (linear torque–speed curve), which is < 1.95 N m above 2.8 rad/s (≈ 0.085 m/s rim speed).
  Irrelevant for the torques used (≤ 0.01 N m feedforward), but it is part of the plant.
- **M4 – TDK final MPC weights ≠ code defaults.** `mpc_controller.py` defaults are Q_BO (LTV) and Q_BRYSON (NMPC), but the
  TDK final runs (`logs/runs/eval_final_*.sh`) pass the "Bryson-index BO" weights:
  LTV `--mpc_Q 8110.79 8110.79 104960 13.4842 13.4842 128.802 --mpc_R 400`, NMPC
  `--mpc_Q 10274.7 10274.7 1489.69 26.5071 26.5071 0.40873 --mpc_R 400`. For "the existing MPCs, unchanged" (Task 3b) I
  propose these TDK final weights.
- **M5 – reference torque scale (affects Fig. 4-3 only).** The feedforward torques are tiny: peak \|u_ref\| = 7.7 mN m
  on the rose with tangent heading, 1.3 mN m on the figure-eight, i.e. 0.07–0.4 % of u_max. Dashed lines at ±u_max would
  flatten the curves to zero, so the figure plots in mN m and states ±u_max = ±1950 mN m as off-scale text.
- **M6 – thesis Sec. 3.6 wording.** "lateral acceleration is limited to 0.5 and tangential 0.1 m s⁻² for the training
  set": correct for the training generator; the test sets use 2 s cosine ramps (shapes) or 0.3 m/s² (corners, tight
  curves), see Section 5.
- **M7 – tangent heading of the dynamic test curves** (found in the review, follow-up F1). `gen_dynamic_references.py
  --heading tangent` keeps the initial path direction as a constant body-frame offset (rose −150°, slalom +57.5°); thesis
  Sec. 3.6 defines tangent heading as travel along +ξ. Fixed by the new flag `--align_start` (decision D16).

---

## 7. Figure for thesis Fig. 4-3

`fig_reference_torques.pdf` (+ `.png`, `.json`): u_ref,1…4(t) of the **three-petal rose, 0.1 m/s, tangent heading with
travel along +ξ** (generator `gen_dynamic_references.py --speed 0.1 --a_max 0.3 --heading tangent --align_start
--shapes rose`; body-frame direction of travel |β| ≤ 0.006°; ψ̇ up to 0.90 rad/s). Duration 24.5 s.
**Peak |u_ref| = 6.08 mN m** (wheels 1–4: 4.56, 6.08, 4.55, 6.08 mN m) in the first and last second (start/stop
acceleration, 0.3 m/s²); between them |u_ref| ≤ 2.38 mN m.
Suggested caption: "Reference torques of the four wheels along the three-petal rose reference (0.1 m/s, tangent
heading). The torque bound ±u_max = ±1.95 N m lies far outside the plotted range."

*Follow-up F1 (2026-12-05):* the first version used `--heading tangent` without `--align_start`, i.e. the robot drove the
rose at a constant −150° to its body axis (peak 7.74 mN m); kept in `v1_before_followup/`. See also mismatch M7.
