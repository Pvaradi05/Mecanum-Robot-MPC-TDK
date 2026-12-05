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

(added below as they are taken)
