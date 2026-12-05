"""Mecanum trajectory tracking (RL, to be compared with an LTV-MPC). See docs/MAGYARAZAT.md of the project."""

import gymnasium as gym

from . import agents

_TASKS = {
    # policy outputs a base twist (vx, vy, wz) -> mecanum IK -> wheel setpoints
    "Mecanum-Tracking-v0": ("MecanumTrackingEnvCfg", "PPORunnerTrackingCfg"),
    "Mecanum-Tracking-Play-v0": ("MecanumTrackingEnvCfg_PLAY", "PPORunnerTrackingCfg"),
    "Mecanum-Tracking-Eval-v0": ("MecanumTrackingEnvCfg_EVAL", "PPORunnerTrackingCfg"),
    # ablation A4: policy outputs the four wheel speed setpoints
    "Mecanum-Tracking-Wheel-v0": ("MecanumTrackingWheelEnvCfg", "PPORunnerTrackingWheelCfg"),
    # THE comparison with the LTV-MPC (docs/OSSZEHANGOLAS.md): own robot (weighed masses, XM430), 4 wheel torques,
    # 20 Hz, N = 10, heading tracking, the MPC side's references; eval_tracking.py --controller mpc runs the MPC in it
    "Mecanum-Tracking-Torque-v0": ("MecanumTrackingTorqueEnvCfg", "PPORunnerTrackingTorqueCfg"),
    "Mecanum-Tracking-Torque-Play-v0": ("MecanumTrackingTorqueEnvCfg_PLAY", "PPORunnerTrackingTorqueCfg"),
    "Mecanum-Tracking-Torque-Eval-v0": ("MecanumTrackingTorqueEnvCfg_EVAL", "PPORunnerTrackingTorqueCfg"),
    # + a 7 mm position kernel (torque_precise_seed0, 2026-10-30); evaluate with -Torque-Eval-v0
    "Mecanum-Tracking-Torque-Precise-v0": ("MecanumTrackingTorquePreciseEnvCfg", "PPORunnerTrackingTorqueCfg"),
    # + a 1.7 mm position kernel too (torque_precise2_seed0, 2026-10-30)
    "Mecanum-Tracking-Torque-Precise2-v0": ("MecanumTrackingTorquePrecise2EnvCfg", "PPORunnerTrackingTorqueCfg"),
    # -Precise-v0 from heading errors up to 180 deg, + a cosine heading term (torque_turn_seed0, 2026-10-30)
    "Mecanum-Tracking-Torque-Turn-v0": ("MecanumTrackingTorqueTurnEnvCfg", "PPORunnerTrackingTorqueCfg"),
    # -Turn-v0 with the NMPC's local weight ratios: bounded kernels for heading, yaw rate and torque
    # (torque_matched_seed0, 2026-11-17); evaluate with -Torque-Eval-v0
    "Mecanum-Tracking-Torque-Matched-v0": ("MecanumTrackingTorqueMatchedEnvCfg", "PPORunnerTrackingTorqueCfg"),
    # the ID torque_offset_seed0 was trained under: the comparison task until 2026-10-27, with the torque-rate and
    # wheel-speed penalties and the last-torque observation (model_311.pt, model_600.pt: evaluate with -Offset-Eval-v0)
    "Mecanum-Tracking-Torque-Offset-v0": ("MecanumTrackingTorqueOffsetEnvCfg", "PPORunnerTrackingTorqueCfg"),
    "Mecanum-Tracking-Torque-Offset-Play-v0": ("MecanumTrackingTorqueOffsetEnvCfg_PLAY", "PPORunnerTrackingTorqueCfg"),
    "Mecanum-Tracking-Torque-Offset-Eval-v0": ("MecanumTrackingTorqueOffsetEnvCfg_EVAL", "PPORunnerTrackingTorqueCfg"),
    # its action-space ablation: twist + IK -> wheel speed setpoints (velocity loop), otherwise the same task
    "Mecanum-Tracking-Own-v0": ("MecanumTrackingOwnEnvCfg", "PPORunnerTrackingOwnCfg"),
    "Mecanum-Tracking-Own-Play-v0": ("MecanumTrackingOwnEnvCfg_PLAY", "PPORunnerTrackingOwnCfg"),
    "Mecanum-Tracking-Own-Eval-v0": ("MecanumTrackingOwnEnvCfg_EVAL", "PPORunnerTrackingOwnCfg"),
    # for the real robot (2026-11-25): -Turn-v0 with a twist (<= 0.18 m/s) -> IK -> the XM430s' own velocity PI, the
    # 139 g battery, no 7 mm kernel, torque and action-rate penalties
    "Mecanum-Tracking-TwistPI-v0": ("MecanumTrackingTwistPIEnvCfg", "PPORunnerTrackingTwistPICfg"),
    "Mecanum-Tracking-TwistPI-Play-v0": ("MecanumTrackingTwistPIEnvCfg_PLAY", "PPORunnerTrackingTwistPICfg"),
    "Mecanum-Tracking-TwistPI-Eval-v0": ("MecanumTrackingTwistPIEnvCfg_EVAL", "PPORunnerTrackingTwistPICfg"),
    # for the real robot, torque version (2026-12-03): -Turn-v0 without the 7 mm kernel, + torque-rate penalty and
    # the last torque observed, the 139 g battery
    "Mecanum-Tracking-TorqueReal-v0": ("MecanumTrackingTorqueRealEnvCfg", "PPORunnerTrackingTorqueRealCfg"),
    "Mecanum-Tracking-TorqueReal-Play-v0": ("MecanumTrackingTorqueRealEnvCfg_PLAY", "PPORunnerTrackingTorqueRealCfg"),
    "Mecanum-Tracking-TorqueReal-Eval-v0": ("MecanumTrackingTorqueRealEnvCfg_EVAL", "PPORunnerTrackingTorqueRealCfg"),
    # + the four steel weights on the chassis edges, 4.886 kg, and a CoM randomization (2026-12-03)
    "Mecanum-Tracking-TorqueRealLoaded-v0": ("MecanumTrackingTorqueRealLoadedEnvCfg", "PPORunnerTrackingTorqueRealLoadedCfg"),
    "Mecanum-Tracking-TorqueRealLoaded-Play-v0": (
        "MecanumTrackingTorqueRealLoadedEnvCfg_PLAY", "PPORunnerTrackingTorqueRealLoadedCfg"),
    "Mecanum-Tracking-TorqueRealLoaded-Eval-v0": (
        "MecanumTrackingTorqueRealLoadedEnvCfg_EVAL", "PPORunnerTrackingTorqueRealLoadedCfg"),
}

for task_id, (env_cfg, runner_cfg) in _TASKS.items():
    gym.register(
        id=task_id,
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{__name__}.tracking_env_cfg:{env_cfg}",
            "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:{runner_cfg}",
        },
    )
