"""The TDK comparison environment, driven at the physics rate (decision D2, results/thesis/DECISIONS.md).

Usage in a script (AppLauncher must run before any Isaac Lab import):

    parser = argparse.ArgumentParser(); ...; isaac_env.add_args(parser)
    args = parser.parse_args()
    app = isaac_env.launch(args)
    sim = isaac_env.Sim(args, n_envs, overrides={...})
    sim.set_mass_scale(env_ids, s); sim.set_friction(env_ids, mu)       # D3
    sim.settle(0.5)
    for k in ...:                       # one control period
        sim.set_torque(u)               # (n, 4) N m, MPC wheel order and signs; clipped to +-u_max by the action term
        for _ in range(sim.decimation): sim.physics_step(); s = sim.state()

The environment is MecanumTrackingTorqueEnvCfg_EVAL (task Mecanum-Tracking-Torque-Eval-v0) built by Isaac Lab's own
parse_env_cfg, i.e. the TDK plant: own_mecanum.MECANUM_CFG, ground/robot materials, sim.dt = 1/360 s, decimation 18,
solver iterations, actuator. The torque goes through the env's own WheelTorqueAction (process_action once per period,
apply_action every physics step), as in ManagerBasedEnv.step. Nothing of the asset or of the env config files is
changed; the ablation overrides (contact damping, roller damping) only edit the config object in memory.
"""
from __future__ import annotations

import argparse
import os
import tempfile

import numpy as np

TASK = "Mecanum-Tracking-Torque-Eval-v0"


def add_args(parser: argparse.ArgumentParser):
    from isaaclab.app import AppLauncher

    AppLauncher.add_app_launcher_args(parser)


def launch(args):
    from isaaclab.app import AppLauncher

    args.headless = True
    return AppLauncher(args).app


class Sim:
    def __init__(self, args, n_envs: int, overrides: dict | None = None, seed: int = 0):
        import gymnasium as gym
        import torch
        from isaaclab_tasks.utils import parse_env_cfg

        import mecanum_tracking_ws.tasks  # noqa: F401  (registers the tasks)
        from mecanum_tracking_ws.robots import own_mecanum
        from mecanum_tracking_ws.tasks.manager_based.mecanum_tracking.tracking_env_cfg import robot_module

        self.torch = torch
        cfg = parse_env_cfg(TASK, device=args.device, num_envs=n_envs)
        cfg.scene.robot.spawn.usd_dir = os.path.join(tempfile.gettempdir(), "IsaacLab", f"usd_thesis_{os.getpid()}")
        cfg.seed = seed
        cfg.events.physics_material = None      # nominal friction unless set per env (D3)
        cfg.events.base_mass = None             # nominal mass unless set per env (D3)
        cfg.events.reset_base.params["pose_range"] = {"x": (0.0, 0.0), "y": (0.0, 0.0), "yaw": (0.0, 0.0)}
        cfg.observations.policy.enable_corruption = False
        cfg.episode_length_s = 1.0e4            # never times out (the managers do not run anyway)
        self.overrides = dict(overrides or {})
        self._apply_overrides(cfg, own_mecanum)
        self.cfg = cfg
        self.rb = robot_module(cfg.robot_name)
        self.env = gym.make(TASK, cfg=cfg).unwrapped
        self.env.reset()
        self.robot = self.env.scene["robot"]
        self.device = self.env.device
        self.n = n_envs
        self.dt = float(self.env.physics_dt)
        self.decimation = int(cfg.decimation)
        self.T = self.dt * self.decimation
        self.wheel_ids, _ = self.robot.find_joints(self.rb.WHEEL_JOINT_NAMES, preserve_order=True)
        self.sign = torch.tensor(self.rb.WHEEL_JOINT_SIGNS, device=self.device)
        self.torque_term = self.env.action_manager.get_term("wheel_torque")
        self.scale = float(self.torque_term.cfg.scale)
        self.origins = self.env.scene.env_origins[:, :2].cpu().numpy().astype(float)
        self.u_max = float(self.rb.WHEEL_EFFORT_LIMIT)
        self.t = 0.0
        self.mass_scale = np.ones(n_envs)
        self.friction = np.full(n_envs, float(own_mecanum.ROLLER_FRICTION))
        body = self.robot.find_bodies(self.rb.BASE_LINK_NAME)[0][0]
        self.base_body = body
        self.base_mass0 = float(self.robot.data.default_mass[0, body])
        self._actions = torch.zeros(n_envs, 4, device=self.device)

    # --- configuration ------------------------------------------------------------------------------------------------
    def _apply_overrides(self, cfg, own_mecanum):
        """Ablation flags (D3): contact_damping_scale, roller_damping (N m s/rad)."""
        o = self.overrides
        if "contact_damping_scale" in o:
            d = own_mecanum.ROLLER_CONTACT_DAMPING * float(o["contact_damping_scale"])
            cfg.scene.terrain.physics_material = cfg.scene.terrain.physics_material.replace(compliant_contact_damping=d)
            cfg.sim.physics_material = cfg.sim.physics_material.replace(compliant_contact_damping=d)
        if "roller_damping" in o:
            act = dict(cfg.scene.robot.actuators)
            act["rollers"] = act["rollers"].replace(damping=float(o["roller_damping"]))
            cfg.scene.robot = cfg.scene.robot.replace(actuators=act)

    def set_mass_scale(self, env_ids, s: float):
        """Body (base_link) mass x s, inertia rescaled: Isaac Lab's randomize_rigid_body_mass with operation 'scale',
        as eval_tracking.py --mass_scale (TDK robustness test), on the given envs only."""
        from isaaclab.envs import mdp as env_mdp
        from isaaclab.managers import EventTermCfg, SceneEntityCfg

        ids = self.torch.as_tensor(np.atleast_1d(env_ids), dtype=self.torch.long, device="cpu")
        params = {"asset_cfg": SceneEntityCfg("robot", body_names=self.rb.BASE_LINK_NAME),
                  "mass_distribution_params": (s, s), "operation": "scale"}
        cfg = EventTermCfg(func=env_mdp.randomize_rigid_body_mass, mode="startup", params=params)
        params["asset_cfg"].resolve(self.env.scene)
        term = env_mdp.randomize_rigid_body_mass(cfg, self.env)
        term(self.env, ids, **params)
        self.mass_scale[ids.numpy()] = s

    def set_friction(self, env_ids, mu: float):
        """Static = dynamic friction mu on every robot body: Isaac Lab's randomize_rigid_body_material with one
        bucket, as eval_tracking.py --friction (TDK robustness test), on the given envs only."""
        from isaaclab.envs import mdp as env_mdp
        from isaaclab.managers import EventTermCfg, SceneEntityCfg

        ids = self.torch.as_tensor(np.atleast_1d(env_ids), dtype=self.torch.long, device="cpu")
        params = {"asset_cfg": SceneEntityCfg("robot", body_names=".*"), "static_friction_range": (mu, mu),
                  "dynamic_friction_range": (mu, mu), "restitution_range": (0.0, 0.0), "num_buckets": 1}
        params["asset_cfg"].resolve(self.env.scene)
        cfg = EventTermCfg(func=env_mdp.randomize_rigid_body_material, mode="startup", params=params)
        term = env_mdp.randomize_rigid_body_material(cfg, self.env)
        term(self.env, ids, **params)
        self.friction[ids.numpy()] = mu

    def body_masses(self):
        return self.robot.root_physx_view.get_masses()[:, self.base_body].cpu().numpy().astype(float)

    def frictions(self):
        mat = self.robot.root_physx_view.get_material_properties()
        return mat[:, :, 0].mean(1).cpu().numpy().astype(float), mat[:, :, 1].mean(1).cpu().numpy().astype(float)

    # --- stepping -----------------------------------------------------------------------------------------------------
    def set_torque(self, u):
        """u (n, 4) wheel torques [N m] in the MPC's order and signs; through the env's WheelTorqueAction (clip
        +-u_max), held until the next call (ZOH)."""
        u = self.torch.as_tensor(np.asarray(u, dtype=np.float32), device=self.device)
        self._actions[:] = u * self.sign / self.scale
        self.env.action_manager.process_action(self._actions)

    def physics_step(self):
        """One physics step, the body of ManagerBasedEnv.step's decimation loop."""
        self.env.action_manager.apply_action()
        self.env.scene.write_data_to_sim()
        self.env.sim.step(render=False)
        self.env.scene.update(dt=self.dt)
        self.t += self.dt

    def settle(self, seconds: float):
        """Zero torque for `seconds` (the robot spawns 1 mm above the ground)."""
        self.set_torque(np.zeros((self.n, 4)))
        for _ in range(int(round(seconds / self.dt))):
            self.physics_step()
        self.t = 0.0

    def state(self):
        """dict of numpy arrays (n, .): pose / world velocity of the base_link origin relative to the env origin,
        body-frame velocity nu, wheel joint velocities and applied torques (MPC order and signs), base height."""
        from mecanum_tracking_ws.tasks.manager_based.mecanum_tracking.mdp.traj_utils import yaw_from_quat_wxyz

        d = self.robot.data
        torch = self.torch
        pos = d.root_link_pos_w
        yaw = yaw_from_quat_wxyz(d.root_link_quat_w)
        vw = d.root_link_lin_vel_w
        wz = d.root_link_ang_vel_w[:, 2]
        c, s = torch.cos(yaw), torch.sin(yaw)
        nu = torch.stack([c * vw[:, 0] + s * vw[:, 1], -s * vw[:, 0] + c * vw[:, 1], wz], 1)
        out = {
            "pose": torch.stack([pos[:, 0], pos[:, 1], yaw], 1),
            "vel_w": torch.stack([vw[:, 0], vw[:, 1], wz], 1),
            "nu": nu,
            "z": pos[:, 2],
            "w": d.joint_vel[:, self.wheel_ids] * self.sign,
            "tau": d.applied_torque[:, self.wheel_ids] * self.sign,
            "u_cmd": self.torque_term.processed_actions * self.sign,
        }
        out = {k: v.double().cpu().numpy() for k, v in out.items()}
        out["pose"][:, :2] -= self.origins
        return out

    def close(self):
        self.env.close()
