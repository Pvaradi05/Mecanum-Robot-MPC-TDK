# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Mecanum inverse kinematics action terms: :class:`MecanumBaseVelocityAction` copied unchanged from mecanum_ws
(mecanum_velocity/mdp/actions.py), and :class:`MecanumTwistAction`, its variant with direction-keeping speed limits
(Mecanum-Tracking-TwistPI-*)."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import MISSING
from typing import TYPE_CHECKING

import torch

from isaaclab.assets.articulation import Articulation
from isaaclab.managers.action_manager import ActionTerm, ActionTermCfg
from isaaclab.utils import configclass

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv


class MecanumBaseVelocityAction(ActionTerm):
    r"""Maps a base twist action :math:`(v_x, v_y, \omega_z)` to the four mecanum wheel velocity targets.

    Uses the standard inverse kinematics of an "X"-configuration mecanum platform:

    .. math::

        \omega_{fl} = (v_x - v_y - (l_x + l_y)\,\omega_z) / r \\
        \omega_{fr} = (v_x + v_y + (l_x + l_y)\,\omega_z) / r \\
        \omega_{rl} = (v_x + v_y - (l_x + l_y)\,\omega_z) / r \\
        \omega_{rr} = (v_x - v_y + (l_x + l_y)\,\omega_z) / r

    The raw action is scaled by :attr:`MecanumBaseVelocityActionCfg.scale` (max. base velocities).
    """

    cfg: MecanumBaseVelocityActionCfg
    _asset: Articulation

    def __init__(self, cfg: MecanumBaseVelocityActionCfg, env: ManagerBasedEnv):
        super().__init__(cfg, env)

        self._joint_ids, self._joint_names = self._asset.find_joints(self.cfg.wheel_joint_names, preserve_order=True)
        if len(self._joint_ids) != 4:
            raise ValueError(
                f"Expected 4 wheel joints (FL, FR, RL, RR), got {len(self._joint_ids)}: {self._joint_names}"
            )

        self._raw_actions = torch.zeros(self.num_envs, self.action_dim, device=self.device)
        self._processed_actions = torch.zeros_like(self._raw_actions)
        self._scale = torch.tensor(self.cfg.scale, device=self.device).unsqueeze(0)

        # inverse kinematics matrix (4 x 3), including per-wheel signs and radius
        k = self.cfg.wheel_base_half_length + self.cfg.track_half_width
        ik = torch.tensor(
            [[1.0, -1.0, -k], [1.0, 1.0, k], [1.0, 1.0, -k], [1.0, -1.0, k]], device=self.device
        ) / self.cfg.wheel_radius
        signs = torch.tensor(self.cfg.wheel_joint_signs, device=self.device).unsqueeze(1)
        self._ik_matrix = signs * ik

    """
    Properties.
    """

    @property
    def action_dim(self) -> int:
        return 3

    @property
    def raw_actions(self) -> torch.Tensor:
        return self._raw_actions

    @property
    def processed_actions(self) -> torch.Tensor:
        return self._processed_actions

    """
    Operations.
    """

    def process_actions(self, actions: torch.Tensor):
        self._raw_actions[:] = actions
        self._processed_actions = torch.clamp(actions, -1.0, 1.0) * self._scale

    def apply_actions(self):
        wheel_vel = self._processed_actions @ self._ik_matrix.T
        wheel_vel = torch.clamp(wheel_vel, -self.cfg.max_wheel_speed, self.cfg.max_wheel_speed)
        self._asset.set_joint_velocity_target(wheel_vel, joint_ids=self._joint_ids)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        self._raw_actions[env_ids] = 0.0


@configclass
class MecanumBaseVelocityActionCfg(ActionTermCfg):
    """Configuration for :class:`MecanumBaseVelocityAction`."""

    class_type: type[ActionTerm] = MecanumBaseVelocityAction

    wheel_joint_names: list[str] = MISSING
    """Wheel joint names in the order front-left, front-right, rear-left, rear-right."""
    wheel_joint_signs: tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)
    """Per-wheel sign so that a positive joint velocity drives the robot forward."""
    wheel_radius: float = MISSING
    """Wheel radius [m]."""
    wheel_base_half_length: float = MISSING
    """Half distance between front and rear axles (lx) [m]."""
    track_half_width: float = MISSING
    """Half distance between left and right wheels (ly) [m]."""
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0)
    """Max. base velocities (vx [m/s], vy [m/s], wz [rad/s]) corresponding to an action of 1."""
    max_wheel_speed: float = float("inf")
    """Wheel velocity targets are clipped to this value [rad/s]."""


class MecanumTwistAction(MecanumBaseVelocityAction):
    """:class:`MecanumBaseVelocityAction` with speed limits that keep the direction of the commanded motion:

    * the planar speed ||(v_x, v_y)|| is clipped to ``max_lin_speed`` (the box of ``scale`` would allow sqrt(2) times
      more diagonally);
    * if a wheel target exceeds ``max_wheel_speed``, all four are scaled down by the same factor (the twist keeps its
      direction, only slows down), instead of clipping that wheel alone, which would turn the motion.

    At every policy step it restarts the torque window of the wheel actuators (:class:`XM430VelocityPI`), so that
    the torque penalty averages over that step. A reset sets the wheel targets of the env to 0 (the robot starts at
    rest).
    """

    cfg: MecanumTwistActionCfg

    def process_actions(self, actions: torch.Tensor):
        super().process_actions(actions)
        v = self._processed_actions[:, :2]
        speed = torch.linalg.norm(v, dim=1, keepdim=True)
        self._processed_actions[:, :2] = v * torch.clamp(self.cfg.max_lin_speed / speed.clamp(min=1e-9), max=1.0)
        for actuator in self._asset.actuators.values():
            if hasattr(actuator, "restart_effort_window"):
                actuator.restart_effort_window()

    def apply_actions(self):
        wheel_vel = self._processed_actions @ self._ik_matrix.T
        peak = torch.amax(torch.abs(wheel_vel), dim=1, keepdim=True)
        wheel_vel = wheel_vel * torch.clamp(self.cfg.max_wheel_speed / peak.clamp(min=1e-9), max=1.0)
        self._asset.set_joint_velocity_target(wheel_vel, joint_ids=self._joint_ids)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        super().reset(env_ids)
        n = self.num_envs if env_ids is None else len(env_ids)
        self._processed_actions[slice(None) if env_ids is None else env_ids] = 0.0
        zeros = torch.zeros(n, len(self._joint_ids), device=self.device)
        self._asset.set_joint_velocity_target(zeros, joint_ids=self._joint_ids, env_ids=env_ids)


@configclass
class MecanumTwistActionCfg(MecanumBaseVelocityActionCfg):
    """Configuration for :class:`MecanumTwistAction`."""

    class_type: type[ActionTerm] = MecanumTwistAction

    max_lin_speed: float = float("inf")
    """Limit of the planar speed ||(v_x, v_y)|| [m/s]."""
