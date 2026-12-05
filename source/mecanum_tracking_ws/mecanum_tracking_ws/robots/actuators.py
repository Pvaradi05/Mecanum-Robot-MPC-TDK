"""Wheel motor model of the comparison plant: the XM430-W210-T driven in torque (current) mode.

Isaac Lab's :class:`~isaaclab.actuators.DCMotor` clips the command into the four-quadrant band of the linear
torque-speed curve, [tau_s (-1 - w/w0), tau_s (1 - w/w0)] and |tau| <= effort_limit. Above the no-load speed w0 that
band lies entirely on the braking side, so the motor applies up to -effort_limit whatever the command; and wherever
the curve is active it acts as an explicit damper of slope tau_s / w0 = 0.37 Nm s/rad. With our wheel inertia
(J1 = 1.85e-5 kg m^2, no armature) and 1/360 s physics steps that is ~56x the explicit stability limit
(d dt / J < 2): a wheel that once passes w0 (e.g. in the air at the reset, 2026-10-23: torques ~0.08 Nm) ends in a
+-160 rad/s bang-bang between +-1.95 Nm.

:class:`XM430Motor` keeps the curve only as a LIMIT of the commanded torque: tau = clip(command, lo, hi) with
hi = clip(tau_s (1 - w/w0), 0, effort_limit) and lo = clip(tau_s (-1 - w/w0), -effort_limit, 0). Inside the working
range (|w| < w0, torque toward the motion below the curve) it is the same as DCMotor; it never reverses the command
(no regenerative braking beyond the command), so its output is always between 0 and the command and cannot run away.
"""

from __future__ import annotations

import torch

from isaaclab.actuators import DCMotor, DCMotorCfg
from isaaclab.utils import configclass


class XM430Motor(DCMotor):
    """DC motor whose torque-speed curve limits, but never reverses, the commanded torque (see the module)."""

    def _clip_effort(self, effort: torch.Tensor) -> torch.Tensor:
        w = self._joint_vel / self.velocity_limit
        max_effort = torch.clip(self._saturation_effort * (1.0 - w), min=0.0)
        min_effort = torch.clip(self._saturation_effort * (-1.0 - w), max=0.0)
        max_effort = torch.minimum(max_effort, self.effort_limit)
        min_effort = torch.maximum(min_effort, -self.effort_limit)
        return torch.clip(effort, min=min_effort, max=max_effort)


@configclass
class XM430MotorCfg(DCMotorCfg):
    """Configuration of :class:`XM430Motor` (same fields as DCMotorCfg)."""

    class_type: type = XM430Motor


class XM430VelocityPI(XM430Motor):
    """The XM430 in velocity mode: its internal PI loop turns the wheel-speed setpoint into a torque,
    tau = Kp e + Ki int(e dt) (+ the effort target as feedforward), e = w_set - w, limited by the XM430 curve as
    :class:`XM430Motor`. Kp is ``damping`` [Nm s/rad], Ki ``velocity_i_gain`` [Nm/rad].

    Runs at every physics step (the articulation calls :meth:`compute` once per ``sim.dt``, which must be ``cfg.dt``).
    Anti-windup by conditional integration: where the motor limit cuts the torque and the error pushes further into
    the limit, the integral is held.

    It also keeps the mean of the squared applied torques over a window that :meth:`restart_effort_window` opens: the
    twist action restarts it at every policy step, so the torque penalty sees the whole 50 ms (the PI torque peaks
    right after a setpoint change), not only the last physics step as ``applied_torque``.
    """

    cfg: XM430VelocityPICfg

    def __init__(self, cfg: XM430VelocityPICfg, *args, **kwargs):
        super().__init__(cfg, *args, **kwargs)
        self._integral = torch.zeros_like(self.computed_effort)
        self._effort_sq_sum = torch.zeros_like(self.computed_effort)
        self._effort_steps = 0

    def reset(self, env_ids):
        super().reset(env_ids)
        self._integral[env_ids] = 0.0

    def compute(self, control_action, joint_pos: torch.Tensor, joint_vel: torch.Tensor):
        self._joint_vel[:] = joint_vel
        err = control_action.joint_velocities - joint_vel
        integral = self._integral + err * self.cfg.dt
        self.computed_effort = self.damping * err + self.cfg.velocity_i_gain * integral + control_action.joint_efforts
        self.applied_effort = self._clip_effort(self.computed_effort)
        winding = (self.applied_effort != self.computed_effort) & (torch.sign(err) == torch.sign(self.computed_effort))
        self._integral = torch.where(winding, self._integral, integral)
        self._effort_sq_sum += self.applied_effort**2
        self._effort_steps += 1
        control_action.joint_efforts = self.applied_effort
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action

    def restart_effort_window(self) -> None:
        self._effort_sq_sum.zero_()
        self._effort_steps = 0

    @property
    def mean_sq_effort(self) -> torch.Tensor:
        """(num_envs, num_joints): mean squared applied torque since :meth:`restart_effort_window` [Nm^2]."""
        return self._effort_sq_sum / max(self._effort_steps, 1)


@configclass
class XM430VelocityPICfg(XM430MotorCfg):
    """Configuration of :class:`XM430VelocityPI`: ``damping`` is the P gain [Nm s/rad], ``stiffness`` must be 0."""

    class_type: type = XM430VelocityPI
    velocity_i_gain: float = 0.0
    """I gain [Nm/rad]."""
    dt: float = 1.0 / 360.0
    """Integration step [s] = the physics step of the task (set it from ``sim.dt``)."""
