"""Measurement instruments of Tasks 1 and 2 (decision D1): discrete PI loops updated every T = 50 ms, output torque held
for one period, clipped to +-u_max. They are instruments, not compared controllers: gains are fixed here from the
nominal model (closed-loop time constant TAU on the model) and never tuned on the plant.

* WheelSpeedPI (Task 1): per wheel, u_i = Kp e_i + Ki sum(e_i T), e_i = phi_dot_ref,i - phi_dot_i (actual joint
  velocities). Gains from the translational wheel-speed dynamics of the model, phi_ddot = (A2 + C2) u for a common-mode
  torque (= R^2 / (4 m_e) ... the reflected mass), so that the dominant discrete pole is exp(-T / TAU).
* BodyVelocityPI (Task 2): w = Kp (nu_des - nu) + Ki sum((nu_des - nu) T) per body axis, u = W (W^T W)^-1 w (eq. 4.16,
  no null-space component). Gains Kp = m_e (1 - exp(-T/TAU)) / T (translation), J_e (...) / T (rotation).

Anti-windup: conditional integration (the integral is frozen on an axis / wheel whose output saturates and whose error
pushes further into the limit).
"""
from __future__ import annotations

import numpy as np

from mpc import params as mpc_params
from mpc import wheel_dynamics

TAU = 0.25
"""Closed-loop time constant of the instruments on the nominal model [s]."""
KI_OVER_KP = 2.0
"""Integral corner [1/s] (Ki = 2 Kp): integral action settles in ~2-3 s, well inside the transient that is discarded."""


def wheel_pi_gains(p: mpc_params.RobotParams, T: float, tau: float = TAU):
    """(Kp [N m s/rad], Ki [N m/rad]) of the per-wheel loop: common-mode wheel acceleration per torque b = A2 + C2."""
    Bw = wheel_dynamics._mats(p)[3]
    b = float(Bw[0].sum())        # = A2 - h + h + C2 = A2 + C2: all four wheels the same torque (forward motion)
    kp = (1.0 - np.exp(-T / tau)) / (T * b)
    return kp, KI_OVER_KP * kp


def body_pi_gains(p: mpc_params.RobotParams, T: float, tau: float = TAU):
    """(Kp (3,), Ki (3,)) of the body-velocity loop, units N s/m, N s/m, N m s/rad and N/m, N/m, N m/rad."""
    a = (1.0 - np.exp(-T / tau)) / T
    kp = a * np.array([p.m_e, p.m_e, p.J_e])
    return kp, KI_OVER_KP * kp


def closed_loop_poles_wheel(p, T, kp, ki):
    """Discrete closed-loop eigenvalues of the per-wheel PI on the translational model (k2 terms vanish): state
    [phi_dot_1..3, I_1..4], phi_dot_4 = phi_dot_1 + phi_dot_2 - phi_dot_3. Returns the eigenvalues; the null-space mode
    n (no effect on the model) appears as eigenvalue 1 (integrator)."""
    Bw = wheel_dynamics._mats(p)[3]                   # (3, 4)
    E = wheel_dynamics.all_wheels(p)                   # (4, 3)
    # u = -kp E w + ki I (+ reference terms);  w+ = w + T Bw u;  I+ = I - T E w
    A = np.zeros((7, 7))
    A[:3, :3] = np.eye(3) - T * kp * Bw @ E
    A[:3, 3:] = T * ki * Bw
    A[3:, :3] = -T * E
    A[3:, 3:] = np.eye(4)
    return np.linalg.eigvals(A)


def closed_loop_poles_body(p, T, kp, ki):
    """Per axis: nu+ = nu + T M^-1 (kp e + ki I), I+ = I + T e -> eigenvalues of the 2x2 loop for each axis."""
    M = np.array([p.m_e, p.m_e, p.J_e])
    out = []
    for m, kpi, kii in zip(M, kp, ki):
        A = np.array([[1.0 - T * kpi / m, T * kii / m], [-T, 1.0]])
        out.append(np.linalg.eigvals(A))
    return np.array(out)


class WheelSpeedPI:
    def __init__(self, p, T, n_envs, u_max, kp=None, ki=None):
        self.p, self.T, self.u_max = p, T, u_max
        g = wheel_pi_gains(p, T)
        self.kp = g[0] if kp is None else kp
        self.ki = g[1] if ki is None else ki
        self.I = np.zeros((n_envs, 4))

    def __call__(self, w_ref, w):
        e = w_ref - w
        I_new = self.I + e * self.T
        u_raw = self.kp * e + self.ki * I_new
        u = np.clip(u_raw, -self.u_max, self.u_max)
        winding = (u != u_raw) & (np.sign(e) == np.sign(u_raw))
        self.I = np.where(winding, self.I, I_new)
        return u


class BodyVelocityPI:
    def __init__(self, p, T, n_envs, u_max, kp=None, ki=None):
        self.p, self.T, self.u_max = p, T, u_max
        g = body_pi_gains(p, T)
        self.kp = g[0] if kp is None else np.asarray(kp)
        self.ki = g[1] if ki is None else np.asarray(ki)
        self.I = np.zeros((n_envs, 3))
        self.Gp = p.G_pinv                                  # (4, 3) = W (W^T W)^-1

    def __call__(self, nu_des, nu):
        e = nu_des - nu
        I_new = self.I + e * self.T
        w_raw = self.kp * e + self.ki * I_new
        u_raw = w_raw @ self.Gp.T
        scale = np.maximum(1.0, np.abs(u_raw).max(1, keepdims=True) / self.u_max)   # keep the direction of w
        u = u_raw / scale
        sat = scale[:, 0] > 1.0
        winding = sat[:, None] & (np.sign(e) == np.sign(w_raw))
        self.I = np.where(winding, self.I, I_new)
        return u
