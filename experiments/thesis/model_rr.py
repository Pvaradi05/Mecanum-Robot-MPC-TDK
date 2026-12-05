"""Model propagation for Task 3: the controllers' model (mpc/wheel_dynamics.py) batched over many start states, and a
SEPARATE variant with the rolling resistance identified in Task 2 (the controllers' model is not modified).

    f_batch(Z, U, p)              = wheel_dynamics.f row by row (Z (n, 6), U (n, 4)); cross-checked by check_batch()
    f_rr_batch(Z, U, p, law)      = f_batch(Z, U - tau_rr(phi_dot_all), p): a torque on every wheel opposing its rotation
    rk4_batch(Z, U, T, p, law)    = the RK4 map F of eq. 4.18 (wheel_dynamics.rk4_step), with or without the resistance

law: None (nominal) or a dict {"kind": "a"|"b"|"c"|"d", "c_rr": .., "b": .., "b_N": .., "N": N_i [N], "eps": rad/s}
     tau_rr,i = c_rr N R tanh(phi_dot_i / eps) + b phi_dot_i (+ b_N N phi_dot_i)      (Task 2, t2_analyze.py)
"""
from __future__ import annotations

import json

import numpy as np

from mpc import wheel_dynamics


def f_batch(Z, U, p):
    Wm, Jw, G, _ = wheel_dynamics._mats(p)
    psi = Z[:, 2]
    nu = Z[:, 3:6] @ Jw.T                               # (n, 3) body velocities
    a, b, r = nu[:, 0], nu[:, 1], nu[:, 2]
    w = U @ G.T                                          # (n, 3) F_xi, F_eta, tau
    mu = p.m_s / p.m_e
    nu_dot = np.c_[mu * r * b + w[:, 0] / p.m_e, -mu * r * a + w[:, 1] / p.m_e, w[:, 2] / p.J_e]
    c, s = np.cos(psi), np.sin(psi)
    return np.c_[c * a - s * b, s * a + c * b, r, nu_dot @ Wm.T]


def tau_rr(W4, p, law):
    """(n, 4) resistance torques for the four wheel speeds W4 (n, 4)."""
    if law is None:
        return np.zeros_like(W4)
    N = law["N"]
    out = law.get("b", 0.0) * W4 + law.get("b_N", 0.0) * N * W4
    if law.get("c_rr", 0.0):
        out = out + law["c_rr"] * N * p.R * np.tanh(W4 / law["eps"])
    return out


def f_rr_batch(Z, U, p, law):
    W4 = Z[:, 3:6] @ wheel_dynamics.all_wheels(p).T
    return f_batch(Z, U - tau_rr(W4, p, law), p)


def rk4_batch(Z, U, T, p, law=None):
    f = (lambda z: f_batch(z, U, p)) if law is None else (lambda z: f_rr_batch(z, U, p, law))
    k1 = f(Z)
    k2 = f(Z + T / 2 * k1)
    k3 = f(Z + T / 2 * k2)
    k4 = f(Z + T * k3)
    return Z + T / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def check_batch(p, n=2000, T=0.05, seed=0):
    """Max abs difference of f_batch / rk4_batch against wheel_dynamics.f / rk4_step on random inputs (rule 3)."""
    rng = np.random.default_rng(seed)
    Z = np.c_[rng.normal(size=(n, 3)), rng.uniform(-8, 8, (n, 3))]
    U = rng.uniform(-1.95, 1.95, (n, 4))
    df = np.abs(f_batch(Z, U, p) - np.array([wheel_dynamics.f(z, u, p) for z, u in zip(Z, U)])).max()
    dF = np.abs(rk4_batch(Z, U, T, p) - np.array([wheel_dynamics.rk4_step(z, u, T, p) for z, u in zip(Z, U)])).max()
    return float(df), float(dF)


def law_from_fit(path, p, kind=None):
    """The rolling-resistance law of results/thesis/02_rolling_resistance/fit_coefficients.json (recommended one by
    default), at the nominal normal load N_i = m_s g / 4."""
    with open(path) as f:
        fit = json.load(f)
    kind = kind or fit["recommended_law"]
    prm = fit["fits_forward"][kind]["params"]
    return {"kind": kind, "c_rr": prm.get("c_rr", 0.0), "b": prm.get("b_Nms_per_rad", 0.0),
            "b_N": prm.get("b_N_ms_per_rad", 0.0), "N": p.m_s * 9.81 / 4.0, "eps": fit["eps_sgn_rad_s"]}
