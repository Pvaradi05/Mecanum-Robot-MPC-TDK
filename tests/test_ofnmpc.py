"""Tests of the offset-free NMPC (mecanum_tracking_ws/mpc/of_nmpc.py), thesis handoff 2, Sec. 6; no Isaac Lab needed,
but acados (README, "NMPC"):  python tests/test_ofnmpc.py  (or python -m pytest tests/test_ofnmpc.py)

    T1  consistency with the NMPC: d_hat forced to 0 -> the same torques and the same terminal weight P on >= 100 instants
        of the Task 3b NMPC closed-loop logs; F(x, u + E 0) = F(x, u) in NumPy and in the CasADi model of the solver
    T2  estimator on the model as plant: d_hat_k - d_true = (1 - lambda)^k (d_hat_0 - d_true) up to the state dependence,
        lambda in {0.1, 0.5, 1}; lambda = 1 converges in one step
    T3  closed loop on the model as plant (rk4_step with a constant d_true): straight line along +xi at 0.1 m/s; the
        NMPC keeps a steady lag, the OF-NMPC (lambda 0.1 and 1) none
The functions t1_consistency, t2_estimator, t3_closed_loop return their numbers; experiments/thesis/t4_offline_checks.py
writes them (and the T3 figure) to results/thesis/04_ofnmpc/.
"""

import glob
import os
import sys

import numpy as np

_ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, os.path.join(_ROOT, "source", "mecanum_tracking_ws", "mecanum_tracking_ws"))
from mpc import params, tables, wheel_dynamics  # noqa: E402

try:
    from mpc.nmpc import NonlinearMPC  # first: puts $ACADOS_SOURCE_DIR/python on the path

    import casadi as ca
    from mpc import wheel_dynamics_casadi
    from mpc.of_nmpc import DisturbanceEstimator, OffsetFreeNMPC
except (ImportError, OSError) as e:  # no acados build / Python interface
    if "pytest" in sys.modules:
        import pytest

        pytest.skip(f"acados not available: {e}", allow_module_level=True)
    print(f"skipped: acados not available: {e}")
    sys.exit(0)

URDF = os.path.join(_ROOT, "assets", "robots", "own_mecanum", "robot_measured.urdf")
P = params.from_urdf(URDF)
T, N = 0.05, 10
E = P.G_pinv
Q_NMPC = (10274.7, 10274.7, 1489.69, 26.5071, 26.5071, 0.40873)   # the NMPC's TDK final weights (logs/eval/nmpc_bo_...)
R_NMPC = (400.0,) * 4
D_TRUE = np.array([-0.4, -0.8, -0.1])                                 # N, N, N m (handoff T2/T3)
LOGS = os.path.join(_ROOT, "results", "thesis", "03_model_validation", "closed_loop_logs")
LANES = (("20261205_092015", "nmpc_fixed", "refs_fixed"), ("20261205_095622_aligned", "nmpc_tangent", "refs_tangent"))


def _rows_at(tab, t0):
    """N+1 table rows at t0, t0 + T, ..., t0 + N T (linear interpolation, held at the end), as the command's preview."""
    tq = np.minimum(t0 + T * np.arange(N + 1), tab[-1, 0])
    return np.stack([np.interp(tq, tab[:, 0], tab[:, c]) for c in range(tab.shape[1])], 1)


def _instants(max_per_path=12, stride=40):
    """Instants of the Task 3b NMPC logs: (measured z, x_r (wheel states), u_r), every `stride` steps while moving,
    plus the check that the reconstructed reference point equals the logged one."""
    out, ref_err = [], 0.0
    for run, lane, refdir in LANES:
        for f in sorted(glob.glob(os.path.join(LOGS, run, lane, "*.csv"))):
            log = np.genfromtxt(f, delimiter=",", names=True)
            tab = np.loadtxt(os.path.join(LOGS, run, refdir, os.path.basename(f)), delimiter=",", skiprows=1)
            x = np.c_[log["x"], log["y"], log["yaw"], log["vx"], log["vy"], log["wz"]]
            ks = [k for k in range(0, len(log) - 1, stride)
                  if np.hypot(log["vx_ref"][k], log["vy_ref"][k]) > 1e-3][:max_per_path]
            for k in ks:
                x_r, u_r = tables.horizon_from_rows(_rows_at(tab, log["t"][k]), N)
                ref_err = max(ref_err, float(np.abs(x_r[0, :2] - [log["x_ref"][k], log["y_ref"][k]]).max()))
                out.append((wheel_dynamics.from_world(x[k], P), wheel_dynamics.from_world(x_r, P), u_r))
    return out, ref_err


def t1_consistency():
    inst, ref_err = _instants()
    nmpc = NonlinearMPC(P, T, N, Q=Q_NMPC, R=R_NMPC)
    of = OffsetFreeNMPC(P, T, N, Q=Q_NMPC, R=R_NMPC, lam=0.5)
    du, dP, it_diff, st_diff = 0.0, 0.0, 0, 0
    u_prev = np.zeros(4)
    for z, x_r, u_r in inst:
        u1, i1 = nmpc.step(z, x_r, u_r, u_prev)
        u2, i2 = of._solve(z, x_r, u_r, np.zeros(3))          # estimator bypassed: d_hat = 0 (test only)
        du = max(du, float(np.abs(u1 - u2).max()))
        dP = max(dP, float(np.abs(nmpc.P_dare - of.P_dare).max()))
        it_diff += int(i1["iterations"] != i2["iterations"])
        st_diff += int(i1["status"] != i2["status"])
        u_prev = u1
    # F(x, u + E 0) = F(x, u): NumPy and the CasADi expression of the solver's model
    rng = np.random.default_rng(1)
    Zs = np.c_[rng.normal(size=(200, 3)), rng.uniform(-8, 8, (200, 3))]
    Us = rng.uniform(-1.95, 1.95, (200, 4))
    np_diff = max(float(np.abs(wheel_dynamics.rk4_step(z, u + E @ np.zeros(3), T, P)
                               - wheel_dynamics.rk4_step(z, u, T, P)).max()) for z, u in zip(Zs, Us))
    zs, us, ps = ca.SX.sym("z", 6), ca.SX.sym("u", 4), ca.SX.sym("p", 3)
    F_nmpc = ca.Function("F", [zs, us], [wheel_dynamics_casadi.rk4_step(zs, us, T, P)])
    model = of.solver.acados_ocp.model if hasattr(of.solver, "acados_ocp") else None
    if model is not None:
        F_of = ca.Function("Fof", [model.x, model.u, model.p], [model.disc_dyn_expr])
    else:  # the expression the OCP was built with (of_nmpc._build_ocp)
        F_of = ca.Function("Fof", [zs, us, ps], [wheel_dynamics_casadi.rk4_step(zs, us + ca.DM(E) @ ps, T, P)])
    ca_diff = max(float(np.abs(np.array(F_of(z, u, np.zeros(3))) - np.array(F_nmpc(z, u))).max()) for z, u in zip(Zs, Us))
    return dict(n_instants=len(inst), max_abs_du_Nm=du, max_abs_dP=dP, P_identical=dP == 0.0,
                iteration_count_differs=it_diff, status_differs=st_diff, reference_reconstruction_max_err_m=ref_err,
                F_numpy_p0_max_abs_diff=np_diff, F_casadi_model_p0_max_abs_diff=ca_diff,
                casadi_expression_from=("solver model" if model is not None else "rebuilt expression"))


def t2_estimator(lams=(0.1, 0.5, 1.0), K=60, seed=0, rotate=True):
    """Plant: rk4_step with u + E d_true; a bounded torque sequence (sum of sines, |u| <= ~0.03 N m). rotate=False: no
    yaw torque and d_true with d_psi = 0, i.e. pure translation, where the velocity equations have no state dependence
    (the geometric law must then hold to rounding); rotate=True: the full d_true and yaw torques."""
    rng = np.random.default_rng(seed)
    tk = np.arange(K) * T
    ph = rng.uniform(0, 2 * np.pi, (4, 3))
    U = sum(0.01 * np.sin(2 * np.pi * f * tk[:, None] + ph[:, i]) for i, f in enumerate((0.3, 0.7, 1.3)))
    d_true = D_TRUE.copy()
    if not rotate:  # torques that produce no yaw moment, and no yaw disturbance
        w = U @ P.G.T
        w[:, 2] = 0.0
        U = w @ E.T
        d_true[2] = 0.0
    out = {}
    for lam in lams:
        est = DisturbanceEstimator(P, T, lam)
        z = np.zeros(6)
        err, ref, rate = [], [], []
        for k in range(K):
            d_hat = est.update(z).copy()
            err.append(d_hat - d_true)
            ref.append((1 - lam) ** max(k - 1, 0) * (np.zeros(3) - d_true) if k == 0 else
                       (1 - lam) ** k * (np.zeros(3) - d_true))
            rate.append((wheel_dynamics.J3(P) @ z[3:6])[2])
            est.store(z, U[k])
            z = wheel_dynamics.rk4_step(z, U[k] + E @ d_true, T, P)
        err, ref = np.array(err), np.array(ref)
        dev = np.abs(err - ref)
        scale = np.maximum(np.abs(d_true), 1e-12)
        out[f"lambda_{lam:g}"] = {"d_true": d_true.tolist(), "max_abs_deviation_from_geometric": float(dev.max()),
                                  "deviation_rel_to_d_true": float((dev / scale)[:, np.abs(d_true) > 0].max()),
                                  "err_after_1_update": err[1].tolist(), "err_final": err[-1].tolist(),
                                  "max_yaw_rate_rad_s": float(np.abs(rate).max()),
                                  "max_abs_deviation_while_yaw_rate_le_1": float(dev[np.abs(rate) <= 1.0].max()),
                                  "err": err, "ref": ref}
    return out


def _line_reference(k, v=0.1, ramp=2.0):
    """Straight line along +xi (= +X, psi = 0) from rest: cosine speed ramp over `ramp` s to v, then constant; returns
    x_r (N+1, 6) wheel states and u_r (N, 4) = the nominal inverse dynamics (step-averaged over T)."""
    def s_v_a(t):
        t = np.asarray(t, dtype=float)
        sr = v / 2 * (t - ramp / np.pi * np.sin(np.pi * t / ramp))
        s = np.where(t < ramp, sr, v * ramp / 2 + v * (t - ramp))
        vel = np.where(t < ramp, v / 2 * (1 - np.cos(np.pi * t / ramp)), v)
        acc = np.where(t < ramp, v / 2 * np.pi / ramp * np.sin(np.pi * t / ramp), 0.0)
        return s, vel, acc
    tq = (k + np.arange(N + 1)) * T
    s, vel, _ = s_v_a(tq)
    xw = np.c_[s, 0 * s, 0 * s, vel, 0 * s, 0 * s]
    # step-averaged force m_e * (v(t+T) - v(t)) / T along xi -> u_r = E [F, 0, 0]
    _, v1, _ = s_v_a(tq[:N] + T)
    F = P.m_e * (v1 - vel[:N]) / T
    u_r = np.c_[F, 0 * F, 0 * F] @ E.T
    return wheel_dynamics.from_world(xw, P), u_r, s, vel


def t3_closed_loop(duration=20.0, lams=(0.1, 1.0)):
    """Plant = rk4_step(z, u + E d_true); controllers: NMPC and OF-NMPC (TDK final NMPC weights). Lag = along-path
    error (reference minus robot along +X), deviation = Y, heading error."""
    K = int(round(duration / T))
    runs = {}
    ctrls = {"NMPC": NonlinearMPC(P, T, N, Q=Q_NMPC, R=R_NMPC)}
    for lam in lams:
        ctrls[f"OF-NMPC lambda={lam:g}"] = OffsetFreeNMPC(P, T, N, Q=Q_NMPC, R=R_NMPC, lam=lam)
    for name, c in ctrls.items():
        z = np.zeros(6)
        u_prev = np.zeros(4)
        rec = {k: [] for k in ("t", "lag", "dev", "psi", "d_hat", "u")}
        for k in range(K):
            x_r, u_r, s, vel = _line_reference(k)
            u, info = c.step(z, x_r, u_r, u_prev)
            xw = wheel_dynamics.to_world(z, P)
            rec["t"].append(k * T)
            rec["lag"].append(s[0] - xw[0])
            rec["dev"].append(xw[1])
            rec["psi"].append(xw[2])
            rec["d_hat"].append(info.get("d_hat", np.full(3, np.nan)))
            rec["u"].append(u)
            z = wheel_dynamics.rk4_step(z, u + E @ D_TRUE, T, P)
            u_prev = u
        rec = {k: np.array(v) for k, v in rec.items()}
        last = rec["t"] >= duration - 5.0
        rec["steady"] = {"lag_mm": float(rec["lag"][last].mean() * 1e3), "dev_mm": float(rec["dev"][last].mean() * 1e3),
                         "heading_deg": float(np.degrees(rec["psi"][last].mean())),
                         "d_hat_final": rec["d_hat"][-1].tolist()}
        runs[name] = rec
    return runs


# --- pytest entry points -------------------------------------------------------------------------------------------
def test_t1_consistency():
    r = t1_consistency()
    assert r["n_instants"] >= 100, r["n_instants"]
    assert r["P_identical"], r["max_abs_dP"]
    assert r["max_abs_du_Nm"] < 1e-9, r["max_abs_du_Nm"]
    assert r["F_numpy_p0_max_abs_diff"] == 0.0
    assert r["F_casadi_model_p0_max_abs_diff"] < 1e-12
    assert r["reference_reconstruction_max_err_m"] < 1e-6


def test_t2_estimator():
    r = t2_estimator(rotate=False)
    for k, v in r.items():
        assert v["max_abs_deviation_from_geometric"] < 1e-9, (k, v)
    r = t2_estimator(rotate=True)   # the constant yaw moment spins the open-loop robot up to ~9 rad/s
    assert np.abs(r["lambda_1"]["err_after_1_update"]).max() < 0.02 * np.abs(D_TRUE).max()
    for k, v in r.items():
        assert v["deviation_rel_to_d_true"] < 0.05, (k, v)
        assert v["max_abs_deviation_while_yaw_rate_le_1"] < 0.025 * np.abs(D_TRUE).max(), (k, v)


def test_t3_closed_loop():
    runs = t3_closed_loop()
    assert abs(runs["NMPC"]["steady"]["lag_mm"]) > 1.0
    for k, rec in runs.items():
        if k.startswith("OF"):
            assert abs(rec["steady"]["lag_mm"]) < 0.1, (k, rec["steady"])


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print(f"ok {name}")
