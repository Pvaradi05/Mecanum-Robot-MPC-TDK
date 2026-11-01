"""Tests of the NMPC (mecanum_tracking_ws/mpc/nmpc.py), no Isaac Lab needed, but acados (README, "NMPC"):
python tests/test_nmpc.py  (or python -m pytest tests/)

Ported from the MPC side's tests @ 12a2e8a (mecanum_mpc_common/test/test_common.py, mecanum_nmpc/test/test_nmpc.py), on
this repository's robot (robot_measured.urdf): the NMPC solves the LTV-MPC's problem (with the NMPC's weights) with the
nonlinear model, so its first SQP iteration is the LTV-MPC's step."""

import os
import sys

import numpy as np

_ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, os.path.join(_ROOT, "source", "mecanum_tracking_ws", "mecanum_tracking_ws"))
from mpc import motor, params, tables, wheel_dynamics  # noqa: E402
from mpc.conventions import STATUS_SOLVED  # noqa: E402
from mpc.lmpc import LinearMPCv2  # noqa: E402
from mpc.reference import Reference  # noqa: E402
from mpc.weights import Q_BO, Q_BRYSON, R_BO  # noqa: E402

try:
    from mpc.nmpc import ACADOS_SUCCESS, NonlinearMPC  # first: puts $ACADOS_SOURCE_DIR/python on the path

    import casadi as ca
    from mpc import wheel_dynamics_casadi
except (ImportError, OSError) as e:  # no acados build / Python interface
    if "pytest" in sys.modules:
        import pytest

        pytest.skip(f"acados not available: {e}", allow_module_level=True)
    print(f"skipped: acados not available: {e}")
    sys.exit(0)

URDF = os.path.join(_ROOT, "assets", "robots", "own_mecanum", "robot_measured.urdf")
P = params.from_urdf(URDF)
T, N = 0.05, 10
OFFSETS = [(0.001, 0.0017), (0.01, 0.017), (0.05, 0.087), (0.1, 0.17), (0.3, 0.52)]  # 1 mm / 0.1 deg ... 30 cm / 30 deg


def _ltv(**kw):
    """The LTV-MPC of --controller mpc (wheel-speed state, DARE, the torque box only) with the NMPC's weights."""
    return LinearMPCv2(P, T, N, **{**dict(Q=Q_BRYSON, R=R_BO, terminal="dare", S=None, Q_path=None,
                                         wheel_speed_limit=False, state="wheel"), **kw})


def _horizon(shape="figure8", heading="tangent", t=12.0):
    ref = Reference(P, shape, None, 0.1, heading)
    ref.anchor((0.0, 0.0, 0.0))
    x_r, u_r = ref.horizon(t, T, N)
    return wheel_dynamics.from_world(x_r, P), u_r


def _offset(z_r0, dp, dpsi):
    return z_r0 + np.array([dp / np.sqrt(2), dp / np.sqrt(2), dpsi, 0.0, 0.0, 0.0])


def test_casadi_model_equals_numpy_model():
    z, u = ca.SX.sym("z", 6), ca.SX.sym("u", 4)
    F = wheel_dynamics_casadi.rk4_step(z, u, T, P)
    f_ca = ca.Function("f", [z, u], [wheel_dynamics_casadi.f(z, u, P)])
    F_ca = ca.Function("F", [z, u], [F, ca.jacobian(F, z), ca.jacobian(F, u)])
    rng = np.random.default_rng(3)
    for x, u in zip(rng.normal(scale=[1.0, 1.0, 3.0, 0.3, 0.3, 1.0], size=(1000, 6)),
                    rng.normal(scale=0.5, size=(1000, 4))):
        z = wheel_dynamics.from_world(x, P)
        assert np.allclose(np.array(f_ca(z, u)).ravel(), wheel_dynamics.f(z, u, P), rtol=1e-12, atol=1e-12)
        Fz, A, B = (np.array(v) for v in F_ca(z, u))
        assert np.allclose(Fz.ravel(), wheel_dynamics.rk4_step(z, u, T, P), rtol=1e-12, atol=1e-12)
        A_np, B_np = wheel_dynamics.rk4_jacobians(z, u, T, P)
        assert np.allclose(A, A_np, rtol=1e-9, atol=1e-9) and np.allclose(B, B_np, rtol=1e-9, atol=1e-9)


def test_same_problem_as_ltv():
    a, b = NonlinearMPC(P, T, N), _ltv()
    assert a.state == b.state == "wheel" and (a.T, a.N, a.u_max) == (b.T, b.N, b.u_max)
    assert np.array_equal(a.Q, b.Q) and np.array_equal(a.R, b.R)
    # the same terminal weight from the same history (DARE, warm-started)
    for t in (6.0, 6.05, 6.1, 12.0):
        z_r, u_r = _horizon("square", "tangent", t)
        a.step(z_r[0], z_r, u_r, u_r[0])
        b.step(z_r[0], z_r, u_r, u_r[0])
        assert np.array_equal(a.P_dare, b.P_dare) and a.dare_iterations == b.dare_iterations


def test_on_reference():
    nmpc = NonlinearMPC(P, T, N)
    for shape, heading in (("figure8", "tangent"), ("circle", "fixed"), ("square", "tangent")):
        z_r, u_r = _horizon(shape, heading, 6.3)
        u, info = nmpc.step(z_r[0], z_r, u_r, u_r[0])
        assert info["status"] == STATUS_SOLVED and info["iterations"] <= 2
        # u = u_r up to the residuals c_j of the step-averaged reference, which the LTV-MPC sees too
        u_l, _ = _ltv().step(z_r[0], z_r, u_r, u_r[0])
        assert np.abs(u - u_r[0]).max() < 1e-4 and np.abs(u - u_l).max() < 1e-6


def test_first_iteration_equals_ltv():
    z_r, u_r = _horizon()
    for dp, dpsi in OFFSETS:
        z = _offset(z_r[0], dp, dpsi)
        _, info = NonlinearMPC(P, T, N).step(z, z_r, u_r, u_r[0])  # both from P0 = Q
        u_l, _ = _ltv().step(z, z_r, u_r, u_r[0])
        assert info["alpha_first"] == 1.0 and np.abs(info["u_first"] - u_l).max() < 1e-6


def test_converged_solution():
    z_r, u_r = _horizon()
    for dp, dpsi in OFFSETS[:4]:
        nmpc = NonlinearMPC(P, T, N, max_iter=200, time_budget=0.0)  # without the caps
        z = _offset(z_r[0], dp, dpsi)
        _, info = nmpc.step(z, z_r, u_r, u_r[0])
        assert info["acados_status"] == ACADOS_SUCCESS and info["kkt"] <= 1e-6
        # the converged states obey the model: re-simulating the plan reproduces the prediction
        zj = z.copy()
        for j in range(N):
            zj = wheel_dynamics.rk4_step(zj, nmpc.solver.get(j, "u"), T, P)
            assert np.abs(zj - info["predicted"][j]).max() < 1e-8 * max(1.0, np.abs(zj).max())


def test_torque_box_only():
    # with Q_BO (Bryson's weights do not drive a 30 cm start onto the box): only the box limits the plan
    nmpc = NonlinearMPC(P, T, N, Q=Q_BO, max_iter=200, time_budget=0.0)
    z_r, u_r = _horizon()
    _, info = nmpc.step(_offset(z_r[0], 0.3, 0.52), z_r, u_r, -motor.U_MAX * np.ones(4))
    assert info["acados_status"] == ACADOS_SUCCESS
    plan = np.array([nmpc.solver.get(j, "u") for j in range(N)])
    assert np.abs(plan).max() <= motor.U_MAX + 1e-9 and np.isclose(np.abs(plan).max(), motor.U_MAX)
    assert np.abs(plan[0] + motor.U_MAX).max() > motor.DU_MAX  # no torque-rate limit
    assert np.abs(wheel_dynamics.wheel_speeds(info["predicted"], P)).max() > motor.OMEGA_MAX  # no wheel-speed limit


def _interp(tab, tq):
    n = len(tab)
    s = np.clip(tq / (tab[1, 0] - tab[0, 0]), 0, n - 1)
    i0 = np.minimum(np.floor(s).astype(int), n - 1)
    i1 = np.minimum(i0 + 1, n - 1)
    return tab[i0] + (s - i0)[:, None] * (tab[i1] - tab[i0])


def test_closed_loop_on_exported_table():
    # the eval script's path (table rows -> horizon_from_rows -> wheel-speed state -> NMPC); nominal plant
    tab = tables.reference_table(Reference(P, "figure8", None, 0.1, "tangent"), 0.01, 0.05)
    nmpc = NonlinearMPC(P, T, N)
    z = wheel_dynamics.from_world(tables.horizon_from_rows(_interp(tab, np.zeros(1)), 0)[0][0], P)
    u_applied, err = np.zeros(4), []
    for k in range(400):
        x_r, u_r = tables.horizon_from_rows(_interp(tab, 0.05 * (k + np.arange(11))), 10)
        u, info = nmpc.step(z, wheel_dynamics.from_world(x_r, P), u_r, u_applied)
        assert info["status"] == STATUS_SOLVED
        err.append(np.hypot(*(z[:2] - x_r[0, :2])))
        u_applied = u
        for _ in range(10):
            z = wheel_dynamics.rk4_step(z, u, 0.005, P)
    assert max(err) < 1e-4


def test_solvers_independent():
    # one solver per env (and per --mpc_trials weight set) in one process: interleaved steps of two controllers with
    # different weights give exactly what each gives alone
    horizons = [_horizon(t=t) for t in (12.0, 12.05, 12.1)]
    starts = {"a": (Q_BRYSON, (0.05, 0.087)), "b": (Q_BO, (-0.02, -0.03))}

    def steps(ctrl, offset, k):
        z_r, u_r = horizons[k]
        return ctrl.step(_offset(z_r[0], *offset), z_r, u_r, u_r[0])[0]

    alone = {}
    for key, (Q, offset) in starts.items():
        ctrl = NonlinearMPC(P, T, N, Q=Q)
        alone[key] = [steps(ctrl, offset, k) for k in range(3)]
        del ctrl
    ctrls = {key: NonlinearMPC(P, T, N, Q=Q) for key, (Q, _) in starts.items()}
    for k in range(3):
        for key, (_, offset) in starts.items():
            assert np.array_equal(steps(ctrls[key], offset, k), alone[key][k])


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
