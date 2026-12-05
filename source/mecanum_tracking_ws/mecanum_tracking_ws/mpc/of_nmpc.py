"""Offset-free NMPC (OF-NMPC) for the thesis (HANDOFF_offset_free_nmpc.md): the NMPC of nmpc.py plus exactly three
differences, so that a comparison of the two isolates the offset-free extension.

A separate controller: it does not subclass, modify or wrap nmpc.NonlinearMPC. It imports read-only building blocks
(robot parameters, W, G_pinv, the RK4 map and its Jacobians, the CasADi model, the DARE routine, the solver constants);
the OCP builder of NonlinearMPC is a private method that cannot be reused without wrapping the class, so it is COPIED
below (_build_ocp) with three changes only: the model name, the parameter vector p and the dynamics F(z, u + E p).

Theory (disturbance-model / observer formulation of offset-free MPC):
  * augmented model x+ = F(x, d, u), d+ = d with F(x, 0, u) = f(x, u):
        Pannocchia, Gabiccini, Artoni, "Offset-free MPC explained: novelties, subtleties, and applications",
        IFAC-PapersOnLine 48(23), 2015 (NMPC 2015), Sec. 2, eqs. 12-13; nonlinear framework: Morari & Maeder,
        Automatica 48(9), 2059-2067, 2012
  * observer for a measured state with an additive disturbance, gain K_d with B_d K_d = I: Pannocchia et al. 2015,
        Theorem 15
  * target recomputed at every decision time, finite-horizon problem with d_hat held fixed: Pannocchia et al. 2015,
        eq. 18 / Remark 11 and eq. 19
  * force-type disturbance in the translational dynamics, constant over the horizon: Kamel, Burri, Siegwart,
        IFAC-PapersOnLine 50(1), 3463-3469, 2017, Secs. 3, 4.2, 6
  * linear foundation: Pannocchia & Rawlings, AIChE J. 49(2), 2003

Specialisation for the Mecanum robot (thesis derivations):
  * d = [d_xi, d_eta, d_psi] [N, N, N m] is a generalised force in the body frame added to eq. 4.12,
        [F_xi, F_eta, tau] = W^T u + d.
    It acts only on the three velocity equations: the pose kinematics X_dot = R(psi) nu are exact for the measured body
    velocity (Steps 1-3). It enters through the input, B_d d = B E d with E = W (W^T W)^-1 (params.G_pinv): since
    W^T E = I, the model with input u + E d has exactly the force balance above, so
        z+ = F(z, u + E d),   F(z, u + E 0) = F(z, u).
  * Estimator (DisturbanceEstimator): z_bar_k = F(z_k-1, u_k-1 + E d_hat_k-1),
        d_raw_k = M (nu(z_k) - nu(z_bar_k)) / T,   d_hat_k = d_hat_k-1 + lambda d_raw_k,   d_hat_0 = 0,
    M = diag(m_e, m_e, J_e), nu(z) = J3 z[3:6]. lambda = 1 is the observer of Theorem 15 restricted to the velocity
    equations (the one-step velocity response to d is T M^-1 d up to the state dependence of the model, so
    K_d = B_d^-1 with B_d = T M^-1); lambda < 1 is the same observer with the gain lambda B_d^-1 and nominal error
    dynamics d_hat_k - d = (1 - lambda)^k (d_hat_0 - d).
  * Target: for an input-type disturbance the target problem has the closed-form solution
        u_s,j = u_ref,j - E d_hat_k,
    because F(x_ref,j, u_s,j + E d_hat_k) = F(x_ref,j, u_ref,j): (x_ref, u_s) is a trajectory of the disturbed model
    whenever (x_ref, u_ref) is one of the nominal model. u_s replaces u_ref in the cost reference (R penalises u - u_s)
    and in the initial guess (states x_ref, inputs u_s).

Everything else is the NMPC's (nmpc.py): states, inputs, RK4 model, stage cost Q, R, terminal weight P from the DARE at
the NOMINAL Jacobians at (x_ref,N-1, u_ref,N-1) (= those of F(x, u + E d_hat) at (x_ref, u_s)), warm-started with the
previous P, hard torque box on the commanded u, horizon, sampling time, heading mapping, SQP / Gauss-Newton / HPIPM /
merit line search, no cost scaling, termination (KKT tolerance, iteration cap, time budget) and the fallback.

Order within one control step: measure z_k -> update d_hat_k -> set p, yref and the initial guess -> solve -> send u_k ->
store (z_k, u_k) for the next step.
"""
import hashlib
import json
import os
import time

# read-only import first: it locates acados (ACADOS_SOURCE_DIR/python on sys.path, its libraries loaded globally)
# exactly as the NMPC does, and provides its constants
from . import nmpc as _nmpc  # noqa: I001

import casadi as ca  # noqa: E402
import numpy as np  # noqa: E402
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver  # noqa: E402

from . import motor, wheel_dynamics, wheel_dynamics_casadi  # noqa: E402
from .conventions import STATUS_FALLBACK, STATUS_NOT_CONVERGED, STATUS_SOLVED, STATUS_STOPPED  # noqa: E402
from .dare import solve_dare  # noqa: E402
from .params import RobotParams  # noqa: E402
from .weights import Q_BRYSON, R_BO  # noqa: E402

NX, NU, ND = _nmpc.NX, _nmpc.NU, 3
ACADOS_SUCCESS, USABLE = _nmpc.ACADOS_SUCCESS, _nmpc.USABLE
wrap = _nmpc.wrap
DEFAULT_CODE_DIR = os.path.expanduser('~/.cache/mecanum_ofnmpc/acados_generated')
MODEL_NAME = 'mecanum_ofnmpc'
DEFAULT_LAMBDA = 0.1


class DisturbanceEstimator:
    """d_hat_k = d_hat_k-1 + lambda M (nu(z_k) - nu(F(z_k-1, u_k-1 + E d_hat_k-1))) / T, d_hat_0 = 0 (module docstring).
    One per environment. update(z) at every control step before the solve, store(z, u) after it (u = the torque sent)."""

    def __init__(self, p: RobotParams, T, lam=DEFAULT_LAMBDA):
        if not 0.0 < lam <= 1.0:
            raise ValueError(f'lambda must be in (0, 1], got {lam}')
        self.p, self.T, self.lam = p, float(T), float(lam)
        self.M = np.diag([p.m_e, p.m_e, p.J_e])
        self.E = p.G_pinv                                   # W (W^T W)^-1, 4 x 3
        self.J3 = wheel_dynamics.J3(p)
        self.reset()

    def reset(self):
        self.d_hat = np.zeros(ND)
        self.d_raw = np.full(ND, np.nan)                    # no update at k = 0
        self.z_prev = None
        self.u_prev = None
        self.k = 0

    def update(self, z):
        """Step k: with the stored (z_k-1, u_k-1), the one-step prediction error -> d_raw_k, d_hat_k. k = 0: none."""
        z = np.asarray(z, dtype=float)
        if self.z_prev is None:
            self.d_raw = np.full(ND, np.nan)
        else:
            z_bar = wheel_dynamics.rk4_step(self.z_prev, self.u_prev + self.E @ self.d_hat, self.T, self.p)
            self.d_raw = self.M @ (self.J3 @ z[3:6] - self.J3 @ z_bar[3:6]) / self.T
            self.d_hat = self.d_hat + self.lam * self.d_raw
        self.k += 1
        return self.d_hat

    def store(self, z, u):
        self.z_prev = np.array(z, dtype=float)
        self.u_prev = np.array(u, dtype=float)


class OffsetFreeNMPC:
    """The NMPC (nmpc.NonlinearMPC) with the disturbance model, the estimator and the shifted target (module docstring).
    Same constructor arguments as NonlinearMPC plus lam (the estimator gain lambda, default 0.1, in (0, 1])."""

    def __init__(self, p: RobotParams, T=0.05, N=10, Q=Q_BRYSON, R=R_BO, u_max=motor.U_MAX,
                 max_failures=3, dare_iters=500, dare_tol=1e-9, max_iter=10, time_budget=0.04,
                 kkt_tol=1e-6, code_dir=DEFAULT_CODE_DIR, verbose=False, lam=DEFAULT_LAMBDA):
        self.p, self.T, self.N = p, T, N
        self.state = 'wheel'
        self.u_max, self.max_failures = u_max, max_failures
        self.dare_iters, self.dare_tol = dare_iters, dare_tol
        q = np.asarray(Q, dtype=float)
        self.Q, self.R = np.diag(q), np.diag(R).astype(float)
        self.Q[3:, 3:] = wheel_dynamics.velocity_weight(q[3:], p)
        self.E = p.G_pinv
        self.estimator = DisturbanceEstimator(p, T, lam)
        # lambda is not part of the OCP (only of the estimator): one compiled solver for every lambda
        settings = dict(T=T, N=N, Q=list(map(float, Q)), R=list(map(float, R)),
                        u_max=float(u_max), max_iter=int(max_iter),
                        time_budget=float(time_budget), kkt_tol=float(kkt_tol),
                        robot=[p.m_s, p.J_C, p.J1, p.R, p.rho, p.l], model=MODEL_NAME)
        tag = hashlib.sha1(json.dumps(settings, sort_keys=True).encode()).hexdigest()[:10]
        ocp = self._build_ocp(settings, os.path.join(code_dir, tag))
        self.solver = AcadosOcpSolver(ocp, generate=False, build=False, check_reuse_possible=True,
                                      verbose=verbose)
        self.P_dare = None
        self.dare_iterations = 0
        self.prev_plan = None
        self.failures = 0
        self.stopped = False

    @property
    def lam(self):
        return self.estimator.lam

    def reset(self):
        """New episode: d_hat = 0 and no previous measurement (k = 0). Nothing else of the controller has episode
        state that the NMPC would reset."""
        self.estimator.reset()

    def _build_ocp(self, s, out_dir):
        """Copy of NonlinearMPC._build_ocp (nmpc.py) with: model name MODEL_NAME, parameter p in R^3 (d_hat), dynamics
        F(z, u + E p). Everything else line for line the same."""
        p, T, N = self.p, s['T'], s['N']
        model = AcadosModel()
        model.name = MODEL_NAME                                          # changed
        z = ca.SX.sym('z', NX)
        u = ca.SX.sym('u', NU)
        d = ca.SX.sym('p', ND)                                           # added: the disturbance estimate
        model.x, model.u, model.p = z, u, d                              # changed: + p
        model.disc_dyn_expr = wheel_dynamics_casadi.rk4_step(z, u + ca.DM(self.E) @ d, T, p)   # changed: u + E p

        ocp = AcadosOcp()
        ocp.model = model
        ocp.parameter_values = np.zeros(ND)                              # added
        ocp.solver_options.N_horizon = N
        ocp.solver_options.tf = N * T
        ocp.cost.cost_type = 'LINEAR_LS'
        ocp.cost.cost_type_e = 'LINEAR_LS'
        ocp.cost.Vx = np.vstack([np.eye(NX), np.zeros((NU, NX))])
        ocp.cost.Vu = np.vstack([np.zeros((NX, NU)), np.eye(NU)])
        ocp.cost.W = 2.0 * np.block([[self.Q, np.zeros((NX, NU))], [np.zeros((NU, NX)), self.R]])
        ocp.cost.yref = np.zeros(NX + NU)
        ocp.cost.Vx_e = np.eye(NX)
        ocp.cost.W_e = 2.0 * self.Q
        ocp.cost.yref_e = np.zeros(NX)
        ocp.solver_options.cost_scaling = np.ones(N + 1)

        ocp.constraints.x0 = np.zeros(NX)
        ocp.constraints.idxbu = np.arange(NU)
        ocp.constraints.lbu = -s['u_max'] * np.ones(NU)
        ocp.constraints.ubu = s['u_max'] * np.ones(NU)

        o = ocp.solver_options
        o.integrator_type = 'DISCRETE'
        o.nlp_solver_type = 'SQP'
        o.hessian_approx = 'GAUSS_NEWTON'
        o.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
        o.hpipm_mode = 'ROBUST'
        o.qp_solver_iter_max = 200
        o.qp_tol = 1e-10
        o.globalization = 'MERIT_BACKTRACKING'
        o.nlp_solver_max_iter = s['max_iter']
        o.tol = s['kkt_tol']
        o.timeout_max_time = s['time_budget']
        o.store_iterates = True
        o.print_level = 0
        ocp.code_gen_options.code_export_directory = os.path.join(out_dir, 'c_generated_code')
        ocp.code_gen_options.json_file = 'acados_ocp.json'
        return ocp

    def step(self, x_meas, x_r, u_r, u_applied):
        """x_meas (6,), x_r (N+1 x 6) wheel-speed states, u_r (N x 4), u_applied (4,) -> (u (4,), info).
        u_applied is not used: the estimator keeps the torque this controller sent (identical in eval_tracking.py)."""
        t0 = time.perf_counter()
        z = np.array(x_meas, dtype=float)
        d_hat = self.estimator.update(z).copy()                         # (4.2)
        d_raw = self.estimator.d_raw.copy()
        if self.stopped:
            u = np.zeros(NU)
            info = dict(status=STATUS_STOPPED, qp_ms=0.0, predicted=None, x_tilde0=np.zeros(NX), iterations=0,
                        kkt=np.nan, acados_status=-1, u_first=np.full(NU, np.nan), alpha_first=np.nan, dare_iters=0)
        else:
            u, info = self._solve(z, x_r, u_r, d_hat)
        self.estimator.store(z, u)                                      # (4.5): u = the torque sent
        info.update(step_ms=(time.perf_counter() - t0) * 1e3, d_hat=d_hat, d_raw=d_raw, of_lambda=self.lam)
        return u, info

    def _solve(self, x_meas, x_r, u_r, d_hat):
        """The NMPC's solve (nmpc.NonlinearMPC.step) with p = d_hat on every stage and u_s = u_r - E d_hat in place of
        u_r in yref and in the initial guess. Called directly with d_hat = 0 by the consistency test (T1) only."""
        N, T, p, sv = self.N, self.T, self.p, self.solver
        x = np.array(x_meas, dtype=float)
        x[2] = x_r[0, 2] + wrap(x[2] - x_r[0, 2])
        sv.set(0, 'lbx', x)
        sv.set(0, 'ubx', x)
        A, B = wheel_dynamics.rk4_jacobians(x_r[N - 1], u_r[N - 1], T, p)       # nominal, as the NMPC (4.4)
        self.P_dare, self.dare_iterations = solve_dare(A, B, self.Q, self.R, self.P_dare,
                                                       self.dare_iters, self.dare_tol)
        sv.cost_set(N, 'W', 2.0 * self.P_dare)
        u_s = np.asarray(u_r, dtype=float) - np.asarray(d_hat, dtype=float) @ self.E.T   # (4.3)
        for j in range(N):
            sv.set(j, 'p', d_hat)                                        # (4.1): d_hat on every stage
            sv.set(j, 'yref', np.r_[x_r[j], u_s[j]])
            sv.set(j, 'x', x_r[j])
            sv.set(j, 'u', u_s[j])
        sv.set(N, 'p', d_hat)
        sv.set(N, 'yref', x_r[N])
        sv.set(N, 'x', x_r[N])

        status = sv.solve()
        solve_ms = 1e3 * sv.get_stats('time_tot')
        iterations = int(sv.get_stats('nlp_iter'))
        res = sv.get_stats('residuals')
        kkt = float(np.max(res)) if np.size(res) else np.nan
        if iterations >= 1:
            u_first = self._iterate_u0(1)
            alphas = np.atleast_1d(sv.get_stats('alpha'))
            alpha_first = float(alphas[1]) if alphas.size > 1 else np.nan
        else:
            u_first, alpha_first = sv.get(0, 'u'), np.nan

        if status == ACADOS_SUCCESS or status in USABLE:
            self.failures = 0
            plan = np.array([sv.get(j, 'u') for j in range(N)])
            u = plan[0]
            predicted = np.array([sv.get(j, 'x') for j in range(1, N + 1)])
            if status == ACADOS_SUCCESS:
                self.prev_plan = plan
                st = STATUS_SOLVED
            else:
                st = STATUS_NOT_CONVERGED
        else:
            self.failures += 1
            predicted = None
            if self.failures >= self.max_failures or self.prev_plan is None:
                self.stopped = self.failures >= self.max_failures
                u = np.zeros(NU)
                st = STATUS_STOPPED if self.stopped else STATUS_FALLBACK
            else:
                u = self.prev_plan[min(self.failures, N - 1)]
                st = STATUS_FALLBACK
        u = np.clip(u, -self.u_max, self.u_max)
        return u, dict(status=st, qp_ms=solve_ms, predicted=predicted, iterations=iterations, kkt=kkt,
                       acados_status=int(status), u_first=u_first, alpha_first=alpha_first,
                       x_tilde0=x - x_r[0], dare_iters=self.dare_iterations, u_s0=u_s[0])

    def _iterate_u0(self, iteration):
        return self.solver._AcadosOcpSolver__ocp_nlp_get_from_iterate(iteration, 0, 'u')
