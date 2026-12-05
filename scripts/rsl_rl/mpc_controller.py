"""The LTV-MPC as a controller of the Isaac Lab env, shared by eval_tracking.py and play_shapes.py, so the measurement and
the videos run exactly the same controller (docs/OSSZEHANGOLAS.md, 2.1).

One LinearMPCv2 per env (mecanum_tracking_ws/mpc/lmpc.py = Mecanum-Robot-MPC-TDK's LinearMPCv2 + DARE terminal weight),
CPU. Since 2026-10-28 the default is the plain LTV-MPC: Q, R, the DARE terminal weight and the hard torque box, without
the torque-change penalty S and the soft wheel-speed limit (logs/eval/mpc_plain_corners_table.md); the runs before used
--mpc_S 100 --mpc_wheel_limit. Since 2026-10-29 its state is z = [X, Y, psi, w1, w2, w3] (mpc/wheel_dynamics.py: the
pose and the speeds of the front-left, front-right and rear-left wheels); the runs before used --mpc_state world,
x = [X, Y, psi, X_dot, Y_dot, psi_dot]. Since 2026-10-30 its weights are those of the Bayesian optimisation (Q_BO, r =
400) and it has no torque-rate limit (mpc/lmpc.py); the runs before pin the Bryson weights (--mpc_Q 40000 40000 3283
2500 2500 100).

Its inputs come from the env: the pose of the base_link origin (ground truth, world frame); the wheel speeds from the
ground-truth base velocity through the rolling constraints (--mpc_wheel_meas kinematic, the default: the information the
policy observes, base_vel), or from the four wheel encoders projected onto the rolling constraints (encoder,
wheel_dynamics.from_encoders: unbiased, but the roller contacts make them noisy, +-3.5 mm/s at 0.1 m/s, and the MPC
tracks ~0.6 mm worse, logs/eval/mpc_wheel_state_table.md); world: the base velocity itself; x_r,0..N and u_r,0..N-1
from the command's preview rows (the same rows the policy observes; the tau columns of the files are the MPC side's
step-averaged reference torques), u_applied = its previous output.

--mpc_workers K steps the envs' controllers in K worker processes (this file run as a script: the mpc package without
Isaac Lab, one BLAS thread each) instead of one after the other; the same code, so the same torques. For many envs, e.g.
the weight tuning (tools/tune_mpc_bo.py: eval_tracking.py --mpc_trials).

The NMPC (--controller nmpc, kind "nmpc"): one NonlinearMPC per env (mecanum_tracking_ws/mpc/nmpc.py =
Mecanum-Robot-MPC-TDK @ 12a2e8a, acados). The MPC side made everything but the optimiser the LTV-MPC's above: the same
inputs and measurement, the wheel-speed state, model, cost, DARE terminal weight and torque box, so only the LTV-MPC's
default configuration exists for it (the LTV-only options are refused). Its own parts: the nonlinear problem (multiple
shooting), solved by SQP (Gauss-Newton, HPIPM) from the reference, to KKT <= --nmpc_kkt_tol, capped at --nmpc_max_iter
iterations and --nmpc_time_budget s; and, for now, the weights: Q_BRYSON (the MPC side's decision of 2026-10-30, as Q_BO
diverged in their Gazebo simulation), R = 400 I. Its log columns: NMPC_EXTRA.

Imported before the app is launched (add_mpc_args), so the Isaac Lab / package imports stay inside the functions.
"""

import argparse
import os
import pickle
import subprocess
import sys

import numpy as np

MPC_EXTRA = ["qp_ms", "status", "slack_max", "dare_iters"]
"""Controller-specific columns of the common log (tools/metrics.py)."""
NMPC_EXTRA = ["qp_ms", "status", "dare_iters", "iterations", "kkt", "acados_status", "alpha_first",
              "M1_first", "M2_first", "M3_first", "M4_first"]
"""The NMPC's (the MPC side's log columns): qp_ms the acados solve time, status 3 = an iteration / time cap reached (the
last iterate applied), iterations SQP iterations, kkt the largest KKT residual at exit, acados_status (0 converged, 2
iteration cap, 3 minimum step, 7 time budget), alpha_first the first iteration's line-search step and M*_first the
torques after it (= the LTV-MPC's step with the NMPC's weights when alpha_first = 1)."""
OFNMPC_EXTRA = NMPC_EXTRA + ["d_hat_xi", "d_hat_eta", "d_hat_psi", "d_raw_xi", "d_raw_eta", "d_raw_psi", "of_lambda"]
"""The offset-free NMPC's (--controller ofnmpc, mpc/of_nmpc.py): the NMPC's columns plus the disturbance estimate d_hat
[N, N, N m], the one-step estimate d_raw (NaN at the first step of an episode) and the estimator gain lambda."""
_LOG_KEYS = {"ltv": ("qp_ms", "status", "slack_max", "dare_iters", "step_ms"),
             "nmpc": ("qp_ms", "status", "dare_iters", "iterations", "kkt", "acados_status", "alpha_first", "u_first",
                      "step_ms")}
_LOG_KEYS["ofnmpc"] = _LOG_KEYS["nmpc"] + ("d_hat", "d_raw", "of_lambda")
"""The info fields a worker sends back, per kind."""

Q_BRYSON = (40000.0, 40000.0, 3283.0, 2500.0, 2500.0, 100.0)
"""The MPC side's weights (Bryson's rule; LinearMPCv2's default), the --mpc_Q default until 2026-10-29, and the NMPC's
(mpc/weights.py, the MPC side's decision of 2026-10-30)."""
Q_BO = (1e7, 1e7, 1e6, 17.5888, 17.5888, 15.22)
"""The --mpc_Q default since 2026-10-30, with r = 400 and no S: the best of the Bayesian optimisation in the closed loop
(tools/tune_mpc_bo.py, logs/eval/mpc_bo_table.md). ~9x smaller position error than Q_BRYSON on the test sets, but the
velocity / yaw-rate errors grow (q_v, q_omega near the bottom of the search range), 40 cm / 45 deg start errors drive
the torque into its box, and with the encoders' noise the torques get ~9x noisier (logs/eval/mpc_bo_*_table.md)."""

_PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "source", "mecanum_tracking_ws",
                    "mecanum_tracking_ws")


def add_mpc_args(parser: argparse.ArgumentParser):
    parser.add_argument("--mpc_terminal", choices=["dare", "scaled"], default="dare",
                        help="terminal weight: DARE solution (default) or the MPC side's P = 5 Q")
    parser.add_argument("--mpc_Q", type=float, nargs=6, default=None,
                        metavar=("Q_X", "Q_Y", "Q_PSI", "Q_XDOT", "Q_YDOT", "Q_PSIDOT"),
                        help="state weights (default: the LTV-MPC since 2026-10-30 the Bayesian optimisation's, Q_BO, "
                        "the Bryson weights before: 40000 40000 3283 2500 2500 100; the NMPC the Bryson weights, "
                        "Q_BRYSON); with --mpc_state wheel the velocity weights act through the rolling constraints "
                        "(wheel_dynamics.velocity_weight)")
    parser.add_argument("--mpc_R", type=float, default=None, help="torque weight r, R = r I (default 400)")
    parser.add_argument("--mpc_S", type=float, default=0.0,
                        help="torque-change penalty S = s * I (default 0: off; until 2026-10-27: 100)")
    parser.add_argument("--mpc_wheel_limit", action="store_true",
                        help="soft wheel-speed limit |w| <= 8.06 rad/s (default off; until 2026-10-27: on)")
    parser.add_argument("--mpc_Q_path", type=float, nargs=2, default=None, metavar=("Q_ALONG", "Q_CROSS"),
                        help="position weight in the path frame (along-track, cross-track) instead of X/Y (off: Q's 40000)")
    parser.add_argument("--mpc_state", choices=["wheel", "world"], default="wheel",
                        help="velocity states: three wheel speeds (default since 2026-10-29) or the world-frame base "
                        "velocity (until 2026-10-28)")
    parser.add_argument("--mpc_wheel_meas", choices=["kinematic", "encoder"], default="kinematic",
                        help="--mpc_state wheel: wheel speeds from the ground-truth base velocity through the rolling "
                        "constraints (default: the policy's information) or from the four encoders (projected onto them)")
    parser.add_argument("--mpc_workers", type=int, default=0,
                        help="worker processes stepping the controllers (default 0: all in this process)")
    parser.add_argument("--nmpc_max_iter", type=int, default=10, help="NMPC: SQP iteration cap per step (default 10)")
    parser.add_argument("--nmpc_time_budget", type=float, default=0.04,
                        help="NMPC: wall-clock cap of one solve [s] (default 0.04; 0: none)")
    parser.add_argument("--nmpc_kkt_tol", type=float, default=1e-6,
                        help="NMPC: convergence tolerance on the KKT residuals (default 1e-6)")
    parser.add_argument("--of_lambda", type=float, default=0.1,
                        help="offset-free NMPC (--controller ofnmpc) only: disturbance-estimator gain lambda in (0, 1] "
                        "(default 0.1); the other NMPC options apply to it unchanged")


def robot_state(robot) -> np.ndarray:
    """The MPC state of every env (n, 6): [X, Y, psi, X_dot, Y_dot, psi_dot] of the base_link origin, world frame."""
    import torch

    from mecanum_tracking_ws.tasks.manager_based.mecanum_tracking.mdp.traj_utils import yaw_from_quat_wxyz

    d = robot.data
    return torch.cat([d.root_link_pos_w[:, :2], yaw_from_quat_wxyz(d.root_link_quat_w)[:, None],
                      d.root_link_lin_vel_w[:, :2], d.root_link_ang_vel_w[:, 2:3]], 1).double().cpu().numpy()


def _controllers(urdf, configs, kind="ltv"):
    from mecanum_tracking_ws.mpc import params

    p = params.from_urdf(urdf)
    if kind == "nmpc":
        from mecanum_tracking_ws.mpc.nmpc import NonlinearMPC

        return p, [NonlinearMPC(p, **kw) for kw in configs]
    if kind == "ofnmpc":
        from mecanum_tracking_ws.mpc.of_nmpc import OffsetFreeNMPC

        return p, [OffsetFreeNMPC(p, **kw) for kw in configs]
    from mecanum_tracking_ws.mpc.lmpc import LinearMPCv2

    return p, [LinearMPCv2(p, **kw) for kw in configs]


def _check_nmpc_args(args, weights):
    """The NMPC exists in the LTV-MPC's default configuration only: refuse the LTV-only options."""
    ltv_only = [name for name, on in (("--mpc_state world", args.mpc_state != "wheel"),
                                      ("--mpc_terminal scaled", args.mpc_terminal != "dare"),
                                      ("--mpc_S", args.mpc_S > 0 or any((w.get("S") or 0) > 0 for w in weights or [])),
                                      ("--mpc_wheel_limit", args.mpc_wheel_limit),
                                      ("--mpc_Q_path", args.mpc_Q_path is not None)) if on]
    if ltv_only:
        raise ValueError(f"LTV-MPC options, not the NMPC's: {', '.join(ltv_only)} (the NMPC has the wheel-speed state, "
                         "the DARE terminal weight and the torque box only)")


def _step(ctrls, p, state, wheel_meas, x, preview_rows, w, u_applied):
    """One control step of the controllers ctrls (their envs' rows of x, preview_rows, w, u_applied) -> (u, infos)."""
    from mecanum_tracking_ws.mpc import wheel_dynamics
    from mecanum_tracking_ws.mpc.tables import horizon_from_rows

    if state == "wheel":
        x = wheel_dynamics.from_encoders(x, w, p) if wheel_meas == "encoder" else wheel_dynamics.from_world(x, p)
    u = np.zeros_like(u_applied)
    infos = []
    for i, ctrl in enumerate(ctrls):
        x_r, u_r = horizon_from_rows(preview_rows[i], ctrl.N)
        if state == "wheel":
            x_r = wheel_dynamics.from_world(x_r, p)
        u[i], info = ctrl.step(x[i], x_r, u_r, u_applied[i])
        info["dare_iters"] = ctrl.dare_iterations
        infos.append(info)
    return u, infos


class MPCController:
    """One LinearMPCv2 (kind "ltv") or NonlinearMPC ("nmpc") per env, fed from the env's state and the command's
    preview rows.

    weights: per env, a dict overriding --mpc_Q (Q, 6 values), --mpc_R (R) and --mpc_S (S, the LTV-MPC's only)
    (eval_tracking.py --mpc_trials)."""

    def __init__(self, n_envs, robot_cfg_module, env_cfg, step_dt, args, weights=None, kind="ltv"):
        from mecanum_tracking_ws.mpc import params

        cmd = env_cfg.commands.ref_traj
        self.N, self.T = cmd.preview_steps, cmd.preview_dt
        if abs(self.T - step_dt) > 1e-9:
            raise ValueError(f"the MPC's T = {self.T} must equal the control period {step_dt}")
        self.urdf = str(robot_cfg_module.URDF_PATH)
        self.p = params.from_urdf(self.urdf)
        self.kind = kind
        self.extra_columns = NMPC_EXTRA if kind == "nmpc" else MPC_EXTRA
        if kind == "ofnmpc":
            self.extra_columns = OFNMPC_EXTRA
        if kind in ("nmpc", "ofnmpc"):
            _check_nmpc_args(args, weights)
        self.state, self.wheel_meas = args.mpc_state, args.mpc_wheel_meas
        base = dict(Q=args.mpc_Q, R=args.mpc_R, S=args.mpc_S)
        if base["Q"] is None:
            base["Q"] = Q_BRYSON if kind in ("nmpc", "ofnmpc") else Q_BO
        self.configs = []
        for wt in weights or [{}] * n_envs:
            wt = {**base, **wt}
            kw = dict(T=self.T, N=self.N, u_max=robot_cfg_module.WHEEL_EFFORT_LIMIT,
                      omega_max=robot_cfg_module.MOTOR_NO_LOAD_SPEED, wheel_speed_limit=args.mpc_wheel_limit,
                      terminal=args.mpc_terminal, S=None if not wt["S"] or wt["S"] <= 0 else [wt["S"]] * 4,
                      Q_path=args.mpc_Q_path, state=args.mpc_state)
            if kind == "nmpc":  # the same problem (its defaults are the LTV-MPC's above); its own solver settings
                kw = dict(T=self.T, N=self.N, u_max=robot_cfg_module.WHEEL_EFFORT_LIMIT, max_iter=args.nmpc_max_iter,
                          time_budget=args.nmpc_time_budget, kkt_tol=args.nmpc_kkt_tol)
            if kind == "ofnmpc":  # the NMPC's settings exactly, plus the estimator gain
                kw = dict(T=self.T, N=self.N, u_max=robot_cfg_module.WHEEL_EFFORT_LIMIT, max_iter=args.nmpc_max_iter,
                          time_budget=args.nmpc_time_budget, kkt_tol=args.nmpc_kkt_tol, lam=args.of_lambda)
            if wt["Q"] is not None:
                kw["Q"] = tuple(wt["Q"])
            if wt["R"] is not None:
                kw["R"] = (wt["R"],) * 4
            self.configs.append(kw)
        self.u_applied = np.zeros((n_envs, 4))
        # eval_tracking.py --obs_noise: the policy's training observation noise on the MPC's inputs too (_corrupt)
        self.noise = None
        if getattr(args, "obs_noise", False):
            obs = env_cfg.observations.policy
            self.noise = (obs.ref_preview.noise.n_max, obs.base_vel.noise.n_max)
        self.rng = np.random.default_rng(getattr(args, "seed", 0))
        self.workers = []
        if args.mpc_workers > 0:
            self._start_workers(min(args.mpc_workers, n_envs))
        else:
            _, self.ctrls = _controllers(self.urdf, self.configs, kind)
        if kind == "nmpc":
            print(f"[mpc] NMPC (mpc/nmpc.py, acados SQP: Gauss-Newton, HPIPM): KKT tolerance {args.nmpc_kkt_tol:g}, at "
                  f"most {args.nmpc_max_iter} iterations and {args.nmpc_time_budget * 1e3:g} ms per step (0: no cap)")
        if kind == "ofnmpc":
            print(f"[mpc] offset-free NMPC (mpc/of_nmpc.py): the NMPC + disturbance estimator, lambda {args.of_lambda:g}; "
                  f"KKT tolerance {args.nmpc_kkt_tol:g}, at most {args.nmpc_max_iter} iterations and "
                  f"{args.nmpc_time_budget * 1e3:g} ms per step")
        c = self.configs[0]
        state = "[X, Y, psi, X_dot, Y_dot, psi_dot]" if self.state == "world" else \
            f"[X, Y, psi, w1, w2, w3], wheel speeds from {self.wheel_meas}"
        weights = f"{len(weights)} per-env weight sets" if weights else \
            f"Q {c.get('Q', 'default')}, R {c.get('R', 'default')}, S = {c.get('S')}"
        print(f"[mpc] N = {self.N}, T = {self.T} s, terminal {args.mpc_terminal}, {weights}, "
              f"Q_path {args.mpc_Q_path}, wheel-speed limit {args.mpc_wheel_limit}; state {state}; "
              f"model m_e {self.p.m_e:.4f} kg, J_e {self.p.J_e:.5f} kg m^2; workers {len(self.workers)}; "
              f"input noise {self.noise}")

    def _corrupt(self, x, rows):
        """The policy's training observation noise (CompareObservationsCfg: uniform, independent per entry and step) on
        the MPC's inputs: on every preview point, +-a on the position (robot frame), the heading (the policy sees sin /
        cos of it: +-a rad at small angles), the velocity and the yaw rate; on the measured velocity (robot frame) and
        yaw rate +-b. The reference torques stay exact (the policy gets none)."""
        a, b = self.noise
        n, m = rows.shape[:2]
        x, rows = x.copy(), rows.copy()
        c, s = np.cos(x[:, 2])[:, None], np.sin(x[:, 2])[:, None]
        d = self.rng.uniform(-a, a, (n, m, 2))
        rows[:, :, 1] += c * d[..., 0] - s * d[..., 1]
        rows[:, :, 2] += s * d[..., 0] + c * d[..., 1]
        rows[:, :, 3:7] += self.rng.uniform(-a, a, (n, m, 4))  # heading, velocity (reference frame), yaw rate
        v = self.rng.uniform(-b, b, (n, 3))
        x[:, 3] += c[:, 0] * v[:, 0] - s[:, 0] * v[:, 1]
        x[:, 4] += s[:, 0] * v[:, 0] + c[:, 0] * v[:, 1]
        x[:, 5] += v[:, 2]
        return x, rows

    def _start_workers(self, k):
        if self.kind == "nmpc":  # generate and compile each solver here, once, before the workers load it in parallel
            _controllers(self.urdf, list({repr(sorted(c.items())): c for c in self.configs}.values()), "nmpc")
        if self.kind == "ofnmpc":  # the same for the offset-free NMPC's solvers
            _controllers(self.urdf, list({repr(sorted(c.items())): c for c in self.configs}.values()), "ofnmpc")
        env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
        for ids in np.array_split(np.arange(len(self.configs)), k):
            proc = subprocess.Popen([sys.executable, os.path.abspath(__file__)], stdin=subprocess.PIPE,
                                    stdout=subprocess.PIPE, env=env)
            pickle.dump(dict(urdf=self.urdf, configs=[self.configs[i] for i in ids], state=self.state,
                             wheel_meas=self.wheel_meas, kind=self.kind), proc.stdin)
            proc.stdin.flush()
            self.workers.append((ids, proc))

    def __call__(self, x, preview_rows, w=None):
        """x: robot_state (n, 6); preview_rows: the command's preview (n, N + 1, C); w: the encoders' wheel speeds
        (n, 4), MPC order and signs (needed for --mpc_state wheel --mpc_wheel_meas encoder)."""
        if self.noise is not None:
            x, preview_rows = self._corrupt(x, preview_rows)
        if not self.workers:
            u, infos = _step(self.ctrls, self.p, self.state, self.wheel_meas, x, preview_rows, w, self.u_applied)
        else:
            for ids, proc in self.workers:
                pickle.dump((x[ids], preview_rows[ids], None if w is None else w[ids], self.u_applied[ids]), proc.stdin)
                proc.stdin.flush()
            u, infos = np.zeros_like(self.u_applied), [None] * len(self.configs)
            for ids, proc in self.workers:
                u_k, infos_k = pickle.load(proc.stdout)
                u[ids] = u_k
                for i, info in zip(ids, infos_k):
                    infos[i] = info
        self.u_applied = u.copy()
        return u, infos

    def reset(self, env_ids):
        """Offset-free NMPC only: a new episode in the given envs (d_hat = 0, no previous measurement). The other kinds
        keep no episode state here, so nothing is done for them."""
        if self.kind != "ofnmpc":
            return
        ids = [int(i) for i in np.atleast_1d(env_ids)]
        if not self.workers:
            for i in ids:
                self.ctrls[i].reset()
            return
        for wids, proc in self.workers:
            local = [k for k, i in enumerate(wids) if i in ids]
            if local:
                pickle.dump({"reset": local}, proc.stdin)
                proc.stdin.flush()

    def extra(self, infos):
        """The extra_columns (MPC_EXTRA / NMPC_EXTRA / OFNMPC_EXTRA) of every env."""
        if self.kind == "ofnmpc":
            return [[info["qp_ms"], info["status"], info["dare_iters"], info["iterations"], info["kkt"],
                     info["acados_status"], info["alpha_first"], *info["u_first"], *info["d_hat"], *info["d_raw"],
                     info["of_lambda"]] for info in infos]
        if self.kind == "nmpc":
            return [[info["qp_ms"], info["status"], info["dare_iters"], info["iterations"], info["kkt"],
                     info["acados_status"], info["alpha_first"], *info["u_first"]] for info in infos]
        return [[info["qp_ms"], info["status"], info["slack_max"], info["dare_iters"]] for info in infos]


def _worker():
    """A worker of --mpc_workers: the controllers of a block of envs; reads (x, preview_rows, w, u_applied) from stdin,
    writes (u, the infos' log fields) to the original stdout. The mpc package is imported without mecanum_tracking_ws/__init__.py
    (that one registers the Isaac Lab tasks)."""
    import types

    pkg = types.ModuleType("mecanum_tracking_ws")
    pkg.__path__ = [os.path.abspath(_PKG)]
    sys.modules["mecanum_tracking_ws"] = pkg
    inp, out = sys.stdin.buffer, os.fdopen(os.dup(1), "wb")
    os.dup2(2, 1)  # anything else written to stdout (acados prints, from Python and C) goes to stderr, not the pickles
    cfg = pickle.load(inp)
    kind = cfg.get("kind", "ltv")
    p, ctrls = _controllers(cfg["urdf"], cfg["configs"], kind)
    while True:
        try:
            msg = pickle.load(inp)
        except EOFError:
            return
        if isinstance(msg, dict):  # {"reset": local indices}: sent for the offset-free NMPC only (MPCController.reset)
            for k in msg["reset"]:
                ctrls[k].reset()
            continue
        x, preview_rows, w, u_applied = msg
        u, infos = _step(ctrls, p, cfg["state"], cfg["wheel_meas"], x, preview_rows, w, u_applied)
        pickle.dump((u, [{k: info[k] for k in _LOG_KEYS[kind]} for info in infos]), out)
        out.flush()


if __name__ == "__main__":
    _worker()
