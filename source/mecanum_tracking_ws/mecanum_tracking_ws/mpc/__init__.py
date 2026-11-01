"""The LTV-MPC and the NMPC of the RL comparison, and everything both controllers must agree on.

Copied from the MPC side's repository, Pvaradi05/Mecanum-Robot-MPC-TDK @ fe01f88 (2026-10-21), so that the MPC runs in
the same Isaac Lab env as the policy (scripts/rsl_rl/eval_tracking.py --controller mpc / nmpc):

    params.py, dynamics.py, motor.py,          mecanum_mpc_common/*.py, unchanged
    wheel_speed.py, reference.py, conventions.py
    lmpc.py                                     mecanum_lmpc_v2/lmpc.py; imports made relative, plus the DARE terminal
                                                weight and the torque-change penalty S (both off by default)
    tables.py                                   new: references <-> the RL's CSV tables (t, X, Y, theta, vx, vy,
                                                omega, tau_1..4), and reference torques of any tabulated path

and @ 12a2e8a (2026-10-30), the NMPC the MPC side matched to the latest LTV-MPC here (everything but the optimiser):

    nmpc.py                                     mecanum_nmpc/nmpc.py (acados: SQP, Gauss-Newton, HPIPM); imports made
                                                relative, the acados and generated-code folders (its header)
    dare.py, weights.py,                        mecanum_mpc_common/*.py, unchanged (solve_dare moved here from lmpc.py,
    wheel_dynamics_casadi.py                    unchanged; the CasADi copy of wheel_dynamics.py for acados)

Pure numpy (+ quadprog for the QP): no ROS and no Isaac Lab, so the tools and tests import it without the simulator
(``sys.path`` -> this folder's parent, ``import mpc``). Only nmpc.py and wheel_dynamics_casadi.py need acados and CasADi
(README, "NMPC"); nothing else imports them. When the MPC side changes its code, copy the files again and re-run
tests/test_mpc.py and tests/test_nmpc.py.
"""
