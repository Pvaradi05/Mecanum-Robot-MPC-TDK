"""Handoff 4: shared definitions of the final-evaluation analysis (Steps 2-7). Every metric is defined here or in the TDK
report code it imports unchanged (scripts/tools/metrics.py, report_accuracy.py, report_recovery.py,
report_robustness.py), so that METRICS.md can name one function per quantity.

Folders (logs/runs/eval_thesis_ofnmpc.sh): logs/eval/thesis_{recovery,accuracy,robustness}/ hold the TDK lanes (links)
and the new OF-NMPC and seed lanes.
"""
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402

sys.path.insert(0, os.path.join(common.ROOT, "scripts", "tools"))
import metrics  # noqa: E402
import report_accuracy as ra  # noqa: E402
import report_recovery as rr  # noqa: E402
import report_robustness as rrob  # noqa: E402

EV = os.path.join(common.ROOT, "logs", "eval")
REC, ACC, ROB = (os.path.join(EV, f"thesis_{k}") for k in ("recovery", "accuracy", "robustness"))
OUT = os.path.join(common.RESULTS, "06_evaluation")
CTLS = (("ltv", "LTV-MPC"), ("nmpc", "NMPC"), ("ofnmpc", "OF-NMPC"), ("rl", "RL"),
        ("ltv_nmpcw", "LTV-MPC (NMPC weights)"))
MAIN = ("ltv", "nmpc", "ofnmpc", "rl")
LABEL = dict(CTLS)
COLOR = {"ltv": "#eb6834", "nmpc": "#1baf7a", "ofnmpc": "#7a4fd1", "rl": "#2a78d6", "ltv_nmpcw": "#eb6834"}
LS = {"ltv": "-", "nmpc": "-", "ofnmpc": "-", "rl": "-", "ltv_nmpcw": "--"}
DISTANCES, ANGLES = (30, 100), (45, 90, 135, 170)
SPEEDS = ra.SPEEDS                                   # (("050", 0.05), ("100", 0.10), ("120", 0.12))
TYPES = ra.TYPES                                     # sima / sarkos / szűk
TYPE_EN = {"sima": "smooth", "sarkos": "sharp corners", "szűk": "tight"}
REC_PATHS = ("circle", "figure8", "rose", "slalom", "square_large", "square_small")
REC_TO_ACC = {"circle": "shapes_circle", "figure8": "shapes_figure8", "rose": "dynamic_rose",
              "slalom": "dynamic_slalom", "square_large": "shapes_sharp_square", "square_small": "corners_sharp_square"}
"""The six recovery references are byte-identical to these 0.10 m/s accuracy references (checked in Step 0)."""
CORNER_S = 1.0
LIMIT_TOL = 1e-3            # [N m]: a wheel is curve-limited when |tau_i| < |u_i| - 1 mN m (handoff 4, Step 2)
DT = 0.05


def load(path):
    return metrics.load_log(path)


def U(lg):
    return np.stack([lg[f"u_{j}"] for j in range(4)], 1)


def TAU(lg):
    return np.stack([lg[f"tau_{j}"] for j in range(4)], 1)


def Wm(lg):
    return np.stack([lg[f"w_{j}"] for j in range(4)], 1)


def curve_limited(lg):
    """(n, 4) bool: the plant applied less torque than commanded, |tau_i| < |u_i| - LIMIT_TOL (the XM430 torque-speed
    curve of the actuator model; u is the commanded torque after the action clip, tau the applied one)."""
    return np.abs(TAU(lg)) < np.abs(U(lg)) - LIMIT_TOL


def effort(lg, m=None):
    """Control effort over the samples m (default metrics.window): RMS of the commanded torque over wheels and steps,
    RMS of its change between consecutive control steps (over wheels and step pairs inside m), peak |u|, and the share
    of steps with at least one curve-limited wheel [N m, N m, N m, -]."""
    m = metrics.window(lg) if m is None else m
    u = U(lg)
    idx = np.where(m)[0]
    pairs = idx[1:][np.diff(idx) == 1]               # consecutive rows both inside m
    du = u[pairs] - u[pairs - 1]
    return dict(u_rms=float(np.sqrt(np.mean(u[m] ** 2))), du_rms=float(np.sqrt(np.mean(du ** 2))) if len(du) else np.nan,
                u_peak=float(np.abs(u[m]).max()), limited_frac=float(curve_limited(lg)[m].any(1).mean()))


def body_velocity(lg):
    """(n, 3) measured body velocity nu = [v_xi, v_eta, psi_dot] = R(psi)^T [vx, vy], wz."""
    c, s = np.cos(lg["yaw"]), np.sin(lg["yaw"])
    return np.c_[c * lg["vx"] + s * lg["vy"], -s * lg["vx"] + c * lg["vy"], lg["wz"]]


_P = None
_LAW = None


def robot_params():
    global _P
    if _P is None:
        from mecanum_tracking_ws.mpc import params
        _P = params.from_urdf(common.URDF)
    return _P


def law():
    """The body-frame rolling-resistance law (thesis eq. 4.25) of results/thesis/02_rolling_resistance/
    fit_coefficients.json as model_rr.body_law_from_fit builds it (nominal mg = m_s g)."""
    global _LAW
    if _LAW is None:
        import model_rr
        _LAW = model_rr.body_law_from_fit(os.path.join(common.RESULTS, "02_rolling_resistance", "fit_coefficients.json"),
                                          robot_params())
    return _LAW


def law_force_on_robot(nu, mass_scale=1.0):
    """(n, 3) the generalised force the resistance law exerts ON the robot at the body velocity nu:
    -w_rr(nu) with w_rr = a (s mg) tanh(nu / eps) + b (s mg) nu (model_rr.body_resistance, mg scaled by the run's mass
    scale s; the resistance acts against the motion). d_hat is defined as a force acting on the robot
    ([F_xi, F_eta, tau] = W^T u + d, mpc/of_nmpc.py), so d_hat is compared with this -w_rr directly."""
    import model_rr
    lw = law()
    return -model_rr.body_resistance(nu, lw, mg=lw["mg"] * mass_scale)


def dhat(lg):
    return np.c_[lg["d_hat_xi"], lg["d_hat_eta"], lg["d_hat_psi"]]


def slip_rms(lg):
    """(n,) RMS over the four wheels of (measured wheel speed - W nu): W nu are the wheel speeds that the measured body
    velocity implies through the rolling constraints (params.W), w_* the joint speeds in the MPC's sign convention
    [rad/s]."""
    return np.sqrt(np.mean((Wm(lg) - body_velocity(lg) @ robot_params().W.T) ** 2, 1))


def steady_mask(lg, skip=3.0, corner_s=CORNER_S):
    """Steady samples for the d_hat-vs-law comparison: the TDK accuracy sample mask (report_accuracy.run_series: until
    the end of the reference motion, without --corner_s after a corner and without a standing reference) AND t >= skip
    AND a constant reference speed (|d/dt ||v_ref||| < 5 mm/s^2 over the step; excludes the ramps)."""
    _, m = ra.run_series(lg, corner_s)
    sp = np.hypot(lg["vx_ref"], lg["vy_ref"])
    acc = np.r_[0.0, np.abs(np.diff(sp)) / DT]
    return m & (lg["t"] >= skip) & (acc < 5e-3)


def held_from(ok, t, hold=None):
    """First time from which ok holds until the end of the samples (NaN if it does not hold at the last sample)."""
    if not ok[-1]:
        return np.nan
    bad = np.where(~ok)[0]
    return float(t[0] if len(bad) == 0 else t[bad[-1] + 1])


def write_csv(path, header, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(",".join(header) + "\n")
        for r in rows:
            f.write(",".join("" if v is None or (isinstance(v, float) and np.isnan(v)) else
                             (f"{v:.6g}" if isinstance(v, (float, np.floating)) else str(v)) for v in r) + "\n")


def write_md(path, lines):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


def lane_files(eval_dir, lane):
    return sorted(glob.glob(os.path.join(eval_dir, lane, "*.csv")))


def write_json(path, obj):
    common.write_json(path, obj)


def fmt(x, d=2):
    return "–" if x is None or (isinstance(x, float) and not np.isfinite(x)) else f"{x:.{d}f}"


def plt_setup():
    return common.setup_matplotlib()


def save(fig, sub, name):
    common.save_fig(fig, os.path.join(OUT, sub), name)


def jload(path):
    with open(path) as f:
        return json.load(f)


def recovery_runs(folder):
    """report_recovery.runs for an arbitrary lane folder (same code, same definitions: settling 1 cm / 5 deg held 2 s,
    lost runs never settle; position / heading settling alone; move-away distance)."""
    out = []
    for f in sorted(glob.glob(os.path.join(folder, "*.csv"))):
        lg = metrics.load_log(f)
        lost = lg["failed"].max() > 0
        m = metrics.window(lg)
        t = lg["t"][m]
        e = np.hypot(lg["x"] - lg["x_ref"], lg["y"] - lg["y_ref"])
        h = np.abs(metrics.wrap(lg["yaw"] - lg["yaw_ref"]))[m]
        ts = np.nan if lost else metrics.settling_time(lg, pos_tol=rr.POS_TOL, yaw_tol=rr.YAW_TOL, hold=rr.HOLD)[0]
        out.append(dict(ts=ts, t_pos=rr.held(e[m] < rr.POS_TOL, t), t_psi=rr.held(h < rr.YAW_TOL, t),
                        away=1e3 * (e.max() - e[0]), lost=bool(lost)))
    return out


def solver_stats(files):
    """compute_ms over every logged control step of the files, and the NMPC solver columns where present."""
    cms, it, acs, qp = [], [], [], []
    for f in files:
        lg = metrics.load_log(f)
        cms.append(lg["compute_ms"])
        if "qp_ms" in lg:
            qp.append(lg["qp_ms"])
        if "acados_status" in lg:
            it.append(lg["iterations"]), acs.append(lg["acados_status"])
    cms = np.concatenate(cms)
    out = dict(compute_ms=cms, n=len(cms), mean=float(cms.mean()), median=float(np.median(cms)),
               p95=float(np.percentile(cms, 95)), p99=float(np.percentile(cms, 99)), max=float(cms.max()),
               over_50ms=int((cms > 50.0).sum()))
    if qp:
        q = np.concatenate(qp)
        out.update(qp_mean=float(np.nanmean(q)), qp_p99=float(np.nanpercentile(q, 99)), qp_max=float(np.nanmax(q)))
    if it:
        it, acs = np.concatenate(it), np.concatenate(acs)
        out.update(iterations=it, budget_hits=int((acs == 7).sum()), cap_hits=int((acs == 2).sum()),
                   minstep=int((acs == 3).sum()), it_mean=float(it.mean()))
    return out
