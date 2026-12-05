"""Handoff 2, smoke checks S1-S4: figures and key numbers from run_t4_smoke.sh.

Errors as in scripts/tools/metrics.py: lag > 0 = the robot behind the reference point, deviation (contour) left of the
path positive, from the reference velocity direction. For S1 the body-frame resistance predicted by the Task 2
body-frame law at the measured body velocity is plotted with the sign of d (-w_rr), for comparison only (the controller
does not use it). Settling (S4) as in the TDK: position error < 1 cm and heading error < 5 deg for 2 s.

    python experiments/thesis/t4_smoke_analyze.py --run results/thesis/04_ofnmpc/smoke/<id>
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
import model_rr  # noqa: E402
from mpc import params  # noqa: E402

sys.path.insert(0, os.path.join(common.ROOT, "scripts", "tools"))
import metrics  # noqa: E402

CTL = {"nmpc": ("NMPC", common.MODEL_COLORS["model"]), "ofnmpc": ("OF-NMPC, λ = 0.1", common.OKABE_ITO["vermillion"])}
DCOL = [common.OKABE_ITO["vermillion"], common.OKABE_ITO["blue"], common.OKABE_ITO["green"]]
DLAB = ["$\\hat d_\\xi$ in N", "$\\hat d_\\eta$ in N", "$\\hat d_\\psi$ in N m"]
U_MAX = 1.95


def load(path):
    return metrics.load_log(path)


def ref_end(log):
    mv = (np.hypot(log["vx_ref"], log["vy_ref"]) > 1e-6) | (np.abs(log["wz_ref"]) > 1e-6)
    return float(log["t"][mv].max())


def body_nu(log):
    c, s = np.cos(log["yaw"]), np.sin(log["yaw"])
    return np.c_[c * log["vx"] + s * log["vy"], -s * log["vx"] + c * log["vy"], log["wz"]]


def summarize(log, t0, t1):
    m = (log["t"] >= t0) & (log["t"] <= t1)
    dev, lag = metrics.contour_lag(log)
    out = {"window_s": [t0, t1], "lag_mean_mm": float(lag[m].mean() * 1e3), "lag_rms_mm": float(np.sqrt(np.mean(lag[m] ** 2)) * 1e3),
           "dev_rms_mm": float(np.sqrt(np.mean(dev[m] ** 2)) * 1e3), "lag_absmax_mm": float(np.abs(lag[m]).max() * 1e3),
           "dev_absmax_mm": float(np.abs(dev[m]).max() * 1e3),
           "heading_rms_deg": float(np.degrees(np.sqrt(np.mean(metrics.wrap(log["yaw"] - log["yaw_ref"])[m] ** 2)))),
           "u_rms_mNm": float(np.sqrt(np.mean(np.stack([log[f"u_{j}"] for j in range(4)], 1)[m] ** 2)) * 1e3),
           "n_capped_steps": int(np.sum(log["status"] == 3)) if "status" in log else None}
    if "d_hat_xi" in log:
        D = np.c_[log["d_hat_xi"], log["d_hat_eta"], log["d_hat_psi"]]
        out["d_hat_mean"] = D[m].mean(0).tolist()
        out["d_hat_std"] = D[m].std(0).tolist()
        out["d_hat_min"] = D.min(0).tolist()
        out["d_hat_max"] = D.max(0).tolist()
    return out


def fig_path(logs, out, name, bf, t_steady, extra_law=False):
    plt = common.setup_matplotlib()
    fig, axs = plt.subplots(3, 1, figsize=(common.FULL_W, 12 * common.CM), sharex=True)
    of = logs["ofnmpc"]
    D = np.c_[of["d_hat_xi"], of["d_hat_eta"], of["d_hat_psi"]]
    for i in range(3):
        axs[0].plot(of["t"], D[:, i], color=DCOL[i], label=DLAB[i])
    if extra_law:
        w = -model_rr.body_resistance(body_nu(of), bf)
        for i in range(3):
            axs[0].plot(of["t"], w[:, i], color=DCOL[i], ls=":", lw=0.9)
        axs[0].plot([], [], color=common.OKABE_ITO["grey"], ls=":", label="$-w_\\mathrm{rr}$, Task 2 body law (not used)")
    axs[0].set_ylabel("disturbance estimate")
    axs[0].legend(fontsize=7, ncol=4, loc="lower left", bbox_to_anchor=(0.0, 1.0))
    for key, log in logs.items():
        dev, lag = metrics.contour_lag(log)
        lb, c = CTL[key]
        axs[1].plot(log["t"], lag * 1e3, color=c, label=lb)
        axs[2].plot(log["t"], dev * 1e3, color=c)
    axs[1].set_ylabel("lag in mm")
    axs[2].set_ylabel("deviation in mm")
    axs[2].set_xlabel("time in s")
    axs[1].legend(fontsize=7, ncol=2, loc="lower left", bbox_to_anchor=(0.0, 1.0))
    for ax in axs:
        ax.axvspan(t_steady[0], t_steady[1], color=common.OKABE_ITO["grey"], alpha=0.08, lw=0)
    return common.save_fig(fig, out, f"fig_{name}")


def fig_recovery(logs, out, name):
    plt = common.setup_matplotlib()
    fig, axs = plt.subplots(2, 2, figsize=(common.FULL_W, 10 * common.CM), sharex=True)
    for key, log in logs.items():
        lb, c = CTL[key]
        e = np.hypot(log["x"] - log["x_ref"], log["y"] - log["y_ref"])
        axs[0, 0].plot(log["t"], e * 1e3, color=c, label=lb)
        axs[0, 1].plot(log["t"], np.degrees(metrics.wrap(log["yaw"] - log["yaw_ref"])), color=c)
        axs[1, 1].plot(log["t"], np.abs(np.stack([log[f"u_{j}"] for j in range(4)], 1)).max(1), color=c)
    of = logs["ofnmpc"]
    for i in range(3):
        axs[1, 0].plot(of["t"], np.c_[of["d_hat_xi"], of["d_hat_eta"], of["d_hat_psi"]][:, i], color=DCOL[i],
                       label=DLAB[i])
    axs[1, 1].axhline(U_MAX, color=common.OKABE_ITO["grey"], ls="--", lw=0.8)
    axs[0, 0].set_yscale("log")
    axs[0, 0].set_ylabel("position error in mm")
    axs[0, 1].set_ylabel("heading error in deg")
    axs[1, 0].set_ylabel("disturbance estimate (OF-NMPC)")
    axs[1, 1].set_ylabel("max wheel torque in N m")
    axs[1, 1].set_yscale("log")
    for ax in axs[1]:
        ax.set_xlabel("time in s")
    axs[0, 0].legend(fontsize=7)
    axs[1, 0].legend(fontsize=7, ncol=1)
    return common.save_fig(fig, out, f"fig_{name}")


def recovery_numbers(log):
    st, rms_after, max_after = metrics.settling_time(log, pos_tol=0.01, yaw_tol=np.radians(5.0), hold=2.0)
    e = np.hypot(log["x"] - log["x_ref"], log["y"] - log["y_ref"])
    epsi = np.degrees(metrics.wrap(log["yaw"] - log["yaw_ref"]))
    U = np.abs(np.stack([log[f"u_{j}"] for j in range(4)], 1))
    sat = U.max(1) >= U_MAX * 0.999
    out = {"settling_time_s": st, "pos_rms_after_settling_mm": rms_after * 1e3, "max_away_beyond_initial_mm":
           float(max(0.0, e.max() - e[0]) * 1e3), "initial_pos_err_mm": float(e[0] * 1e3),
           "heading_overshoot_deg": float(max(0.0, (-np.sign(epsi[0]) * epsi).max())),   # past zero, other side
           "n_saturated_steps": int(sat.sum()), "saturated_until_s": float(log["t"][sat].max()) if sat.any() else None,
           "failed": bool(log["failed"].max() > 0)}
    if "d_hat_xi" in log:
        D = np.c_[log["d_hat_xi"], log["d_hat_eta"], log["d_hat_psi"]]
        out["d_hat_absmax"] = np.abs(D).max(0).tolist()
        out["d_hat_at_end_of_saturation"] = D[np.where(sat)[0].max()].tolist() if sat.any() else None
        out["d_hat_final"] = D[-1].tolist()
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    args = ap.parse_args()
    out = os.path.join(common.RESULTS, "04_ofnmpc")
    p = params.from_urdf(common.URDF)
    bf = model_rr.body_law_from_fit(os.path.join(common.RESULTS, "02_rolling_resistance", "fit_coefficients.json"), p)
    res, figs = {}, []
    for name, steady, law in (("s1_circle_tangent", 5.0, True), ("s1_straight_stop_go", None, True),
                              ("s2_corners_sharp_square", 5.0, False), ("s3_rose_tangent_aligned", 3.0, False)):
        logs = {k: load(os.path.join(args.run, f"{k}_s123", f"{name}.csv")) for k in ("nmpc", "ofnmpc")}
        te = ref_end(logs["nmpc"])
        if name == "s1_straight_stop_go":  # the first forward sprint's constant-speed part
            r = logs["nmpc"]
            fwd = (r["vx_ref"] > 0.0999) & (r["t"] < 8.0)
            t0, t1 = float(r["t"][fwd].min()) + 2.0, float(r["t"][fwd].max())
        else:
            t0, t1 = steady, te
        res[name] = {k: summarize(log, t0, t1) for k, log in logs.items()}
        if law:
            of = logs["ofnmpc"]
            m = (of["t"] >= t0) & (of["t"] <= t1)
            res[name]["body_law_minus_w_rr_mean"] = (-model_rr.body_resistance(body_nu(of), bf))[m].mean(0).tolist()
        figs.append(fig_path(logs, out, name, bf, (t0, t1), extra_law=law))
    logs = {k: load(os.path.join(args.run, f"{k}_s4", "s4_circle_fixed.csv")) for k in ("nmpc", "ofnmpc")}
    res["s4_recovery_circle_30cm_90deg"] = {k: recovery_numbers(log) for k, log in logs.items()}
    figs.append(fig_recovery(logs, out, "s4_recovery_circle_30cm_90deg"))
    common.write_json(os.path.join(out, "smoke_checks.json"), {"run": args.run, "results": res, "figures": figs})
    print(json.dumps(res, indent=1, default=float)[:6000])


if __name__ == "__main__":
    main()
