"""Task 3a analysis: the model propagated with the same torque sequences from Isaac's initial state, overlays.

Model: the controllers' RK4 map F (model_rr.rk4_batch = wheel_dynamics.rk4_step, checked), T = 50 ms, ZOH with the
torques Isaac received (u_cmd, = applied, checked). Optional second model with the Task 2 rolling resistance
(--fit, model_rr.f_rr_batch). Isaac wheel speeds are shown both as the actual joint velocities and as the kinematic
reconstruction from the body velocity (what the controllers use: z = from_world(x)).

    python experiments/thesis/t3a_analyze.py --run <t3a run> [--fit results/thesis/02_rolling_resistance/fit_coefficients.json]
"""
import argparse
import csv
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
import model_rr  # noqa: E402
from mpc import params, wheel_dynamics  # noqa: E402


def propagate(z0, U, T, p, law=None):
    Z = [z0]
    for u in U:
        Z.append(model_rr.rk4_batch(Z[-1][None], u[None], T, p, law)[0])
    return np.array(Z)


def overlay(ax_list, t50, tphys, iso, iso_phys, mod, mod_rr, wheel, p):
    """Rows: X, Y, psi, phi_dot_wheel."""
    c = common.MODEL_COLORS
    ax = ax_list
    for row, (j, scale, lab) in enumerate([(0, 1e3, "X in mm"), (1, 1e3, "Y in mm"), (2, np.degrees(1), "ψ in deg")]):
        ax[row].plot(tphys, iso_phys["pose"][:, j] * scale, color=c["isaac"], label="Isaac")
        ax[row].plot(t50, mod[:, j] * scale, color=c["model"], ls="--", label="model")
        if mod_rr is not None:
            ax[row].plot(t50, mod_rr[:, j] * scale, color=c["model_rr"], ls="-.", label="model + rolling resistance")
        ax[row].set_ylabel(lab)
    r = len([0, 1, 2])
    ax[r].plot(tphys, iso_phys["w"][:, wheel], color=c["isaac"], lw=0.6, label="Isaac, joint velocity")
    wkin = wheel_dynamics.wheel_speeds(wheel_dynamics.from_world(np.c_[iso["pose"], iso["vel_w"]], p), p)
    ax[r].plot(t50, wkin[:, wheel], color=c["isaac_kin"], marker=".", ms=2, lw=0.6, label="Isaac, kinematic")
    ax[r].plot(t50, wheel_dynamics.wheel_speeds(mod, p)[:, wheel], color=c["model"], ls="--", label="model")
    if mod_rr is not None:
        ax[r].plot(t50, wheel_dynamics.wheel_speeds(mod_rr, p)[:, wheel], color=c["model_rr"], ls="-.")
    ax[r].set_ylabel(f"$\\dot\\varphi_{wheel + 1}$ in rad/s")
    ax[r].set_xlabel("time in s")


def errors(t50, iso, mod, horizon_s):
    k = min(int(round(horizon_s / (t50[1] - t50[0]))), len(t50) - 1)
    dp = np.hypot(*(mod[k, :2] - iso["pose"][k, :2]))
    dpsi = np.degrees(np.angle(np.exp(1j * (mod[k, 2] - iso["pose"][k, 2]))))
    return float(dp * 1e3), float(dpsi)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--fit", default=os.path.join(common.RESULTS, "02_rolling_resistance", "fit_coefficients.json"))
    ap.add_argument("--out", default=os.path.join(common.RESULTS, "03_model_validation"))
    args = ap.parse_args()
    d = dict(np.load(os.path.join(args.run, "raw.npz")))
    p = params.from_urdf(common.URDF)
    law = model_rr.law_from_fit(args.fit, p) if os.path.exists(args.fit) else None
    T = float(d["T"])
    names = [str(n) for n in d["names"]]
    res, rows = {}, []
    for i, nm in enumerate(names):
        K = int(d["lengths"][i])
        iso = {k: d[f"s50_{k}"][i, :K + 1] for k in ("pose", "vel_w", "nu", "w", "u_cmd")}
        iso_phys = {k: d[f"phys_{k}"][i, :K * 18] for k in ("pose", "w", "tau", "u_cmd")}
        U = d[f"s50_u_cmd"][i, 1:K + 1]                   # the torque set at k is read back after the period
        assert np.allclose(U, d["U"][i, :K], atol=1e-6), "Isaac received other torques than sent"
        z0 = wheel_dynamics.from_world(np.r_[iso["pose"][0], iso["vel_w"][0]], p)
        mod = propagate(z0, U, T, p)
        mod_rr = propagate(z0, U, T, p, law) if law is not None else None
        res[nm] = (iso, iso_phys, mod, mod_rr, K)
        for h in (0.5, 1.0, 2.0, K * T):
            e, ep = errors(np.arange(K + 1) * T, iso, mod, h)
            row = {"sequence": nm, "horizon_s": h, "pos_err_mm_nominal": e, "heading_err_deg_nominal": ep}
            if mod_rr is not None:
                e2, ep2 = errors(np.arange(K + 1) * T, iso, mod_rr, h)
                row.update(pos_err_mm_rr=e2, heading_err_deg_rr=ep2)
            row["isaac_distance_mm"] = float(np.hypot(*(iso["pose"][min(int(h / T), K), :2] - iso["pose"][0, :2])) * 1e3)
            row["model_distance_mm"] = float(np.hypot(*(mod[min(int(h / T), K), :2] - mod[0, :2])) * 1e3)
            rows.append(row)
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "table_openloop.csv"), "w", newline="") as f:
        keys = sorted({k for r in rows for k in r}, key=lambda k: list(rows[0]).index(k) if k in rows[0] else 99)
        wr = csv.DictWriter(f, keys)
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in r.items()})

    plt = common.setup_matplotlib()
    # feedforward overlay: two columns (circle, figure-eight)
    fig, axs = plt.subplots(4, 2, figsize=(common.FULL_W, 15 * common.CM), sharex=True)
    for col, nm in enumerate(("ff_circle", "ff_figure8")):
        iso, iso_phys, mod, mod_rr, K = res[nm]
        t50 = np.arange(K + 1) * T
        tphys = d["t_phys"][:K * 18]
        overlay(axs[:, col], t50, tphys, iso, iso_phys, mod, mod_rr, 0, p)
        axs[0, col].text(0.02, 0.92, {"ff_circle": "circle", "ff_figure8": "figure-eight"}[nm] + ", tangent heading",
                         transform=axs[0, col].transAxes, va="top")
    axs[0, 0].legend(fontsize=7, loc="center left")
    axs[3, 0].legend(fontsize=7, loc="upper left")
    f1 = common.save_fig(fig, args.out, "fig_openloop_overlay")
    # excitation overlay: left X, Y, psi, phi_dot_1; right phi_dot_2..4 + body velocity
    iso, iso_phys, mod, mod_rr, K = res["multisine"]
    t50 = np.arange(K + 1) * T
    tphys = d["t_phys"][:K * 18]
    fig, axs = plt.subplots(4, 2, figsize=(common.FULL_W, 15 * common.CM), sharex=True)
    overlay(axs[:, 0], t50, tphys, iso, iso_phys, mod, mod_rr, 0, p)
    c = common.MODEL_COLORS
    wkin = wheel_dynamics.wheel_speeds(wheel_dynamics.from_world(np.c_[iso["pose"], iso["vel_w"]], p), p)
    wm = wheel_dynamics.wheel_speeds(mod, p)
    for r, j in enumerate((1, 2, 3)):
        ax = axs[r, 1]
        ax.plot(tphys, iso_phys["w"][:, j], color=c["isaac"], lw=0.6)
        ax.plot(t50, wkin[:, j], color=c["isaac_kin"], marker=".", ms=2, lw=0.6)
        ax.plot(t50, wm[:, j], color=c["model"], ls="--")
        if mod_rr is not None:
            ax.plot(t50, wheel_dynamics.wheel_speeds(mod_rr, p)[:, j], color=c["model_rr"], ls="-.")
        ax.set_ylabel(f"$\\dot\\varphi_{j + 1}$ in rad/s")
    ax = axs[3, 1]
    nu_m = mod[:, 3:] @ wheel_dynamics.J3(p).T
    ax.plot(t50, np.degrees(iso["nu"][:, 2]), color=c["isaac"], label="Isaac")
    ax.plot(t50, np.degrees(nu_m[:, 2]), color=c["model"], ls="--", label="model")
    if mod_rr is not None:
        ax.plot(t50, np.degrees((mod_rr[:, 3:] @ wheel_dynamics.J3(p).T)[:, 2]), color=c["model_rr"], ls="-.",
                label="model + rolling resistance")
    ax.set_ylabel("$\\dot\\psi$ in deg/s")
    ax.set_xlabel("time in s")
    axs[0, 0].legend(fontsize=7, loc="best")
    axs[3, 0].legend(fontsize=7, loc="upper left")
    f2 = common.save_fig(fig, args.out, "fig_openloop_excitation")
    common.write_json(os.path.join(args.out, "openloop_summary.json"), {"run": args.run, "law": law, "rows": rows,
                                                                       "figures": [f1, f2]})
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
