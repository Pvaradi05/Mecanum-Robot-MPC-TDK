"""Task 3a analysis: the model propagated with the same torque sequences from Isaac's initial state, overlays.

Model: the controllers' RK4 map F (model_rr.rk4_batch = wheel_dynamics.rk4_step, checked), T = 50 ms, ZOH with the
torques Isaac received (u_cmd, = applied, checked). Three models, named and coloured as in
fig_prediction_error_vs_horizon (t3_prediction.py): the nominal model, the model with the per-wheel rolling-resistance
law (d) (model_rr.law_from_fit) and the model with the body-frame law (model_rr.body_law_from_fit, decision D17), both
from --fit. Isaac wheel speeds are shown both as the actual joint velocities and as the kinematic reconstruction from the
body velocity (what the controllers use: z = from_world(x)).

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

MODELS = (("nominal", "nominal model", common.MODEL_COLORS["model"], "--"),
          ("per_wheel_law_d", "per-wheel law (d)", common.MODEL_COLORS["model_rr"], "-."),
          ("body_frame_law", "body-frame law", common.OKABE_ITO["green"], (0, (1.2, 1.2))))
"""(key, legend name, colour, line style): names and colours as in t3_prediction.py's figure."""


def propagate(z0, U, T, p, law=None):
    Z = [z0]
    for u in U:
        Z.append(model_rr.rk4_batch(Z[-1][None], u[None], T, p, law)[0])
    return np.array(Z)


def overlay(ax, t50, tphys, iso, iso_phys, mods, wheel, p):
    """Rows: X, Y, psi, phi_dot_wheel. mods: {key: (n, 6) model trajectory}."""
    c = common.MODEL_COLORS
    for row, (j, scale, lab) in enumerate([(0, 1e3, "X in mm"), (1, 1e3, "Y in mm"), (2, np.degrees(1), "ψ in deg")]):
        ax[row].plot(tphys, iso_phys["pose"][:, j] * scale, color=c["isaac"], label="Isaac")
        for key, name, col, ls in MODELS:
            ax[row].plot(t50, mods[key][:, j] * scale, color=col, ls=ls, label=name)
        ax[row].set_ylabel(lab)
    r = 3
    ax[r].plot(tphys, iso_phys["w"][:, wheel], color=c["isaac"], lw=0.6, label="Isaac, joint velocity")
    wkin = wheel_dynamics.wheel_speeds(wheel_dynamics.from_world(np.c_[iso["pose"], iso["vel_w"]], p), p)
    ax[r].plot(t50, wkin[:, wheel], color=c["isaac_kin"], marker=".", ms=2, lw=0.6, label="Isaac, kinematic")
    for key, name, col, ls in MODELS:
        ax[r].plot(t50, wheel_dynamics.wheel_speeds(mods[key], p)[:, wheel], color=col, ls=ls, label=name)
    ax[r].set_ylabel(f"$\\dot\\varphi_{wheel + 1}$ in rad/s")
    ax[r].set_xlabel("time in s")


def legend(fig, axs):
    """One legend above the figure: Isaac (pose), Isaac joint velocity and kinematic (wheel speed), the three models."""
    h0, l0 = axs[0, 0].get_legend_handles_labels()
    h3, l3 = axs[3, 0].get_legend_handles_labels()
    handles = [h0[0], h3[0], h3[1]] + h0[1:]
    labels = [l0[0], l3[0], l3[1]] + l0[1:]
    fig.legend(handles, labels, loc="outside upper center", ncol=3, fontsize=7)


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
    laws = {"nominal": None, "per_wheel_law_d": model_rr.law_from_fit(args.fit, p),
            "body_frame_law": model_rr.body_law_from_fit(args.fit, p)}
    T = float(d["T"])
    names = [str(n) for n in d["names"]]
    res, rows = {}, []
    for i, nm in enumerate(names):
        K = int(d["lengths"][i])
        iso = {k: d[f"s50_{k}"][i, :K + 1] for k in ("pose", "vel_w", "nu", "w", "u_cmd")}
        iso_phys = {k: d[f"phys_{k}"][i, :K * 18] for k in ("pose", "w", "tau", "u_cmd")}
        U = d["s50_u_cmd"][i, 1:K + 1]                    # the torque set at k is read back after the period
        assert np.allclose(U, d["U"][i, :K], atol=1e-6), "Isaac received other torques than sent"
        z0 = wheel_dynamics.from_world(np.r_[iso["pose"][0], iso["vel_w"][0]], p)
        mods = {key: propagate(z0, U, T, p, law) for key, law in laws.items()}
        res[nm] = (iso, iso_phys, mods, K)
        t50 = np.arange(K + 1) * T
        for h in (0.5, 1.0, 2.0, K * T):
            k = min(int(round(h / T)), K)
            row = {"sequence": nm, "horizon_s": h,
                   "isaac_distance_mm": float(np.hypot(*(iso["pose"][k, :2] - iso["pose"][0, :2])) * 1e3)}
            for key, _, _, _ in MODELS:
                e, ep = errors(t50, iso, mods[key], h)
                row[f"pos_err_mm_{key}"] = e
                row[f"heading_err_deg_{key}"] = ep
                row[f"model_distance_mm_{key}"] = float(np.hypot(*(mods[key][k, :2] - mods[key][0, :2])) * 1e3)
            rows.append(row)
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "table_openloop.csv"), "w", newline="") as f:
        wr = csv.DictWriter(f, list(rows[0]))
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in r.items()})

    plt = common.setup_matplotlib()
    # feedforward overlay: two columns (circle, figure-eight)
    fig, axs = plt.subplots(4, 2, figsize=(common.FULL_W, 16 * common.CM), sharex=True)
    for col, nm in enumerate(("ff_circle", "ff_figure8")):
        iso, iso_phys, mods, K = res[nm]
        overlay(axs[:, col], np.arange(K + 1) * T, d["t_phys"][:K * 18], iso, iso_phys, mods, 0, p)
        axs[0, col].text(0.02, 0.92, {"ff_circle": "circle", "ff_figure8": "figure-eight"}[nm] + ", tangent heading",
                         transform=axs[0, col].transAxes, va="top")
    legend(fig, axs)
    f1 = common.save_fig(fig, args.out, "fig_openloop_overlay")
    # excitation overlay: left X, Y, psi, phi_dot_1; right phi_dot_2..4 and the yaw rate
    iso, iso_phys, mods, K = res["multisine"]
    t50 = np.arange(K + 1) * T
    tphys = d["t_phys"][:K * 18]
    fig, axs = plt.subplots(4, 2, figsize=(common.FULL_W, 16 * common.CM), sharex=True)
    overlay(axs[:, 0], t50, tphys, iso, iso_phys, mods, 0, p)
    c = common.MODEL_COLORS
    wkin = wheel_dynamics.wheel_speeds(wheel_dynamics.from_world(np.c_[iso["pose"], iso["vel_w"]], p), p)
    for r, j in enumerate((1, 2, 3)):
        ax = axs[r, 1]
        ax.plot(tphys, iso_phys["w"][:, j], color=c["isaac"], lw=0.6)
        ax.plot(t50, wkin[:, j], color=c["isaac_kin"], marker=".", ms=2, lw=0.6)
        for key, name, col, ls in MODELS:
            ax.plot(t50, wheel_dynamics.wheel_speeds(mods[key], p)[:, j], color=col, ls=ls)
        ax.set_ylabel(f"$\\dot\\varphi_{j + 1}$ in rad/s")
    ax = axs[3, 1]
    ax.plot(t50, np.degrees(iso["nu"][:, 2]), color=c["isaac"])
    for key, name, col, ls in MODELS:
        ax.plot(t50, np.degrees((mods[key][:, 3:] @ wheel_dynamics.J3(p).T)[:, 2]), color=col, ls=ls)
    ax.set_ylabel("$\\dot\\psi$ in deg/s")
    ax.set_xlabel("time in s")
    legend(fig, axs)
    f2 = common.save_fig(fig, args.out, "fig_openloop_excitation")
    common.write_json(os.path.join(args.out, "openloop_summary.json"), {"run": args.run, "laws": laws, "rows": rows,
                                                                       "figures": [f1, f2]})
    for r in rows:
        print(f"{r['sequence']:10s} {r['horizon_s']:5.1f} s  Isaac {r['isaac_distance_mm']:6.1f} mm | " + " | ".join(
            f"{key}: {r[f'pos_err_mm_{key}']:6.1f} mm {r[f'heading_err_deg_{key}']:6.2f} deg "
            f"(dist {r[f'model_distance_mm_{key}']:6.1f})" for key, _, _, _ in MODELS))


if __name__ == "__main__":
    main()
