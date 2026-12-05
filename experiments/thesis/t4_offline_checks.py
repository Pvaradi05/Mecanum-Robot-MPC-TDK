"""Handoff 2, tests T1-T3 (no Isaac): runs the functions of tests/test_ofnmpc.py and writes their numbers and figures.

    python experiments/thesis/t4_offline_checks.py   -> results/thesis/04_ofnmpc/offline_checks.json,
                                                        fig_t3_lag_model_plant.pdf, fig_t2_estimator.pdf
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402

sys.path.insert(0, os.path.join(common.ROOT, "tests"))
import test_ofnmpc as t  # noqa: E402

OUT = os.path.join(common.RESULTS, "04_ofnmpc")
COLORS = {"NMPC": common.MODEL_COLORS["model"], "OF-NMPC lambda=0.1": common.OKABE_ITO["vermillion"],
          "OF-NMPC lambda=1": common.OKABE_ITO["green"]}
LABEL = {"NMPC": "NMPC", "OF-NMPC lambda=0.1": "OF-NMPC, λ = 0.1", "OF-NMPC lambda=1": "OF-NMPC, λ = 1"}


def main():
    os.makedirs(OUT, exist_ok=True)
    r1 = t.t1_consistency()
    print("T1", r1)
    r2 = {"pure_translation": t.t2_estimator(rotate=False), "with_rotation": t.t2_estimator(rotate=True)}
    runs = t.t3_closed_loop()
    plt = common.setup_matplotlib()
    # T3: lag, deviation, heading error and d_hat over time
    fig, axs = plt.subplots(2, 2, figsize=(common.FULL_W, 10 * common.CM), sharex=True)
    for name, rec in runs.items():
        c, lb = COLORS[name], LABEL[name]
        axs[0, 0].plot(rec["t"], rec["lag"] * 1e3, color=c, label=lb)
        axs[0, 1].plot(rec["t"], rec["dev"] * 1e3, color=c)
        axs[1, 0].plot(rec["t"], np.degrees(rec["psi"]), color=c)
        if not name.startswith("NMPC"):
            for i, ls in enumerate(("-", "--", ":")):
                axs[1, 1].plot(rec["t"], rec["d_hat"][:, i], color=c, ls=ls)
    for i, (ls, lab) in enumerate((("-", "$\\hat d_\\xi$ in N"), ("--", "$\\hat d_\\eta$ in N"),
                                   (":", "$\\hat d_\\psi$ in N m"))):
        axs[1, 1].axhline(t.D_TRUE[i], color=common.OKABE_ITO["grey"], ls=ls, lw=0.7)
    axs[0, 0].set_ylabel("lag in mm")
    axs[0, 1].set_ylabel("deviation in mm")
    axs[1, 0].set_ylabel("heading error in deg")
    axs[1, 1].set_ylabel("disturbance estimate")
    axs[1, 1].text(0.98, 0.72, "solid ξ, dashed η, dotted ψ;\ngrey: $d_\\mathrm{true}$", transform=axs[1, 1].transAxes,
                   ha="right", va="center", fontsize=7)
    for ax in axs[1]:
        ax.set_xlabel("time in s")
    fig.legend(*axs[0, 0].get_legend_handles_labels(), loc="outside upper center", ncol=3, fontsize=7)
    f3 = common.save_fig(fig, OUT, "fig_t3_lag_model_plant")
    # T2: estimate error vs the geometric law
    fig, axs = plt.subplots(1, 2, figsize=(common.FULL_W, 5.5 * common.CM), sharey=True)
    for ax, key in zip(axs, ("pure_translation", "with_rotation")):
        for lam_key, col in (("lambda_0.1", common.OKABE_ITO["vermillion"]), ("lambda_0.5", common.OKABE_ITO["blue"]),
                             ("lambda_1", common.OKABE_ITO["green"])):
            v = r2[key][lam_key]
            k = np.arange(len(v["err"]))
            ax.semilogy(k, np.abs(v["err"][:, 0]) + 1e-16, color=col, label=f"λ = {lam_key.split('_')[1]}, estimate")
            ax.semilogy(k, np.abs(v["ref"][:, 0]) + 1e-16, color=col, ls=":", label="$(1-λ)^k$ law")
        ax.set_xlabel("control step $k$")
        ax.text(0.98, 0.95, "pure translation" if key == "pure_translation" else "with rotation (ψ̇ up to 9 rad/s)",
                transform=ax.transAxes, ha="right", va="top", fontsize=8)
    axs[0].set_ylabel("$|\\hat d_\\xi - d_\\xi|$ in N")
    axs[0].set_ylim(1e-16, 1)
    axs[0].legend(fontsize=7, loc="lower left", ncol=1)
    f2 = common.save_fig(fig, OUT, "fig_t2_estimator")
    strip = lambda d: {k: {kk: vv for kk, vv in v.items() if kk not in ("err", "ref")} for k, v in d.items()}
    res = {"T1": r1, "T2": {k: strip(v) for k, v in r2.items()},
           "T3": {name: rec["steady"] for name, rec in runs.items()}, "figures": [f2, f3],
           "D_TRUE": t.D_TRUE, "Q_NMPC": t.Q_NMPC}
    common.write_json(os.path.join(OUT, "offline_checks.json"), common.run_metadata({"result": res}))
    for name, rec in runs.items():
        print("T3", name, rec["steady"])
    for key, d in res["T2"].items():
        for k, v in d.items():
            print("T2", key, k, {kk: v[kk] for kk in ("max_abs_deviation_from_geometric", "deviation_rel_to_d_true",
                                                      "err_after_1_update", "max_yaw_rate_rad_s")})


if __name__ == "__main__":
    main()
