"""Handoff 4, Step 4 (thesis 7.4): robustness to the body mass and the roller friction, all five controllers.

TDK robustness lanes + the OF-NMPC lanes (logs/eval/thesis_robustness; nominal = accuracy 0.10 m/s, linked). Per
condition and controller: position RMSE and lag RMSE (report_accuracy.run_series samples, RMSE per path, mean over the
10 paths; report_robustness.position gives the same position RMSE), the largest position error, lost runs; the slope
of the position RMSE against the mass scale (least squares over the five mass points incl. nominal).

    python experiments/thesis/t6_step4_robustness.py   -> results/thesis/06_evaluation/step4_robustness/
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import evalcore as ec  # noqa: E402

SUB = "step4_robustness"
D = os.path.join(ec.OUT, SUB)
SWEEPS = (("mass", ec.rrob.MASS, "mass scale [-]"), ("friction", ec.rrob.FRICTION, "roller friction coefficient [-]"))


def cond(c, kind, v):
    files = ec.lane_files(ec.ROB, ec.rrob.cond_dir(c, kind, v))
    pos, lag, mx, lost = [], [], [], 0
    for f in files:
        lg = ec.load(f)
        s, _ = ec.ra.run_series(lg, ec.CORNER_S)
        pos.append(np.sqrt(np.mean(s["pos"] ** 2)))
        lag.append(np.sqrt(np.mean(s["lag"] ** 2)))
        mx.append(s["pos"].max())
        lost += int(lg["failed"].max() > 0)
    return dict(pos=float(np.mean(pos)), lag=float(np.mean(lag)), mx=float(max(mx)), lost=lost, n=len(files))


def main():
    os.makedirs(D, exist_ok=True)
    ctls = [c for c, _ in ec.CTLS]
    res = {(c, k, v): cond(c, k, v) for c in ctls for k, vals, _ in SWEEPS for v in vals}
    rows = [[c, k, v, r["pos"], r["lag"], r["mx"], r["lost"], r["n"], int(ec.rrob.cond_dir(c, k, v).endswith("nominal"))]
            for (c, k, v), r in res.items()]
    ec.write_csv(os.path.join(D, "fig_robustness.csv"),
                 ["controller", "parameter", "value", "position_rmse_mm", "lag_rmse_mm", "position_max_mm", "n_lost",
                  "n_paths", "nominal"], rows)
    slopes = []
    for c in ctls:
        x = np.array(ec.rrob.MASS)
        for key in ("pos", "lag"):
            y = np.array([res[(c, "mass", v)][key] for v in x])
            slopes.append([c, key, float(np.polyfit(x, y, 1)[0])])
    ec.write_csv(os.path.join(D, "mass_slope.csv"), ["controller", "series", "slope_mm_per_unit_mass_scale"], slopes)
    L = ["# Step 4: robustness to mass and roller friction", "",
         "On the reference, --obs_noise, 0.10 m/s, the 10 test paths; one parameter at a time, the other nominal (mass "
         "scale 1.0, friction 0.9; nominal column = the accuracy run). The MPC models stay nominal. Cells: position RMSE "
         "/ lag RMSE [mm] (report_accuracy samples, RMSE per path, mean over the 10 paths).", ""]
    for k, vals, head in SWEEPS:
        L += [f"## {head}", "", f"| controller | " + " | ".join(f"{v:g}" + (" (nominal)" if (k == "mass" and v == 1.0)
                                                                     or (k == "friction" and v == 0.9) else "")
                                                         for v in vals) + " |", "|---|" + "---|" * len(vals)]
        for c in ctls:
            L.append(f"| {ec.LABEL[c]} | " + " | ".join(f"{res[(c, k, v)]['pos']:.2f} / {res[(c, k, v)]['lag']:.2f}"
                                                        + (f" ({res[(c, k, v)]['lost']} lost)" if res[(c, k, v)]['lost']
                                                           else "") for v in vals) + " |")
        L.append("")
    L += ["Slope of the RMSE against the mass scale (least squares over 0.6 … 1.4) [mm per unit mass scale]:", "",
          "| controller | position | lag |", "|---|---|---|"]
    bs = {(r[0], r[1]): r[2] for r in slopes}
    for c in ctls:
        L.append(f"| {ec.LABEL[c]} | {bs[(c, 'pos')]:.3f} | {bs[(c, 'lag')]:.3f} |")
    ec.write_md(os.path.join(D, "tables.md"), L)

    plt = ec.plt_setup()
    fig, axs = plt.subplots(2, 2, figsize=(ec.common.FULL_W, 10 * ec.common.CM), sharex="col")
    for j, (k, vals, head) in enumerate(SWEEPS):
        for i, key in enumerate(("pos", "lag")):
            for c in ctls:
                axs[i, j].plot(vals, [res[(c, k, v)][key] for v in vals], marker="o", ms=3, ls=ec.LS[c],
                               color=ec.COLOR[c], label=ec.LABEL[c],
                               mfc="none" if c == "ltv_nmpcw" else ec.COLOR[c])
            axs[i, j].set_ylabel(("position" if key == "pos" else "lag") + " RMSE [mm]")
        axs[1, j].set_xlabel(head)
    h, lab = axs[0, 0].get_legend_handles_labels()
    fig.legend(h, lab, loc="outside lower center", ncol=5, fontsize=6, frameon=False)
    ec.save(fig, SUB, "fig_robustness")
    print("\n".join(L))


if __name__ == "__main__":
    main()
