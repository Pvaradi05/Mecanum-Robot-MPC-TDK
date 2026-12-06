"""Handoff 4, Step 8 (thesis 4.5, Fig. 4-3): reference wheel torques on the rose at 0.10 m/s, fixed and tangent heading.

The reference torques u_ref,1..4 are the tau_1..4 columns of the reference tables, which scripts/tools/
gen_dynamic_references.py computes (inverse dynamics of the nominal model, step-averaged over T = 50 ms, eq. 4.19) and
the MPCs read as their feedforward (mpc/tables.horizon_from_rows). Fixed heading: the table the evaluation used
(logs/eval/final_accuracy/refs_s100/dynamic_rose.csv); it is regenerated here with the generator and must be
byte-identical. Tangent heading: the generator with --heading tangent --align_start (the current Fig. 4-3, follow-up F1).

    python experiments/thesis/t6_step8_reftorques.py   -> results/thesis/06_evaluation/step8_reftorques/
"""
import filecmp
import os
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import evalcore as ec  # noqa: E402

SUB = "step8_reftorques"
D = os.path.join(ec.OUT, SUB)
GEN = os.path.join(ec.common.ROOT, "scripts", "tools", "gen_dynamic_references.py")
EVAL_ROSE = os.path.join(ec.EV, "final_accuracy", "refs_s100", "dynamic_rose.csv")


def gen(heading, out):
    cmd = [sys.executable, GEN, "--speed", "0.1", "--a_max", "0.3", "--heading", heading, "--shapes", "rose", "--out", out]
    if heading == "tangent":
        cmd.append("--align_start")
    subprocess.check_output(cmd, cwd=ec.common.ROOT)
    return os.path.join(out, "rose.csv")


def main():
    os.makedirs(D, exist_ok=True)
    tmp = os.path.join(D, "_gen")
    fixed_gen = gen("fixed", os.path.join(tmp, "fixed"))
    identical = filecmp.cmp(fixed_gen, EVAL_ROSE, shallow=False)
    tangent = gen("tangent", os.path.join(tmp, "tangent"))
    rows, summ = [], []
    for heading, f in (("fixed", EVAL_ROSE), ("tangent", tangent)):
        r = np.genfromtxt(f, delimiter=",", names=True)
        u = np.c_[r["tau_1"], r["tau_2"], r["tau_3"], r["tau_4"]] * 1e3
        s = np.r_[0.0, np.cumsum(np.hypot(np.diff(r["X"]), np.diff(r["Y"])))]
        for k in range(len(r)):
            rows.append([heading, r["t"][k], *u[k], r["X"][k], r["Y"][k], np.degrees(r["theta"][k]), s[k]])
        k, j = np.unravel_index(np.argmax(np.abs(u)), u.shape)
        summ.append([heading, float(np.abs(u).max()), j + 1, r["t"][k], r["X"][k], r["Y"][k], s[k], s[-1],
                     *np.abs(u).max(0), float(np.sqrt(np.mean(u ** 2)))])
    ec.write_csv(os.path.join(D, "fig_reference_torques_rose.csv"),
                 ["heading", "t_s", "u_ref_1_mNm", "u_ref_2_mNm", "u_ref_3_mNm", "u_ref_4_mNm", "X_m", "Y_m",
                  "heading_ref_deg", "arc_length_m"], rows)
    ec.write_csv(os.path.join(D, "peak_reference_torque.csv"),
                 ["heading", "peak_abs_u_ref_mNm", "wheel", "t_s", "X_m", "Y_m", "arc_length_m", "path_length_m",
                  "peak_wheel1_mNm", "peak_wheel2_mNm", "peak_wheel3_mNm", "peak_wheel4_mNm", "rms_all_mNm"], summ)
    L = ["# Step 8: reference torques on the rose, 0.10 m/s", "",
         f"Fixed heading = the evaluation's table {os.path.relpath(EVAL_ROSE, ec.common.ROOT)}; regenerated with "
         f"gen_dynamic_references.py --speed 0.1 --a_max 0.3 --heading fixed: byte-identical = **{identical}**.", "",
         "| heading | peak |u_ref| [mN m] | wheel | at t [s] | at (X, Y) [m] | at arc length [m] of | RMS [mN m] |",
         "|---|---|---|---|---|---|---|"]
    for s in summ:
        L.append(f"| {s[0]} | {s[1]:.2f} | {s[2]} | {s[3]:.2f} | ({s[4]:.3f}, {s[5]:.3f}) | {s[6]:.3f} of {s[7]:.3f} | "
                 f"{s[12]:.2f} |")
    ec.write_md(os.path.join(D, "tables.md"), L)
    plt = ec.plt_setup()
    fig, axs = plt.subplots(2, 1, figsize=(ec.common.FULL_W, 9 * ec.common.CM), sharex=True)
    for ax, heading in zip(axs, ("fixed", "tangent")):
        r = np.array([x[1:6] for x in rows if x[0] == heading], dtype=float)
        for i in range(4):
            ax.plot(r[:, 0], r[:, 1 + i], color=ec.common.WHEEL_COLORS[i], lw=0.8, label=f"$u_{{ref,{i + 1}}}$")
        ax.set_ylabel("reference torque [mN m]")
        ax.set_title(f"{heading} heading", fontsize=8)
    axs[1].set_xlabel("time [s]")
    axs[0].legend(ncol=4, fontsize=6)
    ec.save(fig, SUB, "fig_reference_torques_rose")
    import shutil
    shutil.rmtree(tmp)
    print("\n".join(L))


if __name__ == "__main__":
    main()
