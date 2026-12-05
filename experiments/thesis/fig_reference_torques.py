"""Thesis Fig. 4-3: the reference wheel torques u_ref,1..4(t) of one test path (handoff Task 0).

The path is generated with the existing generator (scripts/tools/gen_dynamic_references.py: inverse dynamics of the
nominal model on the samples, step-averaged over T = 50 ms, eq. 4.19), so the torques are exactly the ones the MPCs get
as feedforward. Default: the three-petal rose at 0.1 m/s with tangent heading (the heading rate reaches 0.86 rad/s, so
the rotational terms of eq. 4.12 are visible). The tangent heading uses --align_start (follow-up 1, 2026-12-05): the robot
travels along +xi throughout, as thesis Sec. 3.6 defines it.

    python experiments/thesis/fig_reference_torques.py [--shape rose] [--heading tangent] [--speed 0.1]
"""
import argparse
import os
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
from mpc import motor  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shape", default="rose", choices=["rose", "slalom", "circle_small"])
    ap.add_argument("--heading", default="tangent", choices=["fixed", "tangent"])
    ap.add_argument("--speed", type=float, default=0.1)
    ap.add_argument("--a_max", type=float, default=0.3, help="as the TDK's test_dynamic_slow set")
    ap.add_argument("--no_align", action="store_true",
                    help="tangent heading without --align_start (the first version of the figure: the robot then "
                    "travels at a constant -150 deg to its body axis on the rose)")
    ap.add_argument("--out", default=os.path.join(common.RESULTS, "00_facts"))
    args = ap.parse_args()

    run = common.run_dir("00_facts", f"reftorques_{args.shape}_{args.heading}")
    cmd = [sys.executable, os.path.join(common.ROOT, "scripts", "tools", "gen_dynamic_references.py"),
           "--speed", str(args.speed), "--a_max", str(args.a_max), "--heading", args.heading,
           "--shapes", args.shape, "--out", run]
    if args.heading == "tangent" and not args.no_align:
        cmd.append("--align_start")
    gen_log = subprocess.check_output(cmd, cwd=common.ROOT).decode()
    ref = common.load_table(os.path.join(run, f"{args.shape}.csv"))
    t, u = ref["t"], np.c_[ref["tau_1"], ref["tau_2"], ref["tau_3"], ref["tau_4"]]
    peak = np.abs(u).max(axis=0)

    plt = common.setup_matplotlib()
    fig, ax = plt.subplots(figsize=(common.FULL_W, 5.5 * common.CM))
    for i in range(4):
        ax.plot(t, u[:, i] * 1e3, color=common.WHEEL_COLORS[i], label=f"$u_{{\\mathrm{{ref}},{i + 1}}}$")
    ax.set_xlabel("time in s")
    ax.set_ylabel("reference torque in mN m")
    ax.set_xlim(t[0], t[-1])
    ax.legend(ncol=4, loc="upper center")
    # +-u_max (1950 mN m) is ~250x the peak reference torque: drawn as a note, the lines would flatten the curves
    ax.text(0.5, 0.04, f"$\\pm u_{{\\max}} = \\pm{motor.U_MAX * 1e3:.0f}$ mN m (outside the plotted range)",
            transform=ax.transAxes, fontsize=8, ha="center", color=common.OKABE_ITO["grey"])
    pdf = common.save_fig(fig, args.out, "fig_reference_torques")
    import check_heading
    hs = check_heading.beta_stats(os.path.join(run, f"{args.shape}.csv"))
    summary = {"body_frame_direction_deg": {k: hs[k] for k in ("beta_mean_deg", "beta_absmax_deg")},
               "aligned": args.heading == "tangent" and not args.no_align, "shape": args.shape, "heading": args.heading, "speed_m_s": args.speed, "a_max_m_s2": args.a_max,
               "duration_s": float(t[-1]), "peak_abs_u_ref_per_wheel_Nm": peak, "peak_abs_u_ref_Nm": float(peak.max()),
               "peak_over_u_max": float(peak.max() / motor.U_MAX), "rms_u_ref_Nm": float(np.sqrt((u ** 2).mean())),
               "max_abs_psi_dot_rad_s": float(np.abs(ref["omega"]).max()), "generator": " ".join(cmd[1:]),
               "generator_output": gen_log.strip(), "figure": pdf}
    common.write_json(os.path.join(run, "summary.json"), common.run_metadata({"result": summary}))
    common.write_json(os.path.join(args.out, "fig_reference_torques.json"), summary)
    print(f"{pdf}: {args.shape} ({args.heading}), {t[-1]:.1f} s, peak |u_ref| {peak.max() * 1e3:.2f} mN m "
          f"({peak.max() / motor.U_MAX * 100:.2f} % of u_max), per wheel {np.round(peak * 1e3, 2)} mN m")


if __name__ == "__main__":
    main()
