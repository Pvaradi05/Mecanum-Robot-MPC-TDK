"""Per path type (smooth, sharp corners, high curvature; the 0.1 m/s test sets) and controller: the mean and the largest
position error, the velocity, yaw-rate and heading errors, the torque and the wheel-speed excess, averaged over the
type's paths (the largest: over them). Window: metrics.window (to the end of the reference motion); with
--after_settling (runs from an initial error) from the settling time on (metrics.settling_time: 1 cm, 2 deg, 2 s),
the runs that never settle counted apart.

    python scripts/tools/report_path_types.py --controllers "mpc_bo=MPC, BO" "rl_sharp_seed0=RL" --out table.md
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import metrics  # noqa: E402
from report_mpc_ablation import pos_error  # noqa: E402

TYPES = (("sima", ("test_shapes/circle", "test_shapes/figure8", "test_shapes/rounded_square", "test_corners_slow/smooth")),
         ("éles sarkú", ("test_shapes/sharp_square", "test_corners_slow/sharp_square", "test_corners_slow/straight_turn")),
         ("nagy görbületű", ("test_dynamic_slow/circle_small", "test_dynamic_slow/rose", "test_dynamic_slow/slalom")))


def type_row(eval_dir, ctl, paths, after_settling=False):
    r = {k: [] for k in ("pm", "px", "v", "w", "h", "tq", "ov", "lost", "ts")}
    for p in paths:
        lg = metrics.load_log(os.path.join(eval_dir, ctl, p + ".csv"))
        ts = metrics.settling_time(lg)[0] if after_settling else 0.0
        if np.isnan(ts):
            r["lost"].append(lg["failed"].max() > 0)
            continue
        r["ts"].append(ts)
        w, m = metrics.window(lg, ts), metrics.run_metrics(lg, skip=ts)
        e = 1e3 * pos_error(lg)[w]
        r["pm"].append(e.mean())
        r["px"].append(e.max())
        r["v"].append(1e3 * m["vel_rmse_mps"])
        r["w"].append(np.degrees(m["yaw_rate_rmse_rad_s"]))
        r["h"].append(np.degrees(m["heading_rmse_rad"]))
        r["tq"].append(1e3 * m["torque_rms_Nm"])
        r["ov"].append(100 * m["omega_exceed_share"])
        r["lost"].append(m["failed"])
    settle = (f"{np.mean(r['ts']):.2f} / {max(r['ts']):.2f} | {len(paths) - len(r['ts'])} | " if r["ts"] else "– | "
              f"{len(paths)} | ") if after_settling else ""
    if not r["pm"]:
        return settle + "– | – | – | – | – | – | " + f"{int(sum(r['lost']))}"
    return settle + (f"{np.mean(r['pm']):.2f} / {max(r['px']):.1f} | {np.mean(r['v']):.1f} | {np.mean(r['w']):.1f} | "
                     f"{np.mean(r['h']):.2f} | {np.mean(r['tq']):.1f} | {np.mean(r['ov']):.0f} | {int(sum(r['lost']))}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--eval_dir", default="logs/eval")
    ap.add_argument("--controllers", nargs="+", required=True, metavar="DIR=LABEL")
    ap.add_argument("--title", default="Pályatípusonként")
    ap.add_argument("--out", default=None)
    ap.add_argument("--after_settling", action="store_true", help="the metrics from the settling time on")
    args = ap.parse_args()
    a = args.after_settling
    lines = [f"### {args.title}", "", "| típus | irányító | " + ("beállás átlag / max [s] | nem állt be | " if a else "")
             + "pozíció átlag / max [mm] | sebesség RMS [mm/s] | ψ̇ RMS [°/s] | "
             "irány RMS [°] | nyomaték RMS [mNm] | kerék > 8.06 rad/s [% lépés] | elveszett |",
             "|---|---|---|---|---|---|---|---|---|" + ("---|---|" if a else "")]
    for name, paths in TYPES:
        for c in args.controllers:
            ctl, label = c.split("=", 1)
            lines.append(f"| {name} | {label} | {type_row(args.eval_dir, ctl, paths, a)} |")
    lines += ["", "Átlag: a típus pályáinak átlaga (pozíció: a pályánkénti átlagos hiba átlaga), max: a legnagyobb a "
              "pályák közül. Ablak: a referencia mozgásának végéig (metrics.py)"
              + ("; a beállástól (1 cm és 2° alatt legalább 2 s; metrics.settling_time), a be nem állt futások nélkül."
                 if a else "."), ""]
    text = "\n".join(lines)
    print(text)
    if args.out:
        with open(args.out, "a" if os.path.exists(args.out) else "w") as f:
            f.write(text + "\n")


if __name__ == "__main__":
    main()
