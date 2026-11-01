"""Initial-error grid with large heading errors (logs/runs/tune_mpc_bo_turn.sh): per start (30 cm sideways + a heading
error) and controller, over the test sets' paths: the settling time (metrics.settling_time: position error < 1 cm and
heading error < 2 deg for 2 s), how many runs never settle, the position error RMS from then on, the lost runs, and for
the MPCs the largest step computation time and the share of the steps without a solution (fallback / stopped), for
the NMPC also of the steps that hit its iteration or time cap (status 3, the last iterate applied).

    python scripts/tools/report_turn_grid.py --controllers "mpc_bryson=MPC, Bryson" "rl_turn_seed0=RL" --out table.md
"""

import argparse
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import metrics  # noqa: E402

ANGLES = (0, 30, 70, 90, 120, 150, 175, 180)
SETS = ("test_shapes", "test_dynamic_slow", "test_corners_slow")


def row(eval_dir, ctl, deg):
    ts, after, lost, cmax, fb, nc, n = [], [], 0, [], [], [], 0
    for s in SETS:
        for f in sorted(glob.glob(os.path.join(eval_dir, f"{ctl}_y30_psi{deg:03d}", s, "*.csv"))):
            lg = metrics.load_log(f)
            n += 1
            lost += int(lg["failed"].max() > 0)
            t, rms, _ = metrics.settling_time(lg)
            if not np.isnan(t):
                ts.append(t)
                after.append(1e3 * rms)
            if "status" in lg:
                cmax.append(lg["compute_ms"].max())
                fb.append(100 * np.isin(lg["status"], metrics.FAILED_STATUS).mean())
                if "iterations" in lg:  # the NMPC's log
                    nc.append(100 * (lg["status"] == 3).mean())
    if n == 0:
        return "– | – | – | – | – | – | –"
    mpc = (f"{max(cmax):.1f} | {np.mean(fb):.2f} | " + (f"{np.mean(nc):.2f}" if nc else "–")) if cmax else "– | – | –"
    if not ts:
        return f"– | {n} / {n} | – | {lost} | {mpc}"
    return f"{np.mean(ts):.2f} / {max(ts):.2f} | {n - len(ts)} / {n} | {np.mean(after):.2f} | {lost} | {mpc}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--eval_dir", default="logs/eval")
    ap.add_argument("--controllers", nargs="+", required=True, metavar="DIR=LABEL")
    ap.add_argument("--out", default=None)
    ap.add_argument("--note", default="", help="a sentence after the description, e.g. the runs' noise")
    args = ap.parse_args()
    lines = ["# Nagy irányhibás indulás: 30 cm oldalirányban + irányhiba", "",
             "`logs/runs/tune_mpc_bo_turn.sh`, a " + ", ".join(SETS) + " pályái (0.1 m/s). Beállás: a pozícióhiba 1 cm, "
             "az irányhiba 2° alatt legalább 2 s-ig (metrics.settling_time); átlag / max a beállt futásokon. 'Utána "
             "RMS': a pozícióhiba RMS-e a beállástól a mozgás végéig. Számítás max: a legnagyobb lépésidő (párhuzamos "
             "futások mellett, csak tájékoztató); fallback: a megoldás nélküli lépések aránya; nem konvergált: az NMPC "
             "iteráció- vagy időkorlátnál megállt lépései (az utolsó iterált megy ki)."
             + (" " + args.note if args.note else ""), "",
             "| irányhiba | irányító | beállás átlag / max [s] | nem állt be | utána RMS [mm] | elveszett | "
             "számítás max [ms] | fallback [% lépés] | nem konvergált [% lépés] |", "|---|---|---|---|---|---|---|---|---|"]
    for deg in ANGLES:
        for c in args.controllers:
            ctl, label = c.split("=", 1)
            lines.append(f"| {deg}° | {label} | {row(args.eval_dir, ctl, deg)} |")
    text = "\n".join(lines) + "\n"
    print(text)
    if args.out:
        with open(args.out, "w") as f:
            f.write(text)


if __name__ == "__main__":
    main()
