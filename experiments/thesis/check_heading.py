"""Body-frame direction of travel of reference tables (follow-up 1): beta = atan2(v_eta, v_xi) from the table's vx, vy
columns (body-frame velocities of the reference: eval_tracking.py rotates them by theta into the world frame), over the
samples where the reference moves (|v| > --v_min). Tangent heading in the thesis sense (Sec. 3.6) means beta = 0
throughout.

    python experiments/thesis/check_heading.py <table.csv> [...] [--json out.json]
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402


def beta_stats(path, v_min=1e-3):
    t = common.load_table(path)
    v = np.hypot(t["vx"], t["vy"])
    m = v > v_min
    beta = np.degrees(np.arctan2(t["vy"][m], t["vx"][m]))
    return {"file": path, "n": int(m.sum()), "beta_mean_deg": float(beta.mean()), "beta_min_deg": float(beta.min()),
            "beta_max_deg": float(beta.max()), "beta_absmax_deg": float(np.abs(beta).max()),
            "beta_rms_deg": float(np.sqrt(np.mean(beta ** 2))), "theta0_deg": float(np.degrees(t["theta"][0])),
            "psi_dot_absmax_rad_s": float(np.abs(t["omega"]).max())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tables", nargs="+")
    ap.add_argument("--v_min", type=float, default=1e-3)
    ap.add_argument("--json", default=None)
    args = ap.parse_args()
    rows = [beta_stats(f, args.v_min) for f in args.tables]
    for r in rows:
        print(f"{os.path.relpath(r['file'], common.ROOT):95s} beta mean {r['beta_mean_deg']:8.3f} min "
              f"{r['beta_min_deg']:8.3f} max {r['beta_max_deg']:8.3f} |max| {r['beta_absmax_deg']:7.3f} deg, "
              f"theta0 {r['theta0_deg']:.2f} deg")
    if args.json:
        with open(args.json, "w") as f:
            json.dump(rows, f, indent=2)


if __name__ == "__main__":
    main()
