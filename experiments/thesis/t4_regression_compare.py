"""Handoff 2, T4: compare the rerun NMPC lanes (run_t4_regression.sh, current code, no new option) with the stored
Task 3b logs, all columns except timing (compute_ms, qp_ms).

For every path: identical (bit for bit) or not; if not, the first differing step and whether the NMPC's wall-clock /
iteration cap was hit (status 3 / acados_status 2 or 7 / different iteration count) at or before that step in either
run, i.e. whether the differences come only from the time budget.

    python experiments/thesis/t4_regression_compare.py --new results/thesis/04_ofnmpc/t4_regression/<id>
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402

OLD = {"nmpc_fixed": os.path.join(common.RESULTS, "03_model_validation", "closed_loop_logs", "20261205_092015",
                                  "nmpc_fixed"),
       "nmpc_tangent": os.path.join(common.RESULTS, "03_model_validation", "closed_loop_logs",
                                    "20261205_095622_aligned", "nmpc_tangent")}
TIMING = ("compute_ms", "qp_ms")


def compare(f_old, f_new):
    a = np.genfromtxt(f_old, delimiter=",", names=True)
    b = np.genfromtxt(f_new, delimiter=",", names=True)
    cols = [c for c in a.dtype.names if c not in TIMING]
    r = {"rows_old": len(a), "rows_new": len(b)}
    n = min(len(a), len(b))
    diff = {c: float(np.nanmax(np.abs(a[c][:n] - b[c][:n]))) if n else np.nan for c in cols}
    r["max_abs_diff"] = {c: v for c, v in diff.items() if v > 0}
    r["identical"] = len(a) == len(b) and not r["max_abs_diff"]
    if not r["identical"]:
        rowdiff = np.zeros(n, dtype=bool)
        for c in cols:
            rowdiff |= ~np.isclose(a[c][:n], b[c][:n], rtol=0, atol=0, equal_nan=True)
        k = int(np.argmax(rowdiff)) if rowdiff.any() else n
        r["first_diff_step"] = k
        r["first_diff_t"] = float(a["t"][k]) if k < n else None
        cap = lambda x: (x["status"] == 3) | np.isin(x["acados_status"], (2, 7))
        r["capped_steps_old"] = int(cap(a).sum())
        r["capped_steps_new"] = int(cap(b).sum())
        r["first_cap_step_old"] = int(np.argmax(cap(a))) if cap(a).any() else None
        r["first_cap_step_new"] = int(np.argmax(cap(b))) if cap(b).any() else None
        it = a["iterations"][:n] != b["iterations"][:n]
        st = a["status"][:n] != b["status"][:n]
        r["steps_iterations_differ"] = int(it.sum())
        r["steps_status_differ"] = int(st.sum())
        # the solver-side columns at the first differing step
        r["at_first_diff"] = {c: [float(a[c][k]), float(b[c][k])] for c in ("status", "iterations", "acados_status",
                                                                            "kkt") if k < n}
        first_cap = min([s for s in (r["first_cap_step_old"], r["first_cap_step_new"]) if s is not None], default=None)
        state_cols = ("x", "y", "yaw", "vx", "vy", "wz", "u_0", "u_1", "u_2", "u_3")
        r["state_or_torque_diff_before_any_cap"] = bool(first_cap is None or any(
            np.any(a[c][:min(first_cap, n)] != b[c][:min(first_cap, n)]) for c in state_cols))
        r["explained_by_time_budget"] = bool(first_cap is not None and k >= first_cap
                                             and not r["state_or_torque_diff_before_any_cap"])
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--new", required=True)
    args = ap.parse_args()
    res = {}
    for lane, old in OLD.items():
        for f in sorted(glob.glob(os.path.join(args.new, lane, "*.csv"))):
            key = f"{lane}/{os.path.basename(f)}"
            res[key] = compare(os.path.join(old, os.path.basename(f)), f)
    out = os.path.join(common.RESULTS, "04_ofnmpc", "t4_regression.json")
    with open(out, "w") as fh:
        json.dump({"new": args.new, "old": OLD, "paths": res}, fh, indent=2)
    for k, r in res.items():
        if r["identical"]:
            print(f"{k:45s} IDENTICAL ({r['rows_new']} rows)")
        else:
            print(f"{k:45s} differs from step {r['first_diff_step']} (t = {r['first_diff_t']}); capped old/new "
                  f"{r['capped_steps_old']}/{r['capped_steps_new']}, first cap {r['first_cap_step_old']}/"
                  f"{r['first_cap_step_new']}; iterations differ in {r['steps_iterations_differ']} steps; explained by "
                  f"time budget: {r['explained_by_time_budget']}; max |diff| x {r['max_abs_diff'].get('x', 0):.2e} m,"
                  f" u_0 {r['max_abs_diff'].get('u_0', 0):.2e} N m")
    print("->", out)


if __name__ == "__main__":
    main()
