"""Handoff 4, Step 0c (and the budget/cap report of every later NMPC/OF-NMPC lane): solver-cap audit of eval logs.

Per lane folder (one scenario: a recovery start, an accuracy speed, a robustness case) and over its CSVs (one per path):
the fraction of control steps whose solve ended by the wall-clock budget (acados status 7, ACADOS_TIMEOUT: the 40 ms
`timeout_max_time` of mpc/nmpc.py), by the SQP iteration cap (acados status 2, ACADOS_MAXITER, 10 iterations), by a
minimum step (3), or failed (status FALLBACK/STOPPED), and the maximum compute_ms (the controller's whole step,
info["step_ms"]) and qp_ms (acados time_tot). Every logged control step counts.

    python experiments/thesis/t6_step0c_budget.py --glob 'logs/eval/final_*/nmpc_*' --out step0/budget_tdk_nmpc
"""
import argparse
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402

OUT = os.path.join(common.RESULTS, "06_evaluation")


def lane_stats(d):
    acs, it, cms, qms, st = [], [], [], [], []
    n_files = 0
    for f in sorted(glob.glob(os.path.join(d, "*.csv"))):
        a = np.genfromtxt(f, delimiter=",", names=True)
        if "acados_status" not in a.dtype.names:
            return None
        n_files += 1
        acs.append(a["acados_status"]), it.append(a["iterations"]), cms.append(a["compute_ms"])
        qms.append(a["qp_ms"]), st.append(a["status"])
    if not n_files:
        return None
    acs, it, cms, qms, st = (np.concatenate(v) for v in (acs, it, cms, qms, st))
    n = len(acs)
    return {"n_csv": n_files, "steps": n, "budget_hits": int((acs == 7).sum()), "iter_cap_hits": int((acs == 2).sum()),
            "minstep": int((acs == 3).sum()), "failed_steps": int(np.isin(st, (1, 2)).sum()),
            "budget_frac_pct": 100 * float((acs == 7).mean()), "iter_cap_frac_pct": 100 * float((acs == 2).mean()),
            "compute_ms_mean": float(cms.mean()), "compute_ms_p99": float(np.percentile(cms, 99)),
            "compute_ms_max": float(cms.max()), "qp_ms_max": float(np.nanmax(qms)),
            "iterations_mean": float(it.mean())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--glob", nargs="+", required=True, help="lane folders (glob patterns, relative to the repo root)")
    ap.add_argument("--out", required=True, help="output stem under results/thesis/06_evaluation/")
    args = ap.parse_args()
    dirs = sorted({d for g in args.glob for d in glob.glob(os.path.join(common.ROOT, g)) if os.path.isdir(d)})
    rows = []
    for d in dirs:
        s = lane_stats(d)
        if s is None:
            continue
        rel = os.path.relpath(d, common.ROOT)
        rows.append({"lane": rel, **s})
    os.makedirs(os.path.dirname(os.path.join(OUT, args.out)), exist_ok=True)
    cols = ["lane", "n_csv", "steps", "budget_hits", "budget_frac_pct", "iter_cap_hits", "iter_cap_frac_pct", "minstep",
            "failed_steps", "iterations_mean", "compute_ms_mean", "compute_ms_p99", "compute_ms_max", "qp_ms_max"]
    with open(os.path.join(OUT, args.out + ".csv"), "w") as f:
        f.write(",".join(cols) + "\n")
        for r in rows:
            f.write(",".join(str(r[c]) if isinstance(r[c], (str, int)) else f"{r[c]:.6g}" for c in cols) + "\n")
    tot = {k: sum(r[k] for r in rows) for k in ("steps", "budget_hits", "iter_cap_hits", "minstep", "failed_steps")}
    L = ["| lane | CSVs | steps | budget hits (40 ms) | iteration-cap hits (10) | min-step | failed | mean iterations | "
         "compute_ms mean / p99 / max | qp_ms max |", "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        L.append(f"| {r['lane']} | {r['n_csv']} | {r['steps']} | {r['budget_hits']} ({r['budget_frac_pct']:.3f} %) | "
                 f"{r['iter_cap_hits']} ({r['iter_cap_frac_pct']:.2f} %) | {r['minstep']} | {r['failed_steps']} | "
                 f"{r['iterations_mean']:.2f} | {r['compute_ms_mean']:.1f} / {r['compute_ms_p99']:.1f} / "
                 f"{r['compute_ms_max']:.1f} | {r['qp_ms_max']:.1f} |")
    if rows:
        L.append(f"| **all** | {sum(r['n_csv'] for r in rows)} | {tot['steps']} | {tot['budget_hits']} "
                 f"({100 * tot['budget_hits'] / tot['steps']:.3f} %) | {tot['iter_cap_hits']} "
                 f"({100 * tot['iter_cap_hits'] / tot['steps']:.2f} %) | {tot['minstep']} | {tot['failed_steps']} | | "
                 f"max {max(r['compute_ms_max'] for r in rows):.1f} | {max(r['qp_ms_max'] for r in rows):.1f} |")
    with open(os.path.join(OUT, args.out + ".md"), "w") as f:
        f.write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
