"""Handoff 4, Step 0b: compare the reproduction runs (logs/eval/thesis_repro) with the stored TDK logs.

Per controller x scenario (recovery 100 cm / 135 deg, accuracy 0.10 m/s) and per path CSV: the number of rows and the
maximum absolute difference of every column except the timing columns (compute_ms, qp_ms), grouped as pose (x, y,
yaw, vx, vy, wz), reference, torques (u_*, tau_*), wheel speeds (w_*), solver (status, iterations, ...). Then the
report-level metrics with the TDK report code itself: recovery (report_recovery.runs: settling time, position /
heading settling, move-away distance) and accuracy (report_accuracy.load: RMSE / std / max per path and series), TDK vs
re-run, relative difference.

    python experiments/thesis/t6_step0b_compare.py -> results/thesis/06_evaluation/step0/repro_columns.csv,
        repro_metrics.csv, repro_summary.md
"""
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402

sys.path.insert(0, os.path.join(common.ROOT, "scripts", "tools"))
import report_accuracy as ra  # noqa: E402
import report_recovery as rr  # noqa: E402

OUT = os.path.join(common.RESULTS, "06_evaluation", "step0")
REPRO = os.path.join(common.ROOT, "logs", "eval", "thesis_repro")
TDK = {"recovery": os.path.join(common.ROOT, "logs", "eval", "final_recovery"),
       "accuracy": os.path.join(common.ROOT, "logs", "eval", "final_accuracy")}
CASES = (("recovery", "y100_psi135"), ("accuracy", "s100"))
CTLS = ("ltv", "nmpc", "rl")
TIMING = ("compute_ms", "qp_ms")


def group(c):
    if c in ("x", "y", "yaw", "vx", "vy", "wz"):
        return "pose"
    if c.endswith("_ref"):
        return "reference"
    if c.startswith(("u_", "tau_")):
        return "torque"
    if c.startswith("w_"):
        return "wheel_speed"
    if c in ("t", "failed"):
        return c
    return "solver"


def main():
    os.makedirs(OUT, exist_ok=True)
    link = os.path.join(REPRO, "refs_s100")
    if not os.path.exists(link):
        os.symlink(os.path.join(TDK["accuracy"], "refs_s100"), link)
    col_rows, summ = [], {}
    for scen, case in CASES:
        for c in CTLS:
            a_dir, b_dir = os.path.join(TDK[scen], f"{c}_{case}"), os.path.join(REPRO, f"{c}_{case}")
            files = sorted(glob.glob(os.path.join(a_dir, "*.csv")))
            gmax = {}
            for f in files:
                name = os.path.basename(f)
                A = np.genfromtxt(f, delimiter=",", names=True)
                B = np.genfromtxt(os.path.join(b_dir, name), delimiter=",", names=True)
                assert A.dtype.names == B.dtype.names, (f, "columns differ")
                n = min(len(A), len(B))
                for col in A.dtype.names:
                    if col in TIMING:
                        continue
                    a, b = A[col][:n], B[col][:n]
                    both_nan = np.isnan(a) & np.isnan(b)
                    d = np.where(both_nan, 0.0, np.abs(a - b))
                    dmax = float(np.nanmax(d)) if np.any(~np.isnan(d)) else 0.0
                    if np.any(np.isnan(d)):           # NaN in one only
                        dmax = float("inf")
                    col_rows.append((scen, c, name[:-4], col, len(A), len(B), dmax))
                    g = group(col)
                    gmax[g] = max(gmax.get(g, 0.0), dmax)
                gmax["rows_equal"] = gmax.get("rows_equal", True) and len(A) == len(B)
            summ[(scen, c)] = (len(files), gmax)
    with open(os.path.join(OUT, "repro_columns.csv"), "w") as f:
        f.write("scenario,controller,path,column,rows_tdk,rows_rerun,max_abs_diff\n")
        for r in col_rows:
            f.write(",".join(map(str, r[:-1])) + f",{r[-1]:.6g}\n")

    # report-level metrics with the TDK report code
    met = []
    for c in CTLS:
        A, B = rr.runs(TDK["recovery"], c, 100, 135), rr.runs(REPRO, c, 100, 135)
        names = [os.path.basename(f)[:-4] for f in sorted(glob.glob(os.path.join(TDK["recovery"], f"{c}_y100_psi135",
                                                                                 "*.csv")))]
        for n, x, y in zip(names, A, B):
            for k, unit in (("ts", "s"), ("t_pos", "s"), ("t_psi", "s"), ("away", "mm")):
                met.append(("recovery", c, n, f"{k} [{unit}]", x[k], y[k]))
        A, B = ra.load(TDK["accuracy"], c, "100", 1.0), ra.load(REPRO, c, "100", 1.0)
        for n in A["paths"]:
            for k, unit in (("pos", "mm"), ("lag", "mm"), ("dev", "mm"), ("vel", "mm/s"), ("head", "deg"),
                            ("yaw", "deg/s")):
                for j, s in enumerate(("rmse", "std", "max")):
                    met.append(("accuracy", c, n, f"{k}_{s} [{unit}]", A["paths"][n][k][j], B["paths"][n][k][j]))
        met.append(("accuracy", c, "all", "u_abs_mean [N m]", float(A["u"].mean()), float(B["u"].mean())))
    with open(os.path.join(OUT, "repro_metrics.csv"), "w") as f:
        f.write("scenario,controller,path,metric,tdk,rerun,rel_diff_pct\n")
        for s, c, n, k, x, y in met:
            rel = 0.0 if (x == y or (np.isnan(x) and np.isnan(y))) else 100 * abs(y - x) / max(abs(x), 1e-12)
            f.write(f"{s},{c},{n},{k},{x:.9g},{y:.9g},{rel:.6g}\n")

    L = ["| scenario | controller | CSVs | rows equal | max abs diff: pose | reference | torque | wheel speed | solver "
         "| t / failed | max rel. diff of the report metrics |", "|---|---|---|---|---|---|---|---|---|---|---|"]
    for (scen, c), (nf, g) in summ.items():
        rels = [100 * abs(y - x) / max(abs(x), 1e-12) for s, cc, n, k, x, y in met if s == scen and cc == c
                and np.isfinite(x) and np.isfinite(y)]
        nan_mismatch = sum(np.isfinite(x) != np.isfinite(y) for s, cc, n, k, x, y in met if s == scen and cc == c)
        L.append(f"| {scen} | {c} | {nf} | {g['rows_equal']} | {g.get('pose', 0):.3g} | {g.get('reference', 0):.3g} | "
                 f"{g.get('torque', 0):.3g} | {g.get('wheel_speed', 0):.3g} | {g.get('solver', 0):.3g} | "
                 f"{max(g.get('t', 0), g.get('failed', 0)):.3g} | {max(rels) if rels else 0:.4g} %"
                 + (f" ({nan_mismatch} settled/unsettled mismatches)" if nan_mismatch else "") + " |")
    with open(os.path.join(OUT, "repro_summary.md"), "w") as f:
        f.write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
