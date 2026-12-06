"""Handoff 4, Step 9.3: assembles results/thesis/06_evaluation/REPORT_evaluation.md from the hand-written text in
experiments/thesis/report_evaluation_template.md (commands, observations) and the script-generated material:
  {{TABLES <sub>}}   the tables.md of results/thesis/06_evaluation/<sub>/ (without its first heading line)
  {{INCLUDE <sub>/<file>}}  another markdown file of a step folder, the same way
  {{SUMMARY}}        the controller x criterion summary table, computed here from the steps' CSVs
  {{FILES}}          the list of files in results/thesis/06_evaluation/
so that every table in the report is exactly what the step scripts wrote, and every number in the observations can be
found in one of them.

    python experiments/thesis/t6_report.py
"""
import csv
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import evalcore as ec  # noqa: E402

TEMPLATE = os.path.join(os.path.dirname(__file__), "report_evaluation_template.md")
OUT = os.path.join(ec.OUT, "REPORT_evaluation.md")


def rows(sub, name):
    with open(os.path.join(ec.OUT, sub, name)) as f:
        return list(csv.DictReader(f))


def summary():
    """controller x criterion; every value from a step CSV (file named in the column notes)."""
    ctls = [c for c, _ in ec.CTLS]
    rec = rows("step2_recovery", "fig_a_settling_vs_heading.csv")
    err = rows("step3_accuracy", "errors_by_type.csv")
    eff = rows("step3_accuracy", "effort.csv")
    rob = rows("step4_robustness", "fig_robustness.csv")
    slope = rows("step4_robustness", "mass_slope.csv")
    tim = {r["controller"]: r for r in rows("step6_timing", "compute_time.csv")}
    n_type = {ec.TYPE_EN[t]: len(v) for t, v in ec.TYPES.items()}
    out = []
    for c in ctls:
        cells = []
        for d in ec.DISTANCES:
            R = [r for r in rec if r["controller"] == c and int(r["distance_cm"]) == d]
            n = sum(int(r["n_settled"]) for r in R)
            tot = sum(int(r["n_paths"]) for r in R)
            s = sum(float(r["settling_time_mean_s"]) * int(r["n_settled"]) for r in R if int(r["n_settled"]))
            cells.append(f"{s / n:.2f} ({n}/{tot})" if n else f"– (0/{tot})")
        nom = next(r for r in rob if r["controller"] == c and r["parameter"] == "mass" and float(r["value"]) == 1.0)
        cells += [f"{float(nom['position_rmse_mm']):.2f}", f"{float(nom['lag_rmse_mm']):.2f}"]
        H = [r for r in err if r["controller"] == c and r["series"] == "head" and abs(float(r["speed_mps"]) - 0.10) < 1e-9]
        cells.append(f"{sum(float(r['rmse']) * n_type[r['path_type']] for r in H) / sum(n_type.values()):.3f}")
        e = next(r for r in eff if r["controller"] == c and abs(float(r["speed_mps"]) - 0.10) < 1e-9)
        cells += [f"{float(e['u_rms_mNm']):.2f}", f"{float(e['du_rms_mNm']):.2f}"]
        sl = next(r for r in slope if r["controller"] == c and r["series"] == "pos")
        cells.append(f"{float(sl['slope_mm_per_unit_mass_scale']):+.2f}")
        t = tim.get(c)
        cells.append(f"{float(t['compute_ms_mean']):.2f} / {float(t['compute_ms_max']):.2f}" if t else "– (not timed)")
        out.append(f"| {ec.LABEL[c]} | " + " | ".join(cells) + " |")
    head = ["| controller | recovery 30 cm: settling [s] (settled) | recovery 100 cm: settling [s] (settled) | "
            "position RMSE 0.10 m/s [mm] | lag RMSE 0.10 m/s [mm] | heading RMSE 0.10 m/s [°] | RMS torque 0.10 m/s "
            "[mN m] | Δu RMS 0.10 m/s [mN m] | slope of position RMSE vs mass scale [mm / unit] | compute time mean / max "
            "[ms] |", "|---|---|---|---|---|---|---|---|---|---|"]
    notes = ["", "Sources: recovery = step2_recovery/fig_a_settling_vs_heading.csv (mean over all settled runs of the four "
             "heading errors × six paths, settled / 24); position and lag RMSE = step4_robustness/fig_robustness.csv "
             "(nominal, mean over the ten paths, seed 0); heading RMSE = step3_accuracy/errors_by_type.csv (type means "
             "weighted by the number of paths, 4 / 3 / 3); torque = step3_accuracy/effort.csv; slope = "
             "step4_robustness/mass_slope.csv; compute time = step6_timing/compute_time.csv (dedicated runs, one at a "
             "time)."]
    return "\n".join(head + out + notes)


def files():
    L = []
    for root, dirs, fs in os.walk(ec.OUT):
        dirs.sort()
        for f in sorted(fs):
            L.append("- `" + os.path.relpath(os.path.join(root, f), ec.OUT) + "`")
    return "\n".join(L)


def tables(sub, name="tables.md"):
    with open(os.path.join(ec.OUT, sub, name)) as f:
        lines = f.read().rstrip("\n").split("\n")
    if lines and lines[0].startswith("# "):
        lines = lines[1:]
    # demote the step files' "## x" headings below the report's section level
    return "\n".join(("#" + ln) if ln.startswith("## ") else ln for ln in lines).strip("\n")


def main():
    with open(TEMPLATE) as f:
        text = f.read()
    text = re.sub(r"\{\{TABLES ([\w/]+)\}\}", lambda m: tables(m.group(1)), text)
    text = re.sub(r"\{\{INCLUDE ([\w/]+)/([\w.]+)\}\}", lambda m: tables(m.group(1), m.group(2)), text)
    text = text.replace("{{SUMMARY}}", summary())
    # the file list last (it includes REPORT_evaluation.md itself)
    with open(OUT, "w") as f:
        f.write(text)
    with open(OUT, "w") as f:
        f.write(text.replace("{{FILES}}", files()))
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
