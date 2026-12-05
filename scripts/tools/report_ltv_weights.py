"""How much does the LTV-MPC with the NMPC's weights differ from the LTV-MPC with its own (2026-11-18, the question of the
~315x larger q_omega)? From existing runs only, no simulation:
  * the tuning objective: trial 48 (the LTV-MPC's best, its final weights) and trial 49 (= the NMPC's final weights) of
    logs/tune_mpc/bo_bryson_noise (closed-loop Bryson index per start, the tuning paths);
  * tracking: final evaluation 2 (logs/eval/final_accuracy, lanes ltv and ltv_nmpcw), the mean of the ten test paths'
    RMSE with the metrics of tools/report_accuracy.py, and the torques;
  * recovery: final evaluation 1 (logs/eval/final_recovery): settling time (metrics.settling_time: 1 cm and 5 deg held
    for 2 s) averaged over the settled paths, their number, and the largest excursion beyond the initial distance;
  * model error: final evaluation 3 (logs/eval/final_robustness_table.md, its cells).
The NMPC is in the table as the reference (the same weights, nonlinear model). Figure: Hungarian labels, as the
presentation's slides.

    python scripts/tools/report_ltv_weights.py --out logs/eval/ltv_weights_table.md --fig logs/eval/ltv_weights
"""

import argparse
import glob
import json
import os
import re
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
import metrics  # noqa: E402
import report_accuracy as ra  # noqa: E402
import tune_mpc_bo as bo  # noqa: E402

CTLS = [("ltv", "LTV-MPC, saját súlyok"), ("ltv_nmpcw", "LTV-MPC, NMPC-súlyok"), ("nmpc", "NMPC (viszonyítás)")]
FIG = {"ltv": ("+", "LTV-MPC, saját súlyok"), "ltv_nmpcw": ("o", "LTV-MPC, NMPC-súlyok")}
ANGLES = (45, 90, 135, 170)
DISTS = (30, 100)


def tuning(trials_path):
    t = [json.loads(line) for line in open(trials_path)]
    out = {}
    for name, k in (("ltv", 48), ("ltv_nmpcw", 49)):
        runs = t[k]["runs"]
        out[name] = dict(J=bo.objective(t[k], None), Q=t[k]["weights"]["Q"],
                         starts={s: np.mean([m["bryson"] for m in r.values()]) for s, r in runs.items()},
                         rmse=np.mean([m["rmse_mm"] for m in runs["track"].values()]))
    return out


def accuracy(eval_dir):
    out = {}
    for c, _ in CTLS:
        for sp, v in ra.SPEEDS:
            d = ra.load(eval_dir, c, sp, 1.0)
            out[(c, v)] = dict({k: np.mean([d["paths"][p][k][0] for p in d["paths"]]) for k in
                                ("pos", "lag", "dev", "head", "yaw")},
                               u50=1e3 * np.median(d["u"]), u99=1e3 * np.percentile(d["u"], 99), n=len(d["paths"]))
    return out


def recovery(eval_dir):
    out = {}
    for c, _ in CTLS:
        for dcm in DISTS:
            for a in ANGLES:
                ts, away, n = [], [], 0
                for f in sorted(glob.glob(os.path.join(eval_dir, f"{c}_y{dcm:03d}_psi{a:03d}", "*.csv"))):
                    lg = metrics.load_log(f)
                    n += 1
                    e = np.hypot(lg["x"] - lg["x_ref"], lg["y"] - lg["y_ref"])
                    away.append(1e3 * max(e.max() - e[0], 0.0))
                    t = metrics.settling_time(lg, 0.01, np.radians(5.0), 2.0)[0]
                    if np.isfinite(t) and lg["failed"].max() < 0.5:
                        ts.append(t)
                out[(c, dcm, a)] = dict(t=np.mean(ts) if ts else np.nan, ok=len(ts), n=n, away=max(away))
    return out


def robustness(md):
    """{(section, value): {column: rmse}} from the table cells 'rmse / max'."""
    out, sec, cols = {}, None, None
    for line in open(md):
        if line.startswith("## "):
            sec = line[3:].strip()
        elif line.startswith("| ") and "---" not in line:
            cells = [x.strip() for x in line.strip().strip("|").split("|")]
            if cols is None or not re.match(r"^[0-9.]+$", cells[0]):
                cols = cells[1:]
                continue
            out[(sec, float(cells[0]))] = {col: float(x.split("/")[0]) for col, x in zip(cols, cells[1:])}
    return out


def pct(a, b):
    return f"{100 * (b - a) / a:+.1f} %" if np.isfinite(a) and np.isfinite(b) and a else "–"


def table(tun, acc, rec, rob, path):
    L = ["# Az LTV-MPC az NMPC súlyaival vs. a saját súlyaival", "",
         "Csak meglévő futásokból (`tools/report_ltv_weights.py`). Saját súlyok: a Bryson-indexes BO legjobbja (#48); "
         "NMPC-súlyok: az NMPC BO-jának legjobbja, ami az LTV BO-jában a #49-es próba volt. Az NMPC az összevetéshez "
         "(ugyanazok a súlyok, nemlineáris modell).", "",
         "## Súlyok", "", "| | q_pos | q_ψ | q_v | q_ω | r |", "|---|---|---|---|---|---|"]
    for c, lbl in CTLS[:2]:
        q = tun[c]["Q"]
        L.append(f"| {lbl} | {q[0]:.0f} | {q[2]:.0f} | {q[3]:.1f} | {q[5]:.3g} | 400 |")
    qa, qb = tun["ltv"]["Q"], tun["ltv_nmpcw"]["Q"]
    L += [f"| arány (saját / NMPC) | {qa[0] / qb[0]:.2f} | {qa[2] / qb[2]:.0f} | {qa[3] / qb[3]:.2f} | "
          f"{qa[5] / qb[5]:.0f} | 1 |", "",
          "## 1. A hangolás célfüggvénye (a hangolópályákon, zajjal)", "",
          "Zárt hurkú Bryson-index: a pályák átlaga indulásonként, J = a három indulás mértani közepe (kisebb = jobb).", "",
          "| | J | a pályán | 30 cm + 90° | 30 cm + 150° | követési RMSE (a pályán) [mm] |", "|---|---|---|---|---|---|"]
    for c, lbl in CTLS[:2]:
        s = tun[c]["starts"]
        L.append(f"| {lbl} | {tun[c]['J']:.2f} | {s['track']:.3f} | {s['y30_psi90']:.0f} | {s['y30_psi150']:.0f} | "
                 f"{tun[c]['rmse']:.2f} |")
    a, b = tun["ltv"], tun["ltv_nmpcw"]
    L += [f"| eltérés | {pct(a['J'], b['J'])} | {pct(a['starts']['track'], b['starts']['track'])} | "
          f"{pct(a['starts']['y30_psi90'], b['starts']['y30_psi90'])} | "
          f"{pct(a['starts']['y30_psi150'], b['starts']['y30_psi150'])} | {pct(a['rmse'], b['rmse'])} |", "",
          "## 2. Követés (2. végső kiértékelés: a pályán indulva, zajjal, a 10 tesztpálya RMSE-jének átlaga)", "",
          "| sebesség | szabályzó | pozíció [mm] | lemaradás [mm] | keresztirányú [mm] | irány [°] | ψ̇ [°/s] | "
          "nyomaték medián / 99. pc [mNm] |", "|---|---|---|---|---|---|---|---|"]
    for _, v in ra.SPEEDS:
        for c, lbl in CTLS:
            d = acc[(c, v)]
            L.append(f"| {v:.2f} m/s | {lbl} | {d['pos']:.2f} | {d['lag']:.2f} | {d['dev']:.2f} | {d['head']:.3f} | "
                     f"{d['yaw']:.2f} | {d['u50']:.1f} / {d['u99']:.1f} |")
        x, y = acc[("ltv", v)], acc[("ltv_nmpcw", v)]
        L.append(f"| {v:.2f} m/s | eltérés (NMPC-súlyok vs. saját) | {pct(x['pos'], y['pos'])} | {pct(x['lag'], y['lag'])} "
                 f"| {pct(x['dev'], y['dev'])} | {pct(x['head'], y['head'])} | {pct(x['yaw'], y['yaw'])} | "
                 f"{pct(x['u99'], y['u99'])} (99. pc) |")
    L += ["", "## 3. Visszatérés (1. végső kiértékelés: zajjal, 0.1 m/s, a 6 pálya)", "",
          "Beállási idő: átlag a beállt pályákon (1 cm, 5°, 2 s-ig), zárójelben a beállt pályák száma; eltávolodás: "
          "a legnagyobb távolság a kezdeti fölött (a pályák maximuma).", "",
          "| kezdeti hiba | " + " | ".join(f"{lbl}: beállás, eltávolodás" for _, lbl in CTLS) + " |",
          "|---|" + "---|" * len(CTLS)]
    for dcm in DISTS:
        for ang in ANGLES:
            cells = []
            for c, _ in CTLS:
                r = rec[(c, dcm, ang)]
                ts = f"{r['t']:.2f} s" if np.isfinite(r["t"]) else "–"
                cells.append(f"{ts} ({r['ok']}/{r['n']}), {r['away']:.0f} mm")
            L.append(f"| {dcm} cm, {ang}° | " + " | ".join(cells) + " |")
    L += ["", "## 4. Modellhiba (3. végső kiértékelés: pozíció RMSE [mm], a 10 tesztpálya átlaga)", "",
          "| paraméter | LTV-MPC, saját súlyok | LTV-MPC, NMPC-súlyok | NMPC | eltérés |", "|---|---|---|---|---|"]
    for (sec, val), row in rob.items():
        own, nw, nm = row["LTV-MPC"], row["LTV-MPC (NMPC weights)"], row["NMPC"]
        L.append(f"| {sec} {val:g} | {own:.2f} | {nw:.2f} | {nm:.2f} | {pct(own, nw)} |")
    L.append("")
    with open(path, "w") as f:
        f.write("\n".join(L))


def figure(acc, rec, path):
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.labelcolor": ra.INK2,
                         "figure.facecolor": ra.SURF, "legend.frameon": False})
    color = ra.STYLE["ltv"][0]
    fig, axs = plt.subplots(2, 2, figsize=(10, 7.2))
    speeds = [v for _, v in ra.SPEEDS]

    def mark(ax, x, y, c):
        m, lbl = FIG[c]
        hollow = m == "o"
        ax.plot(x, y, ls="none", marker=m, ms=10 if hollow else 12, mew=2.4, color=color,
                mfc=ra.SURF if hollow else color, label=lbl)

    ax = axs[0, 0]
    for c in FIG:
        mark(ax, speeds, [acc[(c, v)]["pos"] for v in speeds], c)
    ax.set_title("Követés: pozícióhiba", color=ra.INK, fontsize=12, fontweight="bold")
    ax.set_xticks(speeds)
    ax.set_xticklabels([f"{v:.2f}" for v in speeds])
    ax.set_xlabel("Referenciasebesség [m/s]")
    ax.set_ylabel("RMSE [mm]")

    for ax, dcm in ((axs[0, 1], 30), (axs[1, 0], 100)):
        top = max(r["t"] for k, r in rec.items() if k[1] == dcm and np.isfinite(r["t"]) and k[0] in FIG)
        for c in FIG:
            ys = [rec[(c, dcm, a)]["t"] for a in ANGLES]
            mark(ax, ANGLES, ys, c)
            for a, y in zip(ANGLES, ys):
                r = rec[(c, dcm, a)]
                if r["ok"] < r["n"]:  # not every path settled: say so at the marker (or at the top if none did)
                    yy = y if np.isfinite(y) else 1.08 * top
                    txt = f"{r['ok']}/{r['n']} beállt" if r["ok"] else f"{r['ok']}/{r['n']}: mind elveszett"
                    if not np.isfinite(y):
                        ax.plot([a], [yy], ls="none", marker="v", ms=9, color=color)
                    ax.annotate(txt, (a, yy), xytext=(-8, 0), textcoords="offset points", ha="right", va="center",
                                color=ra.INK2, fontsize=9)
        ax.set_ylim(0, 1.2 * top)
        ax.set_title(f"Visszatérés {dcm} cm-ről: beállási idő", color=ra.INK, fontsize=12, fontweight="bold")
        ax.set_xticks(ANGLES)
        ax.set_xlim(30, 180)
        ax.set_xlabel("Kezdeti irányhiba [°]")
        ax.set_ylabel("Beállási idő [s]")

    ax = axs[1, 1]
    for c in FIG:
        mark(ax, ANGLES, [rec[(c, 100, a)]["away"] for a in ANGLES], c)
    ax.set_title("Visszatérés 100 cm-ről: eltávolodás", color=ra.INK, fontsize=12, fontweight="bold")
    ax.set_xticks(ANGLES)
    ax.set_xlim(30, 180)
    ax.set_xlabel("Kezdeti irányhiba [°]")
    ax.set_ylabel("Legnagyobb eltávolodás [mm]")
    for ax in axs.flat:
        ra.setup_axes(ax)
        lo, hi = ax.get_ylim()
        ax.set_ylim(0, max(hi, 1e-3) * (1.0 if ax in (axs[0, 1], axs[1, 0]) else 1.12))
    axs[0, 1].legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), labelcolor=ra.INK2)
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(f"{path}.{ext}", dpi=200)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials", default="logs/tune_mpc/bo_bryson_noise/trials.jsonl")
    ap.add_argument("--accuracy", default="logs/eval/final_accuracy")
    ap.add_argument("--recovery", default="logs/eval/final_recovery")
    ap.add_argument("--robustness", default="logs/eval/final_robustness_table.md")
    ap.add_argument("--out", default="logs/eval/ltv_weights_table.md")
    ap.add_argument("--fig", default="logs/eval/ltv_weights", help="figure path without extension")
    args = ap.parse_args()
    tun, acc, rec = tuning(args.trials), accuracy(args.accuracy), recovery(args.recovery)
    rob = robustness(args.robustness)
    table(tun, acc, rec, rob, args.out)
    figure(acc, rec, args.fig)
    print(f"table -> {args.out}, figure -> {args.fig}.{{png,pdf}}")


if __name__ == "__main__":
    main()
