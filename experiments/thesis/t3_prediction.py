"""Tasks 3b/3c (thesis Sec. 4.7): N-step-ahead prediction error of the model on the closed-loop logs of the existing
MPCs (run_t3b.sh, eval_tracking.py's 50 ms CSV log).

For every logged instant k (start), the model starts from the measured state z_k = from_world(x_k) (wheel speeds
reconstructed from the body velocity, as the controllers do) and is propagated with the logged applied torques
u_k, u_k+1, ... (ZOH, the controllers' RK4 map F); compared with the logged state at k + j, j = 1 .. J (J = 40 = 2 s).
  position error  |p_pred - p_meas| [mm], split into along-path lag and cross-path deviation with the direction of the
                  reference velocity at k + j (thesis Sec. 3.7 / TDK Sec. 7.2)
  heading error   wrap(psi_pred - psi_meas) [deg]
  velocity error  |(v_xi, v_eta)_pred - (v_xi, v_eta)_meas| [mm/s] (body frame of each), yaw-rate error [deg/s]
Starts: only while the reference moves (|v_ref| > 1 mm/s or |psi_dot_ref| > 0.01 rad/s at k) and k + J inside the log.
Statistics over all starts (pooled over paths; also per controller and heading mode): RMS and 95th percentile of the
error magnitudes vs j; split into |psi_dot_ref(k)| < / >= 0.1 rad/s and by heading mode. 3c: the same with the Task 2
rolling resistance in the model (model_rr.f_rr_batch, a separate function): the per-wheel law (d) and (follow-up 2)
the body-frame anisotropic law (D15) as a generalised force.

    python experiments/thesis/t3_prediction.py --logs results/thesis/03_model_validation/closed_loop_logs/<id>
    python experiments/thesis/t3_prediction.py --lanes <run1>/ltv_fixed <run1>/nmpc_fixed <run2>/ltv_tangent <run2>/nmpc_tangent
"""
import argparse
import csv
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
import model_rr  # noqa: E402
from mpc import params, wheel_dynamics  # noqa: E402

J = 40
T = 0.05
RATE_SPLIT = 0.1    # rad/s


def load_log(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    x = np.c_[d["x"], d["y"], d["yaw"], d["vx"], d["vy"], d["wz"]]
    u = np.c_[d["u_0"], d["u_1"], d["u_2"], d["u_3"]]
    tau = np.c_[d["tau_0"], d["tau_1"], d["tau_2"], d["tau_3"]]
    ref = np.c_[d["x_ref"], d["y_ref"], d["yaw_ref"], d["vx_ref"], d["vy_ref"], d["wz_ref"]]
    return {"t": d["t"], "x": x, "u": u, "tau": tau, "ref": ref, "failed": d["failed"]}


def predict_errors(L, p, law):
    x, u, ref = L["x"], L["u"], L["ref"]
    n = len(x)
    z_meas = wheel_dynamics.from_world(x, p)
    moving = (np.hypot(ref[:, 3], ref[:, 4]) > 1e-3) | (np.abs(ref[:, 5]) > 0.01)
    starts = np.where(moving[: n - J])[0]
    if len(starts) == 0:
        return None
    Z = z_meas[starts].copy()
    out = {k: np.full((len(starts), J), np.nan) for k in ("pos", "lag", "dev", "psi", "vel", "rate")}
    c = np.cos(x[:, 2])
    s = np.sin(x[:, 2])
    nu_meas = np.c_[c * x[:, 3] + s * x[:, 4], -s * x[:, 3] + c * x[:, 4], x[:, 5]]
    for j in range(1, J + 1):
        Z = model_rr.rk4_batch(Z, u[starts + j - 1], T, p, law)
        kj = starts + j
        e = Z[:, :2] - x[kj, :2]
        out["pos"][:, j - 1] = np.hypot(e[:, 0], e[:, 1])
        vr = ref[kj, 3:5]
        sp = np.hypot(vr[:, 0], vr[:, 1])
        tdir = np.where(sp[:, None] > 1e-3, vr / np.maximum(sp, 1e-12)[:, None], np.nan)
        out["lag"][:, j - 1] = e[:, 0] * tdir[:, 0] + e[:, 1] * tdir[:, 1]
        out["dev"][:, j - 1] = -e[:, 0] * tdir[:, 1] + e[:, 1] * tdir[:, 0]
        out["psi"][:, j - 1] = np.angle(np.exp(1j * (Z[:, 2] - x[kj, 2])))
        nu_p = Z[:, 3:6] @ wheel_dynamics.J3(p).T
        out["vel"][:, j - 1] = np.hypot(nu_p[:, 0] - nu_meas[kj, 0], nu_p[:, 1] - nu_meas[kj, 1])
        out["rate"][:, j - 1] = nu_p[:, 2] - nu_meas[kj, 2]
    out["rate_ref_k"] = np.abs(ref[starts, 5])
    return out


def stats(E, mask=None):
    """RMS and 95th percentile per j of |error| (lag/dev: signed, RMS of value, p95 of |value|)."""
    res = {}
    for k in ("pos", "lag", "dev", "psi", "vel", "rate"):
        a = E[k] if mask is None else E[k][mask]
        if a.size == 0:
            continue
        scale = {"pos": 1e3, "lag": 1e3, "dev": 1e3, "psi": np.degrees(1), "vel": 1e3, "rate": np.degrees(1)}[k]
        a = np.abs(a) * scale
        res[k] = {"rms": np.sqrt(np.nanmean(a ** 2, 0)), "p95": np.nanpercentile(a, 95, 0), "n": int(a.shape[0])}
    return res


def concat(lst):
    return {k: np.concatenate([e[k] for e in lst]) for k in lst[0]}


MODELS = (("nominal", "nominal model", "model"), ("per_wheel_law_d", "per-wheel law (d)", "model_rr"),
          ("body_frame_law", "body-frame law", "body"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default=None, help="a closed_loop_logs/<id> folder: all its lanes")
    ap.add_argument("--lanes", nargs="*", default=None,
                    help="lane folders (<ctl>_<heading>), e.g. the fixed lanes of one run and the tangent lanes of another")
    ap.add_argument("--fit", default=os.path.join(common.RESULTS, "02_rolling_resistance", "fit_coefficients.json"))
    ap.add_argument("--out", default=os.path.join(common.RESULTS, "03_model_validation"))
    args = ap.parse_args()
    p = params.from_urdf(common.URDF)
    df, dF = model_rr.check_batch(p)
    laws = {"nominal": None, "per_wheel_law_d": model_rr.law_from_fit(args.fit, p),
            "body_frame_law": model_rr.body_law_from_fit(args.fit, p)}
    lanes = list(args.lanes or [])
    if args.logs:
        lanes += [d for d in sorted(glob.glob(os.path.join(args.logs, "*_*")))
                  if os.path.isdir(d) and not os.path.basename(d).startswith("refs")]
    groups = {}
    applied_diff = 0.0
    lost = []
    for d in lanes:
        ctl, hd = os.path.basename(os.path.normpath(d)).split("_", 1)
        for f in sorted(glob.glob(os.path.join(d, "*.csv"))):
            L = load_log(f)
            applied_diff = max(applied_diff, float(np.abs(L["u"] - L["tau"]).max()))
            if L["failed"].max() > 0:
                lost.append(f)
            for name, lw in laws.items():
                E = predict_errors(L, p, lw)
                if E is not None:
                    groups.setdefault((ctl, hd, name), []).append(E)
    headings = sorted({h for _, h, _ in groups})
    pooled = {}
    for name in laws:
        allE = concat([e for (c, h, nm), lst in groups.items() if nm == name for e in lst])
        pooled[name] = {"all": stats(allE), "slow_rate": stats(allE, allE["rate_ref_k"] < RATE_SPLIT),
                        "fast_rate": stats(allE, allE["rate_ref_k"] >= RATE_SPLIT)}
        for hd in headings:
            pooled[name][hd] = stats(concat([e for (c, h, nm), lst in groups.items() if nm == name and h == hd
                                             for e in lst]))
    per = {f"{c}_{h}_{nm}": stats(concat(lst)) for (c, h, nm), lst in groups.items()}

    os.makedirs(args.out, exist_ok=True)
    rows = []
    for key, S in [(f"pooled_{nm}_{sub}", pooled[nm][sub]) for nm in pooled for sub in pooled[nm]] + list(per.items()):
        for j in (1, 10, 20, 40):
            r = {"set": key, "j": j, "horizon_s": j * T}
            for k, v in S.items():
                r[f"{k}_rms"] = float(v["rms"][j - 1])
                r[f"{k}_p95"] = float(v["p95"][j - 1])
                r["n_starts"] = v["n"]
            rows.append(r)
    with open(os.path.join(args.out, "table_prediction_error.csv"), "w", newline="") as f:
        wr = csv.DictWriter(f, list(rows[0]))
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (f"{v:.5g}" if isinstance(v, float) else v) for k, v in r.items()})

    plt = common.setup_matplotlib()
    cols = {"model": common.MODEL_COLORS["model"], "model_rr": common.MODEL_COLORS["model_rr"],
            "body": common.OKABE_ITO["green"]}
    fig, axs = plt.subplots(len(headings), 2, figsize=(common.FULL_W, 5.6 * len(headings) * common.CM), sharex=True,
                            squeeze=False)
    jj = np.arange(1, J + 1)
    for row, hd in enumerate(headings):
        for ax, k, lab in ((axs[row, 0], "pos", "position error in mm"), (axs[row, 1], "psi", "heading error in deg")):
            for nm, lb, ck in MODELS:
                S = pooled[nm][hd][k]
                ax.plot(jj, S["rms"], color=cols[ck], label=f"{lb}, RMS")
                ax.plot(jj, S["p95"], color=cols[ck], ls="--", label=f"{lb}, 95th pct.")
            ax.axvline(10, color=common.OKABE_ITO["grey"], lw=0.8, ls=":")
            ax.set_yscale("log")
            ax.text(10.5, 0.92, "$N$ = 10", transform=ax.get_xaxis_transform(), fontsize=8,
                    color=common.OKABE_ITO["grey"])
            ax.set_ylabel(lab)
            ax.set_xlim(1, J)
            if row == len(headings) - 1:
                ax.set_xlabel("prediction steps $j$ ($T$ = 50 ms)")
        axs[row, 0].text(0.98, 0.04, f"{hd} heading", transform=axs[row, 0].transAxes, ha="right", fontsize=8)
    fig.legend(*axs[0, 0].get_legend_handles_labels(), loc="outside upper center", ncol=3, fontsize=7)
    fig_path = common.save_fig(fig, args.out, "fig_prediction_error_vs_horizon")
    summ = {"lanes": lanes, "laws": laws, "batch_model_check_max_abs": {"f": df, "rk4": dF},
            "max_abs_applied_minus_commanded_Nm": applied_diff, "lost_runs": lost,
            "n_starts": {f"{c}_{h}_{nm}": int(sum(len(e["pos"]) for e in lst)) for (c, h, nm), lst in groups.items()},
            "figure": fig_path, "rate_split_rad_s": RATE_SPLIT,
            "pooled_at_j": {nm: {sub: {k: {str(j): [float(v["rms"][j - 1]), float(v["p95"][j - 1])]
                                           for j in (1, 10, 20, 40)} for k, v in S.items()}
                                 for sub, S in pooled[nm].items()} for nm in pooled}}
    common.write_json(os.path.join(args.out, "prediction_summary.json"), summ)
    for nm in pooled:
        for sub in ["all"] + headings:
            S = pooled[nm][sub]
            print(f"{nm:16s} {sub:8s}", {k: [round(float(S[k]["rms"][j - 1]), 3) for j in (1, 10, 20, 40)]
                                         for k in ("pos", "psi", "vel", "rate")})
    print("applied - commanded max", applied_diff, "| lost", lost, "| batch check", df, dF)


if __name__ == "__main__":
    main()
