"""Task 2 analysis: steady resistance, law fits, cross-motion check, ablation, figures.

Steady window: t >= ramp + --transient s until the end (default 1 + 4 = 5 s .. 11 s, i.e. 6 s). Per configuration:
mean and std of the wheel torques u_1..4 (commanded = applied, checked), body-frame resistance w_ss = W^T u_ss =
[F_xi, F_eta, tau], null-space component n^T u_ss / |n|, mean actual wheel speeds (joint velocities from Isaac), the
achieved body velocity.

Laws per wheel (N_i = m_s g / 4 with m_s = s m0 + 4 m1 of the configuration), fitted on FORWARD motion, all mass scales,
nominal friction, both directions, by ordinary least squares on the per-wheel steady means (95 % CI from the t
distribution):
  (a) Coulomb, load-proportional   u = c_rr N R sgn(phi_dot)
  (b) viscous                       u = b phi_dot
  (c) combined                      u = c_rr N R sgn(phi_dot) + b phi_dot
  (d) combined, viscous ~ load      u = c_rr N R sgn(phi_dot) + b_N N phi_dot
sgn is smoothed as tanh(phi_dot / EPS) (EPS = 0.1 rad/s; decision in DECISIONS.md), so wheels at rest (wheels 1 and 4
in diagonal motion) get no resistance.

    python experiments/thesis/t2_analyze.py --grid <run> [--ablation baseline=<run> cd050=<run> ...]
"""
import argparse
import csv
import os
import sys

import numpy as np
from scipy import stats

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
from mpc import params  # noqa: E402

G = 9.81
EPS = 0.1          # rad/s, smoothing of sgn(phi_dot)
MOTIONS = ("forward", "lateral", "diagonal", "rotation")
STEADY_CV = 0.3      # std of the speed along the commanded direction / commanded speed
STEADY_YAW = 0.05    # rad/s, RMS yaw rate during a translation


def sgn(w):
    return np.tanh(np.asarray(w) / EPS)


def steady(d, transient):
    m = d["t"] >= float(d["ramp"]) + transient
    return m


def config_rows(d, p, transient):
    m = steady(d, transient)
    rows = []
    for i in range(len(d["motion"])):
        u = d["u_cmd"][i, m]
        tau = d["tau"][i, m]
        w = d["w"][i, m]
        nu = d["nu"][i, m]
        um = u.mean(0)
        wss = p.G @ um
        m0_nominal = float(d["body_mass"][i]) / float(d["mass_scale"][i])   # base_link mass before scaling
        ms_i = float(d["body_mass"][i]) + (p.m_s - m0_nominal)            # scaled body + the 4 wheels
        r = {"group": str(d["group"][i]), "motion": str(d["motion"][i]), "direction": int(d["direction"][i]),
             "v_m_s": float(d["speed"][i]), "mass_scale": float(d["mass_scale"][i]),
             "friction": float(d["friction"][i]) if np.isfinite(d["friction"][i]) else 0.9,
             "body_mass_kg": float(d["body_mass"][i]), "m_s_kg": ms_i, "N_i_N": ms_i * G / 4.0}
        for j in range(4):
            r[f"u{j + 1}_mean_mNm"] = float(um[j] * 1e3)
            r[f"u{j + 1}_std_mNm"] = float(u[:, j].std() * 1e3)
            r[f"w{j + 1}_mean_rad_s"] = float(w[:, j].mean())
        r["F_xi_N"], r["F_eta_N"], r["tau_Nm"] = map(float, wss)
        r["u_null_mNm"] = float(params.NULL_TORQUE @ um / 2.0 * 1e3)
        r["u_applied_minus_cmd_max_mNm"] = float(np.abs(tau - u).max() * 1e3)
        nd = d["nu_cmd"][i]
        r.update({f"nu_{k}": float(nu[:, j].mean()) for j, k in enumerate(("xi", "eta", "psidot"))})
        r.update({f"nu_des_{k}": float(nd[j]) for j, k in enumerate(("xi", "eta", "psidot"))})
        r["vel_err_rel"] = float(np.linalg.norm(nu.mean(0) - nd) / np.linalg.norm(nd))   # legacy, mixes units
        if r["motion"] == "rotation":
            spd, des = nu[:, 2] * np.sign(nd[2]), abs(nd[2])
            r["yaw_rate_rms_rad_s"] = np.nan
        else:
            e_des = nd[:2] / np.linalg.norm(nd[:2])
            spd, des = nu[:, :2] @ e_des, np.linalg.norm(nd[:2])
            r["yaw_rate_rms_rad_s"] = float(np.sqrt(np.mean(nu[:, 2] ** 2)))
        r["speed_err_rel"] = float((spd.mean() - des) / des)
        r["speed_cv"] = float(spd.std() / des)
        r["steady"] = bool(r["speed_cv"] < STEADY_CV and abs(r["speed_err_rel"]) < 0.05
                           and not (r["yaw_rate_rms_rad_s"] > STEADY_YAW))
        turning = [abs(um[j]) for j in range(4) if abs(w[:, j].mean()) > 0.2]
        r["c_rr_wheel_mean"] = float(np.mean(turning) / (r["N_i_N"] * p.R)) if turning else np.nan
        rows.append(r)
    return rows


def per_wheel(rows, p, sel):
    """Stack the per-wheel steady points of the selected configurations: (u, phi_dot, N, motion, mass_scale)."""
    U, Wd, N, M, S = [], [], [], [], []
    for r in rows:
        if not sel(r):
            continue
        for j in range(1, 5):
            U.append(r[f"u{j}_mean_mNm"] * 1e-3)
            Wd.append(r[f"w{j}_mean_rad_s"])
            N.append(r["N_i_N"])
            M.append(r["motion"])
            S.append(r["mass_scale"])
    return np.array(U), np.array(Wd), np.array(N), np.array(M), np.array(S)


def design(law, w, N, R):
    if law == "a":
        return np.c_[N * R * sgn(w)], ["c_rr"]
    if law == "b":
        return np.c_[w], ["b_Nms_per_rad"]
    if law == "c":
        return np.c_[N * R * sgn(w), w], ["c_rr", "b_Nms_per_rad"]
    if law == "d":
        return np.c_[N * R * sgn(w), N * w], ["c_rr", "b_N_ms_per_rad"]
    raise ValueError(law)


def ols(X, y):
    beta, *_ = np.linalg.lstsq(X, y, rcond=None)
    res = y - X @ beta
    n, k = X.shape
    dof = max(n - k, 1)
    s2 = res @ res / dof
    cov = s2 * np.linalg.inv(X.T @ X)
    se = np.sqrt(np.diag(cov))
    tq = stats.t.ppf(0.975, dof)
    r2 = 1.0 - (res @ res) / ((y - y.mean()) @ (y - y.mean()))
    aic = n * np.log(res @ res / n) + 2 * k
    return beta, se, beta - tq * se, beta + tq * se, r2, float(np.sqrt(np.mean(res ** 2))), aic


def predict(law, beta, w, N, R):
    X, _ = design(law, w, N, R)
    return X @ beta


def fit_all(rows, p, steady_only=True):
    ok = (lambda r: r["steady"]) if steady_only else (lambda r: True)
    U, Wd, N, M, S = per_wheel(rows, p, lambda r: r["group"] == "mass" and r["motion"] == "forward" and ok(r))
    fits = {}
    for law in "abcd":
        X, names = design(law, Wd, N, p.R)
        beta, se, lo, hi, r2, rmse, aic = ols(X, U)
        fits[law] = {"params": dict(zip(names, beta)), "se": dict(zip(names, se)),
                     "ci95_low": dict(zip(names, lo)), "ci95_high": dict(zip(names, hi)), "R2": r2,
                     "rmse_mNm": rmse * 1e3, "AIC": aic, "n_points": len(U), "beta": beta}
    # per motion, law (a) and (c) separately (does one law fit all motions?)
    per_motion = {}
    for mot in MOTIONS:
        Um, Wm, Nm, *_ = per_wheel(rows, p, lambda r, mot=mot: r["group"] == "mass" and r["motion"] == mot and ok(r))
        keep = np.abs(Wm) > 0.2
        per_motion[mot] = {}
        for law in "ac":
            X, names = design(law, Wm[keep], Nm[keep], p.R)
            beta, se, lo, hi, r2, rmse, aic = ols(X, Um[keep])
            per_motion[mot][law] = {"params": dict(zip(names, beta)), "ci95_low": dict(zip(names, lo)),
                                    "ci95_high": dict(zip(names, hi)), "R2": r2, "rmse_mNm": rmse * 1e3}
    return fits, per_motion


def body_frame_fits(rows, p):
    """Per motion, the main body-frame resistance component against load and actual speed (steady configurations,
    nominal friction): y = a (m_s g) + b (m_s g) v, the body-frame analogue of law (d). y: F_xi (forward), F_eta
    (lateral), (F_xi + F_eta)/sqrt2 (diagonal) [N]; tau (rotation) [N m]; v in m/s (rotation: psi_dot in rad/s); signs
    referred to the direction of motion."""
    out = {}
    for mot in MOTIONS:
        sel = [r for r in rows if r["group"] == "mass" and r["motion"] == mot and r["steady"]]
        if len(sel) < 3:
            continue
        y, v, mg = [], [], []
        for r in sel:
            dsg = r["direction"]
            if mot == "forward":
                y.append(dsg * r["F_xi_N"]); v.append(dsg * r["nu_xi"])
            elif mot == "lateral":
                y.append(dsg * r["F_eta_N"]); v.append(dsg * r["nu_eta"])
            elif mot == "diagonal":
                y.append(dsg * (r["F_xi_N"] + r["F_eta_N"]) / np.sqrt(2)); v.append(dsg * (r["nu_xi"] + r["nu_eta"]) / np.sqrt(2))
            else:
                y.append(dsg * r["tau_Nm"]); v.append(dsg * r["nu_psidot"])
            mg.append(r["m_s_kg"] * G)
        y, v, mg = map(np.array, (y, v, mg))
        X = np.c_[mg, mg * v]
        beta, se, lo, hi, r2, rmse, _ = ols(X, y)
        nom = [r for r in sel if r["mass_scale"] == 1.0 and abs(r["v_m_s"] - 0.10) < 1e-9]
        out[mot] = {"a": beta[0], "b": beta[1], "a_ci95": [lo[0], hi[0]], "b_ci95": [lo[1], hi[1]], "R2": r2,
                    "rmse": rmse, "n": len(y), "unit_y": "N m" if mot == "rotation" else "N",
                    "unit_v": "rad/s" if mot == "rotation" else "m/s",
                    "nominal_0p10": float(np.mean([abs(t) for t in y[[sel.index(r) for r in nom]]])) if nom else None}
    return out


def cross_check(rows, p, law, beta):
    """Predict the body-frame resistance W^T tau_rr(phi_dot_actual) of every configuration with the forward law and
    compare with the measured W^T u_ss. Per motion: ratio measured / predicted of the main component, and R^2."""
    out = {}
    for mot in MOTIONS:
        sel = [r for r in rows if r["group"] == "mass" and r["motion"] == mot and r["steady"]]
        meas, pred = [], []
        for r in sel:
            w = np.array([r[f"w{j}_mean_rad_s"] for j in range(1, 5)])
            tau = predict(law, beta, w, np.full(4, r["N_i_N"]), p.R)
            pred.append(p.G @ tau)
            meas.append(np.array([r["F_xi_N"], r["F_eta_N"], r["tau_Nm"]]))
        meas, pred = np.array(meas), np.array(pred)
        comp = {"forward": [0], "lateral": [1], "diagonal": [0, 1], "rotation": [2]}[mot]
        mm, pp = meas[:, comp].ravel(), pred[:, comp].ravel()
        ratio = float(np.sum(mm * pp) / np.sum(pp * pp))      # LS scale factor measured ~ ratio * predicted
        r2 = float(1.0 - np.sum((mm - pp) ** 2) / np.sum((mm - mm.mean()) ** 2))
        out[mot] = {"scale_measured_over_predicted": ratio, "R2_of_prediction": r2,
                    "components": ["F_xi", "F_eta", "tau"] if False else [["F_xi", "F_eta", "tau"][c] for c in comp]}
    return out


def fig_vs_speed(rows, p, law, beta, out):
    plt = common.setup_matplotlib()
    fig, axs = plt.subplots(1, 2, figsize=(common.FULL_W, 6.5 * common.CM), sharey=True)
    scales = sorted({r["mass_scale"] for r in rows if r["group"] == "mass"})
    cmap = plt.get_cmap("viridis")
    ax = axs[0]
    for k, s in enumerate(scales):
        col = cmap(0.1 + 0.8 * k / max(1, len(scales) - 1))
        sel = [r for r in rows if r["group"] == "mass" and r["motion"] == "forward" and r["mass_scale"] == s
               and r["steady"]]
        x, y, e = [], [], []
        for r in sel:
            sg = r["direction"]
            for j in range(1, 5):
                x.append(abs(r[f"w{j}_mean_rad_s"]))
                y.append(sg * r[f"u{j}_mean_mNm"])
                e.append(r[f"u{j}_std_mNm"])
        ax.errorbar(x, y, yerr=e, fmt="o", ms=2.5, lw=0.6, color=col, label=f"mass ×{s:g}")
        N = sel[0]["N_i_N"]
        ws = np.linspace(0.3, max(x) * 1.05, 100)
        ax.plot(ws, predict(law, beta, ws, np.full_like(ws, N), p.R) * 1e3, color=col, lw=0.9)
    ax.set_xlabel("wheel speed $|\\dot\\varphi_i|$ in rad/s")
    ax.set_ylabel("steady wheel torque in mN m")
    ax.text(0.02, 0.96, "forward", transform=ax.transAxes, va="top")
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, 0.9), fontsize=7, ncol=1)
    ax = axs[1]
    for mot in MOTIONS:
        sel = [r for r in rows if r["group"] == "mass" and r["motion"] == mot and r["mass_scale"] == 1.0
               and r["steady"]]
        x, y, e = [], [], []
        for r in sel:
            for j in range(1, 5):
                w = r[f"w{j}_mean_rad_s"]
                if abs(w) < 0.2:
                    continue
                x.append(abs(w))
                y.append(np.sign(w) * r[f"u{j}_mean_mNm"])
                e.append(r[f"u{j}_std_mNm"])
        ax.errorbar(x, y, yerr=e, fmt="o", ms=2.5, lw=0.6, color=common.MOTION_COLORS[mot], label=mot)
    N = next(r["N_i_N"] for r in rows if r["mass_scale"] == 1.0)
    ws = np.linspace(0.3, 6.0, 100)
    ax.plot(ws, predict(law, beta, ws, np.full_like(ws, N), p.R) * 1e3, color=common.OKABE_ITO["black"], lw=0.9,
            ls="--", label="forward law")
    ax.set_xlabel("wheel speed $|\\dot\\varphi_i|$ in rad/s")
    ax.text(0.02, 0.96, "all motions, nominal mass", transform=ax.transAxes, va="top")
    ax.legend(loc="lower right", fontsize=7)
    return common.save_fig(fig, out, "fig_resistance_vs_speed")


def fig_vs_mass(rows, p, out, v=0.10):
    plt = common.setup_matplotlib()
    fig, axs = plt.subplots(1, 2, figsize=(common.FULL_W, 6.0 * common.CM))
    for mot in MOTIONS:
        sel = sorted([r for r in rows if r["group"] == "mass" and r["motion"] == mot and abs(r["v_m_s"] - v) < 1e-9],
                     key=lambda r: r["mass_scale"])
        s = np.array([r["mass_scale"] for r in sel])
        if mot == "rotation":
            y = np.array([r["direction"] * r["tau_Nm"] for r in sel]) * 1e3
            ax = axs[1]
        else:
            y = np.array([np.hypot(r["F_xi_N"], r["F_eta_N"]) for r in sel])
            ax = axs[0]
        for dsg, mk in ((1, "o"), (-1, "s")):
            k = np.array([r["direction"] == dsg for r in sel])
            ax.plot(s[k], y[k], mk, ms=3, color=common.MOTION_COLORS[mot], mfc="none" if dsg < 0 else None,
                    label=f"{mot} {'+' if dsg > 0 else '−'}" if mot != "rotation" else f"{'+' if dsg > 0 else '−'}")
        # line through the means of both directions
        us = np.unique(s)
        ax.plot(us, [y[s == q].mean() for q in us], color=common.MOTION_COLORS[mot], lw=0.8)
    axs[0].set_xlabel("body-mass scale")
    axs[0].set_ylabel("body-frame resistance force in N")
    axs[0].legend(fontsize=7, ncol=2, loc="upper left")
    axs[1].set_xlabel("body-mass scale")
    axs[1].set_ylabel("resistance moment in mN m")
    axs[1].text(0.02, 0.96, "rotation in place", transform=axs[1].transAxes, va="top")
    axs[1].legend(fontsize=7, loc="lower right")
    return common.save_fig(fig, out, "fig_resistance_vs_mass")


def write_csv(path, rows):
    keys = list(rows[0])
    with open(path, "w", newline="") as f:
        wr = csv.DictWriter(f, keys)
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in r.items()})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--grid", required=True)
    ap.add_argument("--ablation", nargs="*", default=[], help="name=run_folder (include a baseline=...)")
    ap.add_argument("--transient", type=float, default=4.0)
    ap.add_argument("--law", default=None, help="law for the figures/cross-check (default: the recommended one)")
    ap.add_argument("--out", default=os.path.join(common.RESULTS, "02_rolling_resistance"))
    args = ap.parse_args()
    p = params.from_urdf(common.URDF)
    d = dict(np.load(os.path.join(args.grid, "raw.npz")))
    rows = config_rows(d, p, args.transient)
    os.makedirs(args.out, exist_ok=True)
    write_csv(os.path.join(args.out, "table_resistance_grid.csv"), rows)
    fits, per_motion = fit_all(rows, p)
    fits_alldata, _ = fit_all(rows, p, steady_only=False)
    # recommendation: the simplest law whose AIC is within 2 of the best (parsimony)
    best_aic = min(f["AIC"] for f in fits.values())
    order = ["a", "b", "c", "d"]
    rec = next(l for l in order if fits[l]["AIC"] <= best_aic + 2.0)
    law = args.law or rec
    beta = fits[law]["beta"]
    cross = cross_check(rows, p, law, beta)
    body = body_frame_fits(rows, p)
    nominal = [r for r in rows if r["group"] == "mass" and r["motion"] == "forward" and r["mass_scale"] == 1.0
               and abs(r["v_m_s"] - 0.10) < 1e-9]
    nom_tau = float(np.mean([abs(r[f"u{j}_mean_mNm"]) for r in nominal for j in range(1, 5)]))
    fric = {}
    for mu in sorted({r["friction"] for r in rows}):
        sel = [r for r in rows if r["motion"] == "forward" and r["mass_scale"] == 1.0 and r["friction"] == mu
               and abs(r["v_m_s"] - 0.10) < 1e-9]
        if sel:
            fric[mu] = float(np.mean([abs(r[f"u{j}_mean_mNm"]) for r in sel for j in range(1, 5)]))
    summary = {"grid_run": args.grid, "transient_s": args.transient, "eps_sgn_rad_s": EPS,
               "fits_forward": {k: {kk: vv for kk, vv in v.items() if kk != "beta"} for k, v in fits.items()},
               "fits_forward_all_configurations": {k: {kk: vv for kk, vv in v.items() if kk != "beta"}
                                                   for k, v in fits_alldata.items()},
               "steady_criteria": {"speed_cv_max": STEADY_CV, "speed_err_rel_max": 0.05, "yaw_rms_max_rad_s": STEADY_YAW},
               "non_steady_configurations": [f"{r['group']} {r['motion']}{r['direction']:+d} v={r['v_m_s']} "
                                             f"m={r['mass_scale']} mu={r['friction']}" for r in rows if not r["steady"]],
               "recommended_law": rec, "law_used_for_figures": law, "per_motion_fits": per_motion,
               "cross_motion_check": cross, "body_frame_fits": body, "nominal_forward_0p10_mean_abs_wheel_torque_mNm": nom_tau,
               "tdk_reference_mNm": 4.0, "forward_0p10_mass1_by_friction_mNm": fric,
               "max_null_component_mNm": float(max(abs(r["u_null_mNm"]) for r in rows)),
               "n_steady": int(sum(r["steady"] for r in rows)), "n_total": len(rows),
               "max_abs_speed_err_rel_steady": float(max(abs(r["speed_err_rel"]) for r in rows if r["steady"])),
               "max_applied_minus_commanded_mNm": float(max(r["u_applied_minus_cmd_max_mNm"] for r in rows))}
    figs = [fig_vs_speed(rows, p, law, beta, args.out), fig_vs_mass(rows, p, args.out)]
    summary["figures"] = figs
    # ablation
    if args.ablation:
        abl = []
        for item in args.ablation:
            name, run = item.split("=", 1)
            da = dict(np.load(os.path.join(run, "raw.npz")))
            for r in config_rows(da, p, args.transient):
                abl.append({"variant": name, **{k: r[k] for k in ("motion", "direction", "v_m_s")},
                            "mean_abs_wheel_torque_mNm": float(np.mean([abs(r[f"u{j}_mean_mNm"]) for j in range(1, 5)
                                                                        if abs(r[f"w{j}_mean_rad_s"]) > 0.2])),
                            "F_xi_N": r["F_xi_N"], "F_eta_N": r["F_eta_N"], "tau_Nm": r["tau_Nm"],
                            "vel_err_rel": r["vel_err_rel"]})
        write_csv(os.path.join(args.out, "ablation.csv"), abl)
        base = {(a["motion"], a["direction"]): a["mean_abs_wheel_torque_mNm"] for a in abl if a["variant"] == "baseline"}
        summary["ablation"] = {}
        for a in abl:
            key = (a["motion"], a["direction"])
            summary["ablation"].setdefault(a["variant"], {})[f"{a['motion']}{a['direction']:+d}"] = {
                "mNm": a["mean_abs_wheel_torque_mNm"],
                "rel_to_baseline": a["mean_abs_wheel_torque_mNm"] / base[key] if key in base else None}
    common.write_json(os.path.join(args.out, "fit_coefficients.json"), summary)
    print(f"nominal forward 0.10 m/s: {nom_tau:.2f} mN m per wheel (TDK: ~4)")
    for l in order:
        f = fits[l]
        print(f"law {l}: {f['params']} CI [{f['ci95_low']}, {f['ci95_high']}], R2 {f['R2']:.4f}, "
              f"rmse {f['rmse_mNm']:.3f} mN m, AIC {f['AIC']:.1f}")
    print("recommended:", rec, "| cross-check:", {k: (round(v['scale_measured_over_predicted'], 3),
                                                     round(v['R2_of_prediction'], 3)) for k, v in cross.items()})
    print("friction:", fric, "| max null", summary["max_null_component_mNm"], "| steady", summary["n_steady"], "/",
          summary["n_total"])
    print("non-steady:", len(summary["non_steady_configurations"]))
    for m, b in body.items():
        print(f"body {m}: a {b['a']:.3e} [{b['a_ci95'][0]:.3e}, {b['a_ci95'][1]:.3e}], b {b['b']:.3e} "
              f"[{b['b_ci95'][0]:.3e}, {b['b_ci95'][1]:.3e}], R2 {b['R2']:.4f}, nominal 0.10: {b['nominal_0p10']}")


if __name__ == "__main__":
    main()
