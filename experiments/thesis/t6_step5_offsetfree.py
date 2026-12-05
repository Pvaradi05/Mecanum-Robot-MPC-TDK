"""Handoff 4, Step 5 (thesis 7.5): effect of the offset-free extension, from the NMPC and OF-NMPC logs of Steps 2-4.

1. Lag removal: lag RMSE (report_accuracy samples) of NMPC and OF-NMPC per path type x speed and (mean over the paths)
   against the mass scale.
2. d_hat against the identified body-frame resistance law (thesis eq. 4.25; evalcore.law_force_on_robot: -w_rr at the
   MEASURED body velocity, mg scaled by the run's mass scale) on the steady samples (evalcore.steady_mask: TDK accuracy
   samples, t >= 3 s, constant reference speed). Per group: mean d_hat and mean law per axis, the least-squares ratio
   through the origin k = sum(d_hat law) / sum(law^2) (pooled; and its std over the group's paths) and R^2 of d_hat ~ k law.
3. Convergence (accuracy 0.10 m/s): time from the start until |d_hat_xi - law_xi| stays below 20 % of the RMS of law_xi
   over the run's steady samples (law_xi crosses zero on fixed-heading curved paths, so 20 % of the instantaneous value
   is undefined there), counted on the run's constant-speed samples outside the corner windows (no 3 s skip); vs the
   estimator's T / lambda = 2.5 s and the nominal time to 20 %, T ln(0.2) / ln(1 - lambda).
4. Noise in d_hat on the steady samples: std over the run (handoff 3's measure) and the RMS of d_hat minus its centred
   2 s moving mean (fluctuation around the slowly varying steady value), per axis, mean over the paths.
5. Windup (recovery): the share of the peak |d_hat_xi| that accumulated in steps where at least one wheel was
   curve-limited (d_hat_xi,k - d_hat_xi,k-1 is attributed to the step k-1 -> k, i.e. to row k-1's u / tau), and a slip
   indicator, RMS over the wheels of (w_meas - W nu_meas), during the accumulation (t <= time of the peak), the rest of
   the transient (until settling) and tracking (after settling), for every controller.
Figure data: (a) circle 0.10 m/s time series; (b) steady d_hat vs law scatter (every 4th steady sample).

    python experiments/thesis/t6_step5_offsetfree.py   -> results/thesis/06_evaluation/step5_offsetfree/
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import evalcore as ec  # noqa: E402

SUB = "step5_offsetfree"
D = os.path.join(ec.OUT, SUB)
LAM, T = 0.02, 0.05
AX = ("xi", "eta", "psi")
W_FULL, W_NOLOAD = 2.8, 8.06    # [rad/s] own_mecanum.py: 1.95 N m below W_FULL, 3.0 (1 - |w| / W_NOLOAD) above
UNIT = ("N", "N", "N m")


def lag_rmse(files):
    out = {}
    for f in files:
        s, _ = ec.ra.run_series(ec.load(f), ec.CORNER_S)
        out[os.path.basename(f)[:-4]] = (np.sqrt(np.mean(s["lag"] ** 2)), np.mean(s["lag"]))
    return out


def groups():
    """(group kind, group label, mass scale, list of OF-NMPC CSVs, path-type map)"""
    G = []
    for sp, v in ec.SPEEDS:
        for typ, names in ec.TYPES.items():
            G.append(("accuracy", f"{ec.TYPE_EN[typ]} @ {v:.2f} m/s", 1.0,
                      [os.path.join(ec.ACC, f"ofnmpc_s{sp}", n + ".csv") for n in names]))
    for m in ec.rrob.MASS:
        G.append(("mass", f"mass {m:g} @ 0.10 m/s", m, ec.lane_files(ec.ROB, ec.rrob.cond_dir("ofnmpc", "mass", m))))
    for mu in ec.rrob.FRICTION:
        G.append(("friction", f"friction {mu:g} @ 0.10 m/s", 1.0,
                  ec.lane_files(ec.ROB, ec.rrob.cond_dir("ofnmpc", "friction", mu))))
    return G


def law_filtered(lw):
    """The law passed through the estimator's own update (mpc/of_nmpc.py: d_hat_k = d_hat_k-1 + lambda d_raw_k with
    d_raw_k ~ d_k - d_hat_k-1, d_hat_0 = 0): f_0 = 0, f_k = f_k-1 + lambda (law_k-1/2 - f_k-1), where law_k-1/2 is the
    mean of the law at rows k-1 and k (d_raw_k is the one-step residual of the transition k-1 -> k). If d_hat equals
    this, the gap between d_hat and the law is the estimator's first-order lag (time constant T / lambda)."""
    f = np.zeros_like(lw)
    for k in range(1, len(lw)):
        f[k] = f[k - 1] + LAM * (0.5 * (lw[k - 1] + lw[k]) - f[k - 1])
    return f


def moving_mean(x, n):
    k = np.ones(n) / n
    return np.convolve(np.pad(x, (n // 2, n - 1 - n // 2), mode="edge"), k, mode="valid")


def main():
    os.makedirs(D, exist_ok=True)
    L = ["# Step 5: effect of the offset-free extension (NMPC vs OF-NMPC logs of Steps 2–4, no new runs)", ""]

    # 1. lag removal
    rows1 = []
    for sp, v in ec.SPEEDS:
        for typ, names in ec.TYPES.items():
            for c in ("nmpc", "ofnmpc"):
                lr = lag_rmse([os.path.join(ec.ACC, f"{c}_s{sp}", n + ".csv") for n in names])
                rows1.append(["speed", v, ec.TYPE_EN[typ], c, np.mean([x[0] for x in lr.values()]),
                              np.mean([x[1] for x in lr.values()])])
    for m in ec.rrob.MASS:
        for c in ("nmpc", "ofnmpc"):
            lr = lag_rmse(ec.lane_files(ec.ROB, ec.rrob.cond_dir(c, "mass", m)))
            rows1.append(["mass", m, "all", c, np.mean([x[0] for x in lr.values()]), np.mean([x[1] for x in lr.values()])])
    ec.write_csv(os.path.join(D, "lag_removal.csv"), ["sweep", "value", "path_type", "controller", "lag_rmse_mm",
                                                      "lag_mean_mm"], rows1)
    b1 = {(r[0], r[1], r[2], r[3]): r for r in rows1}
    L += ["## 1. Lag removal", "", "Lag RMSE [mm] (mean signed lag [mm], + = behind) per path type and speed:", "",
          "| path type | " + " | ".join(f"NMPC {v:.2f} | OF-NMPC {v:.2f}" for _, v in ec.SPEEDS) + " |",
          "|---|" + "---|---|" * len(ec.SPEEDS)]
    for typ in ec.TYPE_EN.values():
        L.append(f"| {typ} | " + " | ".join(
            f"{b1[('speed', v, typ, c)][4]:.2f} ({b1[('speed', v, typ, c)][5]:+.2f})" for _, v in ec.SPEEDS
            for c in ("nmpc", "ofnmpc")) + " |")
    L += ["", "Lag RMSE [mm] (mean signed lag) against the mass scale, mean over the 10 paths, 0.10 m/s:", "",
          "| controller | " + " | ".join(f"{m:g}" for m in ec.rrob.MASS) + " |", "|---|" + "---|" * len(ec.rrob.MASS)]
    for c in ("nmpc", "ofnmpc"):
        L.append(f"| {ec.LABEL[c]} | " + " | ".join(f"{b1[('mass', m, 'all', c)][4]:.2f} "
                                                    f"({b1[('mass', m, 'all', c)][5]:+.2f})" for m in ec.rrob.MASS) + " |")

    # 2. d_hat vs law, 4. noise, scatter
    rows2, rows4, scat = [], [], []
    for kind, label, ms, files in groups():
        Dh, Lw, Lf, ratios, std_, hp = [], [], [], [], [], []
        for f in files:
            lg = ec.load(f)
            m = ec.steady_mask(lg)
            dh, lw = ec.dhat(lg), ec.law_force_on_robot(ec.body_velocity(lg), ms)
            Dh.append(dh[m]), Lw.append(lw[m]), Lf.append(law_filtered(lw)[m])
            ratios.append(np.sum(dh[m] * lw[m], 0) / np.maximum(np.sum(lw[m] ** 2, 0), 1e-30))
            std_.append(dh[m].std(0))
            hp.append(np.sqrt(np.mean((dh - np.stack([moving_mean(dh[:, j], 41) for j in range(3)], 1))[m] ** 2, 0)))
            for k in np.where(m)[0][::4]:
                scat.append([kind, label, os.path.basename(f)[:-4], lg["t"][k], *dh[k], *lw[k]])
        Dh, Lw, Lf = np.concatenate(Dh), np.concatenate(Lw), np.concatenate(Lf)
        kpool = np.sum(Dh * Lw, 0) / np.maximum(np.sum(Lw ** 2, 0), 1e-30)
        r2 = 1 - np.sum((Dh - kpool * Lw) ** 2, 0) / np.maximum(np.sum((Dh - Dh.mean(0)) ** 2, 0), 1e-30)
        kf = np.sum(Dh * Lf, 0) / np.maximum(np.sum(Lf ** 2, 0), 1e-30)
        r2f = 1 - np.sum((Dh - kf * Lf) ** 2, 0) / np.maximum(np.sum((Dh - Dh.mean(0)) ** 2, 0), 1e-30)
        ratios = np.array(ratios)
        rows2.append([kind, label, ms, len(files), len(Dh), *Dh.mean(0), *Lw.mean(0), *np.sqrt(np.mean(Lw ** 2, 0)),
                      *kpool, *ratios.std(0, ddof=1), *r2, *kf, *r2f])
        rows4.append([kind, label, *np.mean(std_, 0), *np.mean(hp, 0)])
    hdr2 = ["group_kind", "group", "mass_scale", "n_paths", "n_samples"] + [f"dhat_mean_{a}" for a in AX] + \
        [f"law_mean_{a}" for a in AX] + [f"law_rms_{a}" for a in AX] + [f"ratio_ls_{a}" for a in AX] + \
        [f"ratio_ls_std_over_paths_{a}" for a in AX] + [f"r2_{a}" for a in AX] + \
        [f"ratio_ls_filtered_law_{a}" for a in AX] + [f"r2_filtered_law_{a}" for a in AX]
    ec.write_csv(os.path.join(D, "dhat_vs_law.csv"), hdr2, rows2)
    L += ["", "## 2. d̂ against the identified resistance law", "",
          "Law: the body-frame fit (results/thesis/02_rolling_resistance/fit_coefficients.json, model_rr.body_law_from_fit)"
          " evaluated at the measured body velocity with mg × the run's mass scale, as the force it exerts ON the robot "
          "(−w_rr; d̂ is a force on the robot, so d̂ ≈ −w_rr if the resistance is the only model error). Steady samples "
          "(evalcore.steady_mask). k = least-squares ratio d̂/law through the origin, pooled over the group (± std of "
          "the per-path k), R² of d̂ ≈ k·law. k_f, R²_f: the same against the law passed through the estimator's own "
          "update (law_filtered: f_k = f_k−1 + λ(law − f_k−1), f_0 = 0, time constant T/λ = 2.5 s). Units N, N, N m.",
          "",
          "| group | paths | d̂_ξ mean / law_ξ mean | k_ξ (± std) | R²_ξ | k_f,ξ / R²_f,ξ | d̂_η mean / law_η mean | "
          "k_η (± std) | R²_η | k_f,η / R²_f,η | d̂_ψ mean / law_ψ mean | law_ψ RMS |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows2:
        L.append(f"| {r[1]} | {r[3]} | {r[5]:.3f} / {r[8]:.3f} | {r[14]:.2f} (± {r[17]:.2f}) | {r[20]:.2f} | "
                 f"{r[23]:.2f} / {r[26]:.2f} | {r[6]:.3f} / {r[9]:.3f} | {r[15]:.2f} (± {r[18]:.2f}) | {r[21]:.2f} | "
                 f"{r[24]:.2f} / {r[27]:.2f} | {r[7]:.4f} / {r[10]:.4f} | {r[13]:.4f} |")
    ec.write_csv(os.path.join(D, "fig_b_dhat_vs_law_scatter.csv"),
                 ["group_kind", "group", "path", "t_s"] + [f"dhat_{a}_{u.replace(' ', '')}" for a, u in zip(AX, UNIT)]
                 + [f"law_{a}_{u.replace(' ', '')}" for a, u in zip(AX, UNIT)], scat)

    # 3. convergence
    rows3 = []
    t20 = T * np.log(0.2) / np.log(1 - LAM)
    for f in ec.lane_files(ec.ACC, "ofnmpc_s100"):
        lg = ec.load(f)
        lw = ec.law_force_on_robot(ec.body_velocity(lg))
        ms = ec.steady_mask(lg)
        tol = 0.2 * np.sqrt(np.mean(lw[ms, 0] ** 2))
        m0 = ec.steady_mask(lg, skip=0.0)
        ok = np.abs(ec.dhat(lg)[m0, 0] - lw[m0, 0]) < tol
        okf = np.abs(law_filtered(lw)[m0, 0] - lw[m0, 0]) < tol
        rows3.append([os.path.basename(f)[:-4], tol, ec.held_from(ok, lg["t"][m0]), lg["t"][m0][0],
                      ec.held_from(okf, lg["t"][m0])])
    ec.write_csv(os.path.join(D, "convergence_s100.csv"), ["path", "tolerance_N", "t_converged_s", "t_first_steady_s",
                                                           "t_filtered_law_converged_s"], rows3)
    tc = np.array([r[2] for r in rows3], dtype=float)
    L += ["", "## 3. Convergence of d̂_ξ to the law (accuracy 0.10 m/s, OF-NMPC)", "",
          f"Estimator: T/λ = {T / LAM:.2f} s; nominal time for the error to fall to 20 % from d̂_0 = 0: T·ln 0.2 / "
          f"ln(1 − λ) = {t20:.2f} s. Converged at = the first time from which |d̂_ξ − law_ξ| < tolerance holds until "
          "the end (constant-speed samples outside the corner windows). Last column: the same test for the law passed "
          "through the estimator's own update (law_filtered, no simulation), i.e. when the estimator's first-order "
          "dynamics alone would let d̂ enter the band on this path.", "",
          "| path | tolerance 20 % of RMS law_ξ [N] | d̂_ξ converged at [s] | first steady sample [s] | "
          "law_filtered converged at [s] |", "|---|---|---|---|---|"]
    L += [f"| {r[0]} | {r[1]:.4f} | {ec.fmt(r[2])} | {r[3]:.2f} | {ec.fmt(r[4])} |" for r in rows3]
    tf = np.array([r[4] for r in rows3], dtype=float)
    L.append(f"| **mean (converged paths)** | | {ec.fmt(np.nanmean(tc) if np.isfinite(tc).any() else np.nan)} "
             f"({int(np.isfinite(tc).sum())}/{len(tc)}) | | "
             f"{ec.fmt(np.nanmean(tf) if np.isfinite(tf).any() else np.nan)} ({int(np.isfinite(tf).sum())}/{len(tf)}) |")

    # 4. noise
    ec.write_csv(os.path.join(D, "dhat_noise.csv"), ["group_kind", "group"] + [f"std_{a}" for a in AX]
                 + [f"hp_rms_{a}" for a in AX], rows4)
    L += ["", "## 4. Noise in d̂ (steady samples; mean over the group's paths)", "",
          "std over the run (handoff 3's measure, 0.17 / 0.32 N / 0.004 N m on the tuning paths) and RMS around a "
          "centred 2 s moving mean [N, N, N m]:", "", "| group | std ξ / η / ψ | RMS around 2 s mean ξ / η / ψ |",
          "|---|---|---|"]
    L += [f"| {r[1]} | {r[2]:.3f} / {r[3]:.3f} / {r[4]:.4f} | {r[5]:.3f} / {r[6]:.3f} / {r[7]:.4f} |" for r in rows4]

    # 5. windup
    rows5, rows6 = [], []
    for d in ec.DISTANCES:
        for a in ec.ANGLES:
            for f in ec.lane_files(ec.REC, f"ofnmpc_y{d:03d}_psi{a:03d}"):
                lg = ec.load(f)
                m = ec.metrics.window(lg)
                n = int(m.sum())
                x = ec.dhat(lg)[:n, 0]
                lim = ec.curve_limited(lg)[:n].any(1)
                k_pk = int(np.argmax(np.abs(x)))
                inc = np.diff(np.r_[0.0, x])             # inc[k] = d_hat_k - d_hat_k-1 (d_hat_-1 = 0)
                attr = np.r_[False, lim[:-1]]            # attributed to row k-1
                sgn = np.sign(x[k_pk])
                frac = float(np.sum(inc[:k_pk + 1][attr[:k_pk + 1]]) * sgn / abs(x[k_pk])) if x[k_pk] else np.nan
                rows5.append([d, a, os.path.basename(f)[:-4], lg["t"][k_pk], x[k_pk], frac,
                              float(lim[:k_pk + 1].mean())])
    ec.write_csv(os.path.join(D, "windup_share.csv"),
                 ["distance_cm", "heading_error_deg", "path", "t_peak_s", "dhat_xi_peak_N", "share_of_peak_while_limited",
                  "limited_step_share_until_peak"], rows5)
    L += ["", "## 5. Windup and its cause (recovery runs)", "",
          "Share of the peak |d̂_ξ| accumulated in steps with at least one curve-limited wheel (increments d̂_k − d̂_k−1 "
          "attributed to row k−1's u/τ; signed toward the peak), and the share of steps up to the peak that were "
          "curve-limited; mean over the 6 paths (min – max):", "",
          "| start | t(peak) [s] | peak d̂_ξ [N] | share of the peak while limited | limited steps until the peak |",
          "|---|---|---|---|---|"]
    for d in ec.DISTANCES:
        for a in ec.ANGLES:
            R = np.array([r[3:] for r in rows5 if r[0] == d and r[1] == a], dtype=float)
            L.append(f"| {d} cm, {a}° | {R[:, 0].mean():.2f} | {R[:, 1].mean():+.1f} | {R[:, 2].mean():.3f} "
                     f"({R[:, 2].min():.3f} – {R[:, 2].max():.3f}) | {R[:, 3].mean():.3f} |")
    for c in [c for c, _ in ec.CTLS]:
        for d in ec.DISTANCES:
            for a in ec.ANGLES:
                res = ec.rr.runs(ec.REC, c, d, a)
                for f, r in zip(ec.lane_files(ec.REC, f"{c}_y{d:03d}_psi{a:03d}"), res):
                    lg = ec.load(f)
                    m = ec.metrics.window(lg)
                    t, s = lg["t"][m], ec.slip_rms(lg)[m]
                    lim = ec.curve_limited(lg)[m].any(1)
                    ts = r["ts"]
                    if c == "ofnmpc":
                        x = ec.dhat(lg)[m, 0]
                        tpk = t[int(np.argmax(np.abs(x)))]
                    else:
                        tpk = np.nan
                    tr = t < ts if np.isfinite(ts) else np.ones_like(t, bool)
                    rows6.append([c, d, a, os.path.basename(f)[:-4], ts,
                                  float(s[t <= tpk].mean()) if np.isfinite(tpk) else np.nan,
                                  float(s[tr].mean()), float(s[~tr].mean()) if (~tr).any() else np.nan,
                                  float(s[lim].mean()) if lim.any() else np.nan,
                                  float(s[~lim].mean()) if (~lim).any() else np.nan])
    ec.write_csv(os.path.join(D, "slip_indicator.csv"),
                 ["controller", "distance_cm", "heading_error_deg", "path", "settling_time_s",
                  "slip_rms_until_dhat_peak_rad_s", "slip_rms_transient_rad_s", "slip_rms_tracking_rad_s",
                  "slip_rms_limited_steps_rad_s", "slip_rms_unlimited_steps_rad_s"], rows6)
    acc_slip = {c: float(np.mean([ec.slip_rms(ec.load(f))[ec.metrics.window(ec.load(f))].mean()
                                  for f in ec.lane_files(ec.ACC, f"{c}_s100")])) for c, _ in ec.CTLS}
    L += ["", "Slip indicator: mean over the steps of the RMS over the wheels of (measured wheel speed − W ν_measured) "
          "[rad/s]; transient = until the settling time (whole run if not settled), tracking = after it; mean over the "
          "6 paths × 4 heading errors per distance. Reference: the accuracy runs at 0.10 m/s (pure tracking).", "",
          "| controller | distance | until the d̂ peak | transient | tracking | curve-limited steps | other steps | "
          "accuracy 0.10 m/s |", "|---|---|---|---|---|---|---|---|"]
    for c in [c for c, _ in ec.CTLS]:
        for d in ec.DISTANCES:
            R = np.array([r[5:] for r in rows6 if r[0] == c and r[1] == d], dtype=float)
            mu = [np.nanmean(R[:, j]) if np.isfinite(R[:, j]).any() else np.nan for j in range(5)]
            L.append(f"| {ec.LABEL[c]} | {d} cm | {ec.fmt(mu[0], 3)} | {ec.fmt(mu[1], 3)} | {ec.fmt(mu[2], 3)} | "
                     f"{ec.fmt(mu[3], 3)} | {ec.fmt(mu[4], 3)} | {acc_slip[c]:.3f} |")

    # wheel speed at the end of each curve-limited step (tau is read after the step: the last physics substep)
    W = ec.robot_params().W
    rows8 = []
    for c in [c for c, _ in ec.CTLS] + ["ofnmpc_peak"]:
        cc = "ofnmpc" if c == "ofnmpc_peak" else c
        for d in ec.DISTANCES:
            n = n_w = n_k = n_mid = 0
            wmax = kmax = 0.0
            for a in ec.ANGLES:
                for f in ec.lane_files(ec.REC, f"{cc}_y{d:03d}_psi{a:03d}"):
                    lg = ec.load(f)
                    m = ec.metrics.window(lg)
                    if c == "ofnmpc_peak":
                        nn = int(m.sum())
                        k_pk = int(np.argmax(np.abs(ec.dhat(lg)[:nn, 0])))
                        m = m & (np.arange(len(m)) < k_pk)
                    w, wk = np.abs(ec.Wm(lg)), np.abs(ec.body_velocity(lg) @ W.T)
                    w_end, wk_end = np.r_[w[1:], w[-1:]], np.r_[wk[1:], wk[-1:]]   # speeds at the end of step k
                    sel = ec.curve_limited(lg) & m[:, None]
                    sel[-1] = False
                    n += int(sel.sum())
                    n_w += int((w_end[sel] >= W_NOLOAD).sum())
                    n_mid += int(((w_end[sel] >= W_FULL) & (w_end[sel] < W_NOLOAD)).sum())
                    n_k += int((wk_end[sel] >= W_NOLOAD).sum())
                    if m.any():
                        wmax, kmax = max(wmax, float(w[m].max())), max(kmax, float(wk[m].max()))
            rows8.append([c, d, n, n_w / n if n else np.nan, n_mid / n if n else np.nan, n_k / n if n else np.nan,
                          wmax, kmax])
    ec.write_csv(os.path.join(D, "limited_wheel_speeds.csv"),
                 ["controller", "distance_cm", "limited_wheel_steps", "share_w_end_ge_8.06", "share_w_end_2.8_to_8.06",
                  "share_W_nu_end_ge_8.06", "max_abs_w_rad_s", "max_abs_W_nu_rad_s"], rows8)
    L += ["", "Wheel speed in the curve-limited wheel-steps (recovery, metrics.window rows, 4 heading errors × 6 paths "
          "pooled per distance). τ is the applied torque at the last physics substep of the control step, so the speed "
          f"it belongs to is the next row's w. Actuator model (own_mecanum.py): full {1.95} N m below {W_FULL} rad/s, "
          f"3.0 (1 − |w| / {W_NOLOAD}) N m above, zero from the no-load speed {W_NOLOAD} rad/s on, for torque toward the motion (braking torque only ≤ 1.95 N m). Shares of the limited "
          "wheel-steps with the measured end-of-step speed |w| ≥ 8.06 rad/s, with 2.8 ≤ |w| < 8.06 rad/s, and with the "
          "speed implied by the measured body velocity |Wν| ≥ 8.06 rad/s; maximum |w| and |Wν| over the rows:", "",
          "| controller | distance | limited wheel-steps | |w| ≥ 8.06 | 2.8 ≤ |w| < 8.06 | |Wν| ≥ 8.06 | max |w| [rad/s] | "
          "max |Wν| [rad/s] |", "|---|---|---|---|---|---|---|---|"]
    for r in rows8:
        lab = "OF-NMPC (until the d̂_ξ peak)" if r[0] == "ofnmpc_peak" else ec.LABEL[r[0]]
        L.append(f"| {lab} | {r[1]} cm | {r[2]} | {ec.fmt(r[3], 3)} | {ec.fmt(r[4], 3)} | {ec.fmt(r[5], 3)} | "
                 f"{r[6]:.1f} | {r[7]:.1f} |")

    # figure (a): circle 0.10 m/s
    rows7 = []
    lgs = {c: ec.load(os.path.join(ec.ACC, f"{c}_s100", "shapes_circle.csv")) for c in ("nmpc", "ofnmpc")}
    n = min(len(lg["t"]) for lg in lgs.values())
    lag = {}
    for c, lg in lgs.items():
        ph = np.arctan2(lg["vy_ref"], lg["vx_ref"])
        lag[c] = -(np.cos(ph) * (lg["x"] - lg["x_ref"]) + np.sin(ph) * (lg["y"] - lg["y_ref"])) * 1e3
    of = lgs["ofnmpc"]
    lw = ec.law_force_on_robot(ec.body_velocity(of))
    dh = ec.dhat(of)
    lf = law_filtered(lw)
    for k in range(n):
        rows7.append([of["t"][k], lag["nmpc"][k], lag["ofnmpc"][k], dh[k, 0], dh[k, 1], lw[k, 0], lw[k, 1], lf[k, 0],
                      lf[k, 1]])
    ec.write_csv(os.path.join(D, "fig_a_circle_s100_timeseries.csv"),
                 ["t_s", "lag_nmpc_mm", "lag_ofnmpc_mm", "dhat_xi_N", "dhat_eta_N", "law_xi_N", "law_eta_N",
                  "law_filtered_xi_N", "law_filtered_eta_N"], rows7)
    ec.write_md(os.path.join(D, "tables.md"), L)
    figures(rows7, scat)
    print("\n".join(L))


def figures(rows7, scat):
    plt = ec.plt_setup()
    r = np.array(rows7, dtype=float)
    fig, axs = plt.subplots(2, 1, figsize=(ec.common.FULL_W, 9 * ec.common.CM), sharex=True)
    axs[0].plot(r[:, 0], r[:, 1], color=ec.COLOR["nmpc"], lw=0.8, label="NMPC")
    axs[0].plot(r[:, 0], r[:, 2], color=ec.COLOR["ofnmpc"], lw=0.8, label="OF-NMPC")
    axs[0].set_ylabel("lag [mm]")
    axs[0].legend(fontsize=6)
    axs[1].plot(r[:, 0], r[:, 3], color=ec.COLOR["ofnmpc"], lw=0.8, label="$\\hat d_\\xi$")
    axs[1].plot(r[:, 0], r[:, 4], color=ec.COLOR["ofnmpc"], lw=0.8, ls="--", label="$\\hat d_\\eta$")
    axs[1].plot(r[:, 0], r[:, 5], color="0.3", lw=0.8, label="law $\\xi$")
    axs[1].plot(r[:, 0], r[:, 6], color="0.3", lw=0.8, ls="--", label="law $\\eta$")
    axs[1].set_ylabel("force on the robot [N]")
    axs[1].set_xlabel("time [s]")
    axs[1].legend(fontsize=6, ncol=4)
    ec.save(fig, SUB, "fig_a_circle_s100_timeseries")
    s = np.array([x[4:] for x in scat], dtype=float)
    kinds = np.array([x[0] for x in scat])
    fig, axs = plt.subplots(1, 3, figsize=(ec.common.FULL_W, 5.5 * ec.common.CM))
    for j, (a, u) in enumerate(zip(AX, UNIT)):
        for kd, col in (("friction", "#cccccc"), ("mass", "#888888"), ("accuracy", ec.COLOR["ofnmpc"])):
            sel = kinds == kd
            axs[j].plot(s[sel, 3 + j], s[sel, j], ".", ms=1, color=col, label=kd)
        lim = np.nanmax(np.abs(s[:, [j, 3 + j]]))
        axs[j].plot([-lim, lim], [-lim, lim], color="k", lw=0.5)
        axs[j].set_xlabel(f"law $\\{a}$ [{u}]")
        axs[j].set_ylabel(f"$\\hat d_\\{a}$ [{u}]")
    axs[0].legend(fontsize=5, markerscale=5)
    ec.save(fig, SUB, "fig_b_dhat_vs_law_scatter")


if __name__ == "__main__":
    main()
