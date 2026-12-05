"""Task 1 analysis: measures, table and figures from a t1_sim_verification.py run (raw.npz).

Per run, steady part only (t >= --discard s after the start of the ramp):
  nu_act        mean actual body velocity (base_link, body frame)
  nu_kin        mean kinematic prediction from the ACTUAL joint velocities, nu_kin = W+ phi_dot (W+ = (W^T W)^-1 W^T)
  dir_err       direction of the actual translation minus the commanded direction [deg] (also vs nu_kin's direction)
  slip          s = 1 - |v_act| / |v_kin|  (rotation: 1 - psi_dot_act / psi_dot_kin)
  R_eff         R (1 - s);  sag = R - axle height (base height + WHEEL_Z), R_geo = R - sag
  heading drift (psi_end - psi_start) / distance travelled [deg/m] (translations)
  cond_rms      RMS of phi_dot_4 - (phi_dot_1 + phi_dot_2 - phi_dot_3) from the actual joint velocities [rad/s]
  ripple        relative ripple RMS(detrended) / |mean| of the wheel speeds (360 Hz and 50 ms samples) and of the speed
                of C; amplitude spectrum peaks vs f_roll = 9 |phi_dot| / (2 pi)
All wheel speeds in this file are the ACTUAL joint velocities from Isaac unless the column says "cmd" or "kin".

    python experiments/thesis/t1_analyze.py --run results/thesis/01_sim_verification/runs/<id>
"""
import argparse
import csv
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
from mpc import params  # noqa: E402

N_ROLLERS = 9
WHEEL_Z = -0.0415   # own_mecanum.WHEEL_Z: axle below the base_link origin [m]


def spectrum(x, dt):
    """One-sided amplitude spectrum of the detrended signal x (Hann window, amplitude-corrected)."""
    x = x - np.polyval(np.polyfit(np.arange(len(x)), x, 1), np.arange(len(x)))
    win = np.hanning(len(x))
    X = np.fft.rfft(x * win)
    amp = 2.0 * np.abs(X) / win.sum()
    return np.fft.rfftfreq(len(x), dt), amp


def detrended_rms(x):
    i = np.arange(len(x))
    return float(np.std(x - np.polyval(np.polyfit(i, x, 1), i)))


def analyze_run(d, i, p, discard):
    t = d["t"]
    m = t >= discard
    dt = float(d["physics_dt"])
    dec = int(d["decimation"])
    motion = str(d["motion"][i])
    nu = d["nu"][i, m]
    w = d["w"][i, m]
    pose = d["pose"][i, m]
    Wp = p.G_pinv.T                                         # W+ (3x4)
    nu_kin = w @ Wp.T
    nu_cmd = d["nu_cmd"][i]
    r = {"motion": motion, "direction": int(d["direction"][i]), "v_cmd_m_s": float(d["speed"][i])}
    r.update({f"nu_act_{k}": float(nu[:, j].mean()) for j, k in enumerate(("xi", "eta", "psidot"))})
    r.update({f"nu_kin_{k}": float(nu_kin[:, j].mean()) for j, k in enumerate(("xi", "eta", "psidot"))})
    r.update({f"nu_cmd_{k}": float(nu_cmd[j]) for j, k in enumerate(("xi", "eta", "psidot"))})
    wm = w.mean(0)
    r.update({f"w{j + 1}_mean": float(wm[j]) for j in range(4)})
    r.update({f"w{j + 1}_cmd": float(d["w_cmd"][i, j]) for j in range(4)})
    if motion == "rotation":
        r["dir_err_deg"] = np.nan
        r["dir_err_vs_kin_deg"] = np.nan
        r["slip"] = 1.0 - nu[:, 2].mean() / nu_kin[:, 2].mean()
        r["speed_act"] = abs(nu[:, 2].mean())
        r["speed_kin"] = abs(nu_kin[:, 2].mean())
        r["translation_of_C_mm_s"] = float(np.hypot(*nu[:, :2].mean(0)) * 1e3)
        r["heading_drift_deg_per_m"] = np.nan
    else:
        va, vk, vc = nu[:, :2].mean(0), nu_kin[:, :2].mean(0), nu_cmd[:2]
        ang = lambda a, b: np.degrees(np.arctan2(a[0] * b[1] - a[1] * b[0], a @ b))  # angle from b to a
        r["dir_err_deg"] = float(ang(va, vc))
        r["dir_err_vs_kin_deg"] = float(ang(va, vk))
        r["slip"] = float(1.0 - np.linalg.norm(va) / np.linalg.norm(vk))
        r["speed_act"] = float(np.linalg.norm(va))
        r["speed_kin"] = float(np.linalg.norm(vk))
        r["translation_of_C_mm_s"] = np.nan
        dist = np.sum(np.hypot(*np.diff(pose[:, :2], axis=0).T))
        dpsi = np.unwrap(pose[:, 2])
        r["heading_drift_deg_per_m"] = float(np.degrees(dpsi[-1] - dpsi[0]) / dist)
    r["yaw_rate_mean_deg_s"] = float(np.degrees(nu[:, 2].mean())) if motion != "rotation" else np.nan
    r["R_eff_mm"] = p.R * (1.0 - r["slip"]) * 1e3
    sag = p.R - (d["z"][i, m] + WHEEL_Z)
    r["sag_mm"] = float(sag.mean() * 1e3)
    r["R_minus_sag_mm"] = (p.R - sag.mean()) * 1e3
    cond = w[:, 3] - (w[:, 0] + w[:, 1] - w[:, 2])
    r["cond_rms_rad_s"] = float(np.sqrt(np.mean(cond ** 2)))
    r["cond_mean_rad_s"] = float(cond.mean())
    r["cond_rms_rel"] = r["cond_rms_rad_s"] / float(np.abs(wm).max())
    u = d["u_cmd"][i, m]
    r.update({f"u{j + 1}_mean_mNm": float(u[:, j].mean() * 1e3) for j in range(4)})
    r["u_null_mean_mNm"] = float((u @ params.NULL_TORQUE / 2.0).mean() * 1e3)     # n^T u / |n|, |n| = 2
    # ripple of the turning wheels (|mean| > 0.5 rad/s), 360 Hz and the 50 ms samples the controller would see
    turning = np.where(np.abs(wm) > 0.5)[0]
    rel360 = [detrended_rms(w[:, j]) / abs(wm[j]) for j in turning]
    rel50 = [detrended_rms(w[::dec, j]) / abs(wm[j]) for j in turning]
    r["ripple_wheel_rel_360Hz"] = float(np.mean(rel360))
    r["ripple_wheel_rel_50ms"] = float(np.mean(rel50))
    spd = np.hypot(nu[:, 0], nu[:, 1]) if motion != "rotation" else np.abs(nu[:, 2])
    r["ripple_body_rel_360Hz"] = detrended_rms(spd) / abs(spd.mean())
    r["ripple_body_rel_50ms"] = detrended_rms(spd[::dec]) / abs(spd.mean())
    # spectra: peak frequency of the wheel speed (0.5 Hz .. Nyquist) and the amplitude at f_roll
    j0 = turning[0]
    f, a = spectrum(w[:, j0], dt)
    f_roll = N_ROLLERS * abs(wm[j0]) / (2 * np.pi)
    band = f > 0.5
    r["f_roll_Hz"] = float(f_roll)
    r["wheel_peak_Hz"] = float(f[band][np.argmax(a[band])])
    near = np.abs(f - f_roll) < 0.15 * f_roll
    r["wheel_amp_at_f_roll_rad_s"] = float(a[near].max())
    r["wheel_amp_at_f_roll_rel"] = r["wheel_amp_at_f_roll_rad_s"] / abs(wm[j0])
    fb, ab = spectrum(spd, dt)
    r["body_peak_Hz"] = float(fb[band][np.argmax(ab[band])])
    r["body_amp_at_f_roll_rel"] = float(ab[np.abs(fb - f_roll) < 0.15 * f_roll].max() / abs(spd.mean()))
    return r


def effective_roller_angle(rows, p):
    """Kinematic gains k = |v_act| / |v_kin| of forward and lateral motion (both directions, all speeds) explained by a
    rolling radius R' = s R and a projected roller angle delta' in the constraint V.gamma = R phi_dot cos(45 deg):
    k_fwd = s / (sqrt2 cos delta'), k_lat = s / (sqrt2 sin delta')  ->  tan delta' = k_fwd / k_lat. Then predicts the
    rotation gain (l cos delta' + rho sin delta' instead of (rho + l) / sqrt2) and the diagonal gain (2 driven wheels,
    cos delta' + sin delta' instead of sqrt2) for comparison with the measurement."""
    k = {m: np.mean([1 - r["slip"] for r in rows if r["motion"] == m]) for m in ("forward", "lateral", "rotation",
                                                                                 "diagonal")}
    dl = np.arctan2(k["forward"], k["lateral"])
    s = np.sqrt(2) * k["forward"] * np.cos(dl)
    k_rot = s * (p.rho + p.l) / np.sqrt(2) / (p.l * np.cos(dl) + p.rho * np.sin(dl))
    k_diag = s * np.sqrt(2) / (np.cos(dl) + np.sin(dl))
    return {"k_measured": k, "delta_eff_deg": float(np.degrees(dl)), "radius_scale": float(s),
            "k_rotation_predicted": float(k_rot), "k_diagonal_predicted": float(k_diag)}


def fig_paths(d, rows, p, out, v=0.10):
    plt = common.setup_matplotlib()
    fig, axs = plt.subplots(2, 2, figsize=(common.FULL_W, 12.5 * common.CM))
    for ax, motion in zip(axs.flat, ("forward", "lateral", "diagonal", "rotation")):
        for i in range(len(d["motion"])):
            if d["motion"][i] != motion or abs(d["speed"][i] - v) > 1e-9:
                continue
            pose = d["pose"][i]
            sgn = int(d["direction"][i])
            col = common.MOTION_COLORS[motion]
            ls = "-" if sgn > 0 else "--"
            ax.plot(pose[:, 0] * 1e3, pose[:, 1] * 1e3, ls, color=col, label=f"{'+' if sgn > 0 else '−'} direction")
            # commanded direction (body frame at the start = world, psi(0) ~ 0): arrow from the origin
            nc = d["nu_cmd"][i]
            if motion != "rotation":
                L = 0.3 * max(1e-9, np.abs(pose[:, :2]).max()) * 1e3
                dvec = nc[:2] / np.linalg.norm(nc[:2]) * L
                ax.annotate("", xy=dvec, xytext=(0, 0),
                            arrowprops=dict(arrowstyle="->", color=common.OKABE_ITO["grey"], lw=0.8))
            # heading at a few points: short line along xi
            idx = np.linspace(0, len(pose) - 1, 6).astype(int)
            hl = 15.0 if motion != "rotation" else 25.0
            for k in idx:
                x, y, psi = pose[k, 0] * 1e3, pose[k, 1] * 1e3, pose[k, 2]
                ax.plot([x, x + hl * np.cos(psi)], [y, y + hl * np.sin(psi)], ls, color=col, lw=0.6, alpha=0.8)
                ax.plot(x, y, "o", ms=2, color=col)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("X in mm")
        ax.set_ylabel("Y in mm")
        ax.text(0.02, 0.96, motion, transform=ax.transAxes, va="top", fontsize=8)
        ax.legend(loc="lower right", fontsize=7)
    return common.save_fig(fig, out, "fig_elementary_paths")


def fig_ripple(d, p, out, discard, v=0.10, motions=("forward", "lateral"), wheel=0):
    plt = common.setup_matplotlib()
    fig, axs = plt.subplots(len(motions), 2, figsize=(common.FULL_W, 5.2 * len(motions) * common.CM),
                            gridspec_kw={"width_ratios": [1.3, 1]})
    axs = np.atleast_2d(axs)
    t = d["t"]
    dt = float(d["physics_dt"])
    dec = int(d["decimation"])
    for row, motion in enumerate(motions):
        i = next(i for i in range(len(d["motion"])) if d["motion"][i] == motion and d["direction"][i] > 0
                 and abs(d["speed"][i] - v) < 1e-9)
        m = t >= discard
        w = d["w"][i, m, wheel]
        tt = t[m]
        win = tt < tt[0] + 2.0
        ax = axs[row, 0]
        ax.plot(tt[win], w[win], color=common.WHEEL_COLORS[wheel], lw=0.8, label=f"actual $\\dot\\varphi_{wheel + 1}$ (360 Hz)")
        ax.plot(tt[win][::dec], w[win][::dec], "o", ms=2.5, color=common.OKABE_ITO["black"], label="50 ms samples")
        ax.plot(tt[win], d["w_ref"][i, m, wheel][win], color=common.MODEL_COLORS["command"], lw=1.0, ls="--",
                label="command")
        ax.set_xlabel("time in s")
        ax.set_ylabel("wheel speed in rad/s")
        ax.text(0.02, 0.04, motion, transform=ax.transAxes, fontsize=8)
        if row == 0:
            fig.legend(*ax.get_legend_handles_labels(), loc="outside upper center", ncol=3, fontsize=7)
        f, a = spectrum(w, dt)
        f_roll = N_ROLLERS * abs(w.mean()) / (2 * np.pi)
        ax = axs[row, 1]
        ax.semilogy(f, a, color=common.WHEEL_COLORS[wheel], lw=0.8)
        for h in (1, 2, 3):
            ax.axvline(h * f_roll, color=common.OKABE_ITO["grey"], ls=":", lw=0.8)
        ax.text(f_roll, ax.get_ylim()[1], " $f_\\mathrm{roll}$", va="top", fontsize=8, color=common.OKABE_ITO["grey"])
        ax.set_xlim(0, min(4.5 * f_roll, 1 / (2 * dt)))
        ax.set_xlabel("frequency in Hz")
        ax.set_ylabel("amplitude in rad/s")
    return common.save_fig(fig, out, "fig_wheel_ripple")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--discard", type=float, default=3.0, help="seconds from the start of the ramp left out")
    ap.add_argument("--out", default=os.path.join(common.RESULTS, "01_sim_verification"))
    args = ap.parse_args()
    d = dict(np.load(os.path.join(args.run, "raw.npz")))
    p = params.from_urdf(common.URDF)
    rows = [analyze_run(d, i, p, args.discard) for i in range(len(d["motion"]))]
    os.makedirs(args.out, exist_ok=True)
    keys = list(rows[0])
    for path in (os.path.join(args.out, "table_elementary_motions.csv"), os.path.join(args.run, "table.csv")):
        with open(path, "w", newline="") as f:
            wr = csv.DictWriter(f, keys)
            wr.writeheader()
            for r in rows:
                wr.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in r.items()})
    figs = [fig_paths(d, rows, p, args.out), fig_ripple(d, p, args.out, args.discard)]
    eff = effective_roller_angle(rows, p)
    common.write_json(os.path.join(args.out, "analysis.json"), {"run": args.run, "discard_s": args.discard,
                                                                 "figures": figs, "effective_roller_angle": eff,
                                                                 "rows": rows})
    print("effective roller angle:", eff)
    for r in rows:
        print(f"{r['motion']:9s} {r['direction']:+d} v={r['v_cmd_m_s']:.2f}: dir_err {r['dir_err_deg']:7.3f} deg, "
              f"slip {r['slip'] * 100:6.2f} %, R_eff {r['R_eff_mm']:.3f} mm, sag {r['sag_mm']:.3f} mm, "
              f"drift {r['heading_drift_deg_per_m']:7.2f} deg/m, cond {r['cond_rms_rad_s']:.3f} rad/s, "
              f"ripple {r['ripple_wheel_rel_360Hz'] * 100:.1f} %/{r['ripple_body_rel_360Hz'] * 100:.1f} %, "
              f"f_roll {r['f_roll_Hz']:.2f} Hz peak {r['wheel_peak_Hz']:.2f} Hz, u {[round(r[f'u{j}_mean_mNm'], 2) for j in range(1, 5)]}")


if __name__ == "__main__":
    main()
