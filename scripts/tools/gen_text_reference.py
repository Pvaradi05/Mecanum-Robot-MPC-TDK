"""Demo reference: the word MOGI in joined handwriting, one continuous stroke for the robot to drive (and draw).

The letters are hand-placed control points (cap height 1, upright), joined by C2 cubic splines through them
(centripetal parameterisation); a stroke ends where the pen would turn back (a cusp, e.g. the bottoms of the M) or turn
a corner, and the reference comes to rest there. The word is slanted (x += --slant * y) and scaled to --height.

Speed: --speed on the straight parts, slower in tight turns (|a_lat| = v^2 kappa <= --a_lat), at rest at the start, the
end and every stroke joint, |dv/dt| <= --a_max (forward-backward pass of tools/gen_dynamic_references.py), within the
wheel-speed limit of the fixed heading. Heading fixed (psi_r = 0): the mecanum robot writes sideways as well.

Columns: t, X, Y, theta, vx, vy, omega, tau_1..tau_4 (mpc/tables.py path_table: inverse dynamics on the samples,
step-averaged over the MPC's T), as the other test sets, so eval_tracking.py / play_shapes.py run it for every
controller.

    python scripts/tools/gen_text_reference.py --out logs/videos/demo/mogi_ref [--plot logs/videos/demo/mogi_ref.png]
"""

import argparse
import os
import sys

import numpy as np
from scipy.interpolate import make_interp_spline

sys.path.insert(0, os.path.dirname(__file__))
from gen_dynamic_references import (  # noqa: E402
    URDF,
    forward_backward,
    sample_times,
    wheel_per_speed,
)

_PKG = os.path.join(os.path.dirname(__file__), "..", "..", "source", "mecanum_tracking_ws", "mecanum_tracking_ws")
sys.path.insert(0, _PKG)
from mpc import motor, params, tables  # noqa: E402


def _ellipse(cx, cy, rx, ry, deg_from, deg_to, step=15.0):
    th = np.radians(np.arange(deg_from, deg_to + 1e-9 * np.sign(deg_to - deg_from), step * np.sign(deg_to - deg_from)))
    return [(cx + rx * np.cos(t), cy + ry * np.sin(t)) for t in th]


def strokes_mogi() -> list[np.ndarray]:
    """Control points of the strokes (cap height 1, upright, baseline y = 0); consecutive strokes share their joint."""
    m1 = [(0.00, 0.00), (0.04, 0.30), (0.11, 0.66), (0.20, 0.92), (0.31, 1.00), (0.40, 0.92), (0.44, 0.68),
          (0.45, 0.34), (0.45, 0.00)]
    # the joint to the O runs up its left side (on the ellipse, so that the O drawn back over it covers it)
    o_cx, o_cy, o_rx, o_ry = 1.52, 0.50, 0.34, 0.50
    m2 = [(0.45, 0.00), (0.47, 0.34), (0.52, 0.70), (0.60, 0.93), (0.71, 1.00), (0.80, 0.92), (0.84, 0.68),
          (0.85, 0.34), (0.87, 0.10), (0.94, 0.01), (1.04, 0.02), (1.14, 0.08)] + _ellipse(
              o_cx, o_cy, o_rx, o_ry, 215, 100)
    # O: from the top counterclockwise, one lap, a small loop inside the top, out over the top-right and along the top
    # of the G (on its ellipse again)
    g_cx, g_cy, g_rx, g_ry = 2.42, 0.50, 0.34, 0.50
    o = _ellipse(o_cx, o_cy, o_rx, o_ry, 100, 460) + [
        (1.40, 0.955), (1.36, 0.89), (1.39, 0.81), (1.48, 0.78), (1.58, 0.82), (1.66, 0.91), (1.73, 1.00),
        (1.82, 1.05), (1.94, 1.06), (2.06, 1.04), (2.18, 0.995)] + _ellipse(g_cx, g_cy, g_rx, g_ry, 110, 50, 20)
    # G: back along its top, counterclockwise down and round, up the right side, a loop for the bar, down to the
    # baseline into the foot of the I
    g = _ellipse(g_cx, g_cy, g_rx, g_ry, 50, 330) + [
        (2.75, 0.32), (2.77, 0.42), (2.73, 0.51), (2.64, 0.55), (2.54, 0.53), (2.49, 0.46), (2.54, 0.40),
        (2.66, 0.37), (2.80, 0.35), (2.90, 0.28), (2.98, 0.15), (3.06, 0.04), (3.16, 0.00), (3.30, 0.00),
        (3.45, 0.00)]
    # I: back along the foot to the stem, up, the top bar out to the left and back to the right
    i1 = [(3.45, 0.00), (3.35, 0.00), (3.25, 0.00)]
    i2 = [(3.25, 0.00), (3.25, 0.33), (3.25, 0.66), (3.25, 1.00)]
    i3 = [(3.25, 1.00), (3.15, 1.00), (3.05, 1.00)]
    i4 = [(3.05, 1.00), (3.20, 1.00), (3.35, 1.00), (3.47, 1.00)]
    return [np.array(s, dtype=float) for s in (m1, m2, o, g, i1, i2, i3, i4)]


def spline_stroke(pts: np.ndarray, ds: float) -> tuple[np.ndarray, np.ndarray]:
    """Dense samples (~ds apart) and curvature of the C2 cubic spline through pts (centripetal parameter)."""
    if len(pts) == 2:
        n = max(int(np.ceil(np.linalg.norm(pts[1] - pts[0]) / ds)), 1) + 1
        return np.linspace(pts[0], pts[1], n), np.zeros(n)
    u = np.r_[0.0, np.cumsum(np.sqrt(np.linalg.norm(np.diff(pts, axis=0), axis=1)))]
    k = 3 if len(pts) >= 4 else 2
    spl = make_interp_spline(u, pts, k=k, bc_type="natural" if k == 3 else None)
    fine = np.linspace(0.0, u[-1], 20001)
    xy = spl(fine)
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    sq = np.linspace(0.0, s[-1], max(int(np.ceil(s[-1] / ds)), 1) + 1)
    uq = np.interp(sq, s, fine)
    d1, d2 = spl(uq, 1), spl(uq, 2)
    kappa = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.maximum(np.linalg.norm(d1, axis=1), 1e-12) ** 3
    return spl(uq), kappa


def build_path(height, slant, ds):
    """Dense path (n, 2) [m], its curvature (n,) and the indices of the rests (stroke joints, start, end)."""
    parts, kap, rests, n0 = [], [], [0], 0
    for j, pts in enumerate(strokes_mogi()):
        pts = pts * height
        pts[:, 0] += slant * pts[:, 1]
        xy, kappa = spline_stroke(pts, ds)
        if j > 0:  # the joint is the previous stroke's last sample
            xy, kappa = xy[1:], kappa[1:]
        parts.append(xy)
        kap.append(kappa)
        n0 += len(xy)
        rests.append(n0 - 1)
    path, kappa = np.concatenate(parts), np.concatenate(kap)
    return path - path[0], kappa, np.array(rests)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--height", type=float, default=1.1, help="cap height [m]")
    ap.add_argument("--slant", type=float, default=0.22, help="x += slant * y")
    ap.add_argument("--speed", type=float, default=0.12, help="path speed on the straight parts [m/s]")
    ap.add_argument("--a_lat", type=float, default=0.25, help="lateral acceleration limit in turns [m/s^2]")
    ap.add_argument("--a_max", type=float, default=0.3, help="tangential acceleration limit [m/s^2]")
    ap.add_argument("--alpha", type=float, default=0.9, help="share of the wheel-speed limit v_max")
    ap.add_argument("--dt", type=float, default=0.01, help="table sampling time [s]")
    ap.add_argument("--T", type=float, default=0.05, help="MPC sampling time [s] of the step-averaged torques")
    ap.add_argument("--urdf", default=URDF)
    ap.add_argument("--out", required=True, help="folder of mogi.csv (keep it for this one file: --traj_dir)")
    ap.add_argument("--plot", default=None, help="preview image of the path, coloured by the speed")
    args = ap.parse_args()

    p = params.from_urdf(args.urdf)
    path, kappa, rests = build_path(args.height, args.slant, 0.001)
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    d = np.gradient(path, axis=0)
    phi = np.arctan2(d[:, 1], d[:, 0])
    v_lim = args.alpha * motor.OMEGA_MAX / wheel_per_speed(phi, np.zeros_like(s), p)
    v_lim = np.minimum(v_lim, args.speed)
    v_lim = np.minimum(v_lim, np.sqrt(args.a_lat / np.maximum(np.abs(kappa), 1e-9)))
    v_lim[rests] = 0.0
    v = forward_backward(s, v_lim, args.a_max)
    # time law; s is strictly increasing except at the joints (duplicate samples were dropped above)
    t_s = np.r_[0.0, np.cumsum(2 * np.diff(s) / np.maximum(v[1:] + v[:-1], 1e-12))]
    t = sample_times(t_s[-1], args.dt)
    sq = np.interp(t, t_s, s)
    xy = np.c_[np.interp(sq, s, path[:, 0]), np.interp(sq, s, path[:, 1])]
    table = tables.path_table(t, xy, np.zeros_like(t), p, args.T, periodic=False)

    os.makedirs(args.out, exist_ok=True)
    out = os.path.join(args.out, "mogi.csv")
    tables.save_table(out, table)
    speed = np.hypot(table[:, 4], table[:, 5])
    wheel = np.abs(tables.table_wheel_speeds(table, p)).max()
    tau = np.abs(table[:, 7:11]).max()
    print(f"{out}: {t[-1]:.1f} s, length {s[-1]:.2f} m, extent {np.ptp(path[:, 0]):.2f} x {np.ptp(path[:, 1]):.2f} m, "
          f"{len(rests) - 2} rests, v max {speed.max():.3f} m/s, wheel max {wheel:.2f} rad/s "
          f"(limit {motor.OMEGA_MAX:.2f}), max |u_r| {tau:.3f} N m (limit {motor.U_MAX:.2f}), "
          f"min radius {1 / np.abs(kappa).max() * 100:.1f} cm")
    if tau > motor.U_MAX or wheel > motor.OMEGA_MAX:
        raise SystemExit("the reference exceeds the motor limits")

    if args.plot:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.collections import LineCollection

        fig, ax = plt.subplots(figsize=(14, 5))
        seg = np.stack([xy[:-1], xy[1:]], 1)
        lc = LineCollection(seg, array=speed[:-1], cmap="viridis", linewidths=3)
        ax.add_collection(lc)
        fig.colorbar(lc, ax=ax, label="v [m/s]")
        ax.plot(*path[rests].T, "rx")
        ax.set_aspect("equal")
        ax.autoscale()
        ax.set_title(f"{s[-1]:.1f} m, {t[-1]:.0f} s")
        fig.savefig(args.plot, dpi=110, bbox_inches="tight")
        print(f"plot -> {args.plot}")


if __name__ == "__main__":
    main()
