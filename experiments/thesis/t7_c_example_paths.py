"""Handoff 5, Task C: three example training paths (smooth, tight, polygon) for Fig. 3-5, other than the TDK figure's
(train_own/train_000_fixed, train_own_sharp/sharp_018_tight_fixed, train_own_sharp/sharp_008_polygon_fixed).

Every fixed-heading path of refs/train_own (smooth) and refs/train_own_sharp (tight, polygon) is measured
(example_paths_candidates.csv); one path per kind is chosen by a fixed rule (see choose()):
  smooth   tightest turn radius closest to the 0.2 m limit, among the paths of median-or-shorter length
  tight    the most separate turns tighter than 0.1 m
  polygon  the largest turning angle (closest to the 160 deg limit)
Writes results/thesis/07_figures/fig_example_paths.csv (kind, file, t_s, x_m, y_m, is_start, dir_x, dir_y),
example_paths_table.csv and example_paths_candidates.csv. The preview is drawn with the TDK script
scripts/tools/plot_training_paths.py --paths ... (command printed at the end).

Measures (on the reference tables as stored, columns t, X, Y):
  length            sum of the distances between consecutive samples [m]
  duration          t of the last sample [s] (one lap)
  turn radius       3-point circumradius at arc-length offsets of +-H_STENCIL along the path, resampled to
                    DS_RESAMPLE; exact for points on a circle, so its minimum is the tightest turn radius. Polygons
                    (fixed heading) have sharp corners: their radius is 0 at a corner; reported as 0.
  separate turns    runs of the path with radius < 0.1 m, separated by at least 2 cm of path with radius >= 0.1 m
  turning angle     polygon: the direction of travel changes inside one corner (consecutive steps whose direction
                    change exceeds 1 deg, summed); the largest |sum| over the corners [deg]

    python experiments/thesis/t7_c_example_paths.py
"""
import csv
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
REFS = os.path.join(ROOT, "source", "mecanum_tracking_ws", "mecanum_tracking_ws", "tasks", "manager_based",
                    "mecanum_tracking", "refs")
OUT = os.path.join(ROOT, "results", "thesis", "07_figures")
TDK = {"train_own/train_000_fixed", "train_own_sharp/sharp_018_tight_fixed", "train_own_sharp/sharp_008_polygon_fixed"}
DS_RESAMPLE = 2e-4  # [m]
H_STENCIL = 5e-3  # [m]
TIGHT_R = 0.1  # [m] upper limit of the tight family's tightest radius (thesis text: 2.5-10 cm)
GAP = 0.02  # [m] path between two separate tight turns
LIMITS = {"smooth": "tightest radius >= 0.2 m", "tight": "0.025 m <= tightest radius <= 0.10 m",
          "polygon": "sharp corners, largest turning angle <= 160 deg"}


def load(name):
    t = np.loadtxt(os.path.join(REFS, name + ".csv"), delimiter=",", skiprows=1)
    return t[:, 0], t[:, 1], t[:, 2]


def radius_profile(x, y):
    """Turn radius along the arc length (closed path: periodic stencil)."""
    seg = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    L = s[-1]
    n = int(L / DS_RESAMPLE)
    sq = np.linspace(0.0, L, n, endpoint=False)
    k = int(round(H_STENCIL / (L / n)))

    def at(sv):
        sv = np.mod(sv, L)
        return np.stack([np.interp(sv, s, x), np.interp(sv, s, y)], axis=1)

    a, b, c = at(sq - k * L / n), at(sq), at(sq + k * L / n)
    ab, bc, ca = np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1), np.linalg.norm(a - c, axis=1)
    cross = np.abs((b - a)[:, 0] * (c - a)[:, 1] - (b - a)[:, 1] * (c - a)[:, 0])
    R = ab * bc * ca / np.maximum(2.0 * cross, 1e-15)
    return sq, R, L


def count_turns(sq, R):
    tight = R < TIGHT_R
    if not tight.any():
        return 0
    ds = sq[1] - sq[0]
    gap_n = int(GAP / ds)
    # runs of tight samples, merged across gaps shorter than GAP (periodic)
    idx = np.flatnonzero(tight)
    d = np.diff(np.concatenate([idx, [idx[0] + len(R)]]))
    return int(max(1, np.sum(d > gap_n)))


def corners(x, y):
    """Turning angles [deg] of the sharp corners of a fixed-heading polygon table."""
    dx, dy = np.diff(x), np.diff(y)
    keep = np.hypot(dx, dy) > 1e-7
    phi = np.arctan2(dy[keep], dx[keep])
    phi = np.append(phi, phi[0])  # closed: the seam is a corner too if the start is on one
    dphi = (np.diff(phi) + np.pi) % (2 * np.pi) - np.pi
    big = np.abs(dphi) > np.radians(1.0)
    out, acc, inrun = [], 0.0, False
    for v, bflag in zip(dphi, big):
        if bflag:
            acc += v
            inrun = True
        elif inrun:
            out.append(np.degrees(acc))
            acc, inrun = 0.0, False
    if inrun:
        out.append(np.degrees(acc))
    return out


def measure(name, kind):
    t, x, y = load(name)
    sq, R, L = radius_profile(x, y)
    row = {"kind": kind, "file": name, "length_m": L, "duration_s": t[-1], "n_samples": len(t)}
    if kind == "polygon":
        c = corners(x, y)
        row.update(tightest_radius_m=0.0, n_corners=len(c), max_turn_deg=max(abs(v) for v in c),
                   turns_deg=";".join(f"{v:+.1f}" for v in c), n_tight_turns="")
    else:
        row.update(tightest_radius_m=float(R.min()), n_tight_turns=count_turns(sq, R), n_corners="", max_turn_deg="",
                   turns_deg="")
    return row


def candidates():
    rows = []
    for sub, kinds in (("train_own", ("smooth",)), ("train_own_sharp", ("tight", "polygon"))):
        for f in sorted(os.listdir(os.path.join(REFS, sub))):
            if not f.endswith("_fixed.csv"):
                continue
            kind = "smooth" if sub == "train_own" else ("tight" if "_tight_" in f else "polygon")
            rows.append(measure(f"{sub}/{f[:-4]}", kind))
    return rows


def choose(rows):
    pick = {}
    sm = [r for r in rows if r["kind"] == "smooth" and r["file"] not in TDK]
    med = np.median([r["length_m"] for r in sm])
    pick["smooth"] = min((r for r in sm if r["length_m"] <= med), key=lambda r: (r["tightest_radius_m"], r["file"]))
    ti = [r for r in rows if r["kind"] == "tight" and r["file"] not in TDK]
    pick["tight"] = max(ti, key=lambda r: (r["n_tight_turns"], -r["tightest_radius_m"]))
    po = [r for r in rows if r["kind"] == "polygon" and r["file"] not in TDK]
    pick["polygon"] = max(po, key=lambda r: (r["max_turn_deg"], r["file"]))
    return pick, med


def check(r):
    if r["kind"] == "smooth":
        return r["tightest_radius_m"] >= 0.2
    if r["kind"] == "tight":
        return 0.025 <= r["tightest_radius_m"] <= 0.10
    return r["max_turn_deg"] <= 160.0 + 1e-6


def main():
    os.makedirs(OUT, exist_ok=True)
    rows = candidates()
    cols = ["kind", "file", "length_m", "duration_s", "n_samples", "tightest_radius_m", "n_tight_turns", "n_corners",
            "max_turn_deg", "turns_deg"]
    with open(os.path.join(OUT, "example_paths_candidates.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols + ["in_tdk_figure", "within_text_limits"])
        w.writeheader()
        for r in rows:
            w.writerow({**{k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()},
                        "in_tdk_figure": int(r["file"] in TDK), "within_text_limits": int(check(r))})
    pick, med = choose(rows)
    with open(os.path.join(OUT, "fig_example_paths.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kind", "file", "t_s", "x_m", "y_m", "is_start", "dir_x", "dir_y"])
        for kind in ("smooth", "tight", "polygon"):
            t, x, y = load(pick[kind]["file"])
            d = np.diff(np.stack([x, y], 1), axis=0)
            d = np.vstack([d, d[-1:]])  # direction of travel: towards the next sample
            n = np.linalg.norm(d, axis=1, keepdims=True)
            d = np.where(n > 1e-9, d / np.maximum(n, 1e-12), np.nan)
            for i in range(len(t)):
                w.writerow([kind, pick[kind]["file"], f"{t[i]:.2f}", f"{x[i]:.6f}", f"{y[i]:.6f}", int(i == 0),
                            f"{d[i, 0]:.5f}", f"{d[i, 1]:.5f}"])
    with open(os.path.join(OUT, "example_paths_table.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kind", "file", "length_m", "duration_s", "tightest_radius_m", "n_tight_turns_below_0.1m",
                    "n_corners", "largest_turning_angle_deg", "text_limit", "within_limit"])
        for kind in ("smooth", "tight", "polygon"):
            r = pick[kind]
            w.writerow([kind, r["file"], f"{r['length_m']:.3f}", f"{r['duration_s']:.2f}",
                        f"{r['tightest_radius_m']:.4f}", r["n_tight_turns"], r["n_corners"],
                        f"{r['max_turn_deg']:.1f}" if kind == "polygon" else "", LIMITS[kind],
                        "yes" if check(r) else "NO"])
    # whole-set check of the text's limits
    lines = ["| kind | fixed-heading paths | within the text's limit | min tightest radius [m] | max tightest radius [m] | "
             "max turning angle [deg] |", "|---|---|---|---|---|---|"]
    for kind in ("smooth", "tight", "polygon"):
        K = [r for r in rows if r["kind"] == kind]
        rad = [r["tightest_radius_m"] for r in K]
        lines.append(f"| {kind} | {len(K)} | {sum(check(r) for r in K)} | {min(rad):.4f} | {max(rad):.4f} | "
                     + (f"{max(r['max_turn_deg'] for r in K):.1f}" if kind == "polygon" else "–") + " |")
    with open(os.path.join(OUT, "example_paths_setcheck.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"smooth median length {med:.3f} m")
    for kind in ("smooth", "tight", "polygon"):
        print(kind, {k: pick[kind][k] for k in cols})
    print("\n".join(lines))
    print("preview: python scripts/tools/plot_training_paths.py --out results/thesis/07_figures/example_paths_preview "
          "--paths " + " ".join(f"{k}={pick[k]['file']}" for k in ("smooth", "tight", "polygon")))


if __name__ == "__main__":
    sys.exit(main())
