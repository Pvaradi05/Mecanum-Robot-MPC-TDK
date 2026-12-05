"""Bayesian optimisation of the LTV-MPC's weights in the closed loop: every trial runs in Isaac Lab through
scripts/rsl_rl/eval_tracking.py (the evaluation protocol of the comparison), on the tuning set refs/tune_mpc: paths of
the training generator (tools/gen_training_trajectories.py, own seeds), smooth curves, polygons with sharp corners and
tight curves; never the test sets (docs/OSSZEHANGOLAS.md: tune on training paths).

Parameters (4, searched in log10): q_pos (= Q_X = Q_Y), q_psi, q_v (= Q_Xdot = Q_Ydot), q_omega (= Q_psidot). r = 400
stays fixed: the MPC's cost is invariant to a common scale of Q and R (no soft constraint is on), so r is the unit. The
torque-change penalty S = s I stays off (the MPC has none since 2026-10-28); the runs before 2026-10-31 also searched s
(its lower bound meaning off), their trials.jsonl keep it.

Objective (lower is better), mean over the paths:
    J = RMSE_pos [mm] + L_PSI * RMSE_psi [mm]             (L_PSI = 0.1 m: 1 deg of heading error counts 1.75 mm)
        * max(1, du_rms / DU_CAP) ** 2                   (torque activity above the cap is penalised)
A path the robot loses (deviation termination) counts LOST_MM. The metrics of every trial are stored, so J can be
recomputed with other constants.

--starts adds initial errors (one Isaac process each, eval_tracking.py --start_offset): the tracking term above comes
from the starts without one, and the starts with one add
    + K_SETTLE * mean settling time [s]                   (K_SETTLE = 1 mm/s; metrics.settling_time: 1 cm, 2 deg, 2 s)
where a run that never settles or is lost counts T_FAIL; the torque-change penalty stays on the tracking runs. --paths
picks a subset of the tuning paths (each start runs every path).

--controller ofnmpc tunes the offset-free NMPC (mpc/of_nmpc.py) exactly as the NMPC, its estimator gain fixed by
--of_lambda (thesis handoff 2: interface only, no tuning run yet).

--controller nmpc tunes the NMPC (mpc/nmpc.py) the same way (its cost has no torque-change term either); pass the
LTV-MPC run's --du_cap (3x the torque change of the current weights there) to tune both on the same objective
(logs/runs/tune_nmpc_bo.sh).

Batches of --batch trials run in one Isaac process (eval_tracking.py --mpc_trials, the controllers in --workers
processes). The first batch: the current weights + Sobol points, the second: Sobol points; then a Gaussian process
(Matern 5/2, ARD, hyperparameters by maximum likelihood) on log J, expected improvement, the batch by kriging believer.

    python scripts/tools/tune_mpc_bo.py --out logs/tune_mpc/bo --batches 14      # resumes from OUT/trials.jsonl

--eval_args passes options to eval_tracking.py, e.g. "--obs_noise" (the policy's training observation noise on the MPC's
inputs too). --warm_from starts from an earlier run's trials.jsonl (a changed objective, so its J are not reused): the
first batch is the current weights, the 4 best distinct earlier trials and 3 log-midpoints between the current weights
and the earlier best, the second Sobol points, then the GP (an earlier run's s dropped; an LTV-MPC run's trials also
start the NMPC).

--objective bryson (since 2026-10-31) replaces J above by the closed-loop Bryson index: per run the time average of the
MPC's stage cost with the Bryson weights, z~' Q_BRYSON z~ + u~' R u~ (5 mm, 1 deg, 20 mm/s, 0.1 rad/s, 50 mNm; the
errors of the true state, u~ = u - the reference torque), over the reference motion; a lost run counts the 1 m
deviation's position cost for the steps it misses. Mean over the paths of a start, geometric mean over the starts (a
start from an initial error has a transient far above the tracking cost, so each start counts by its relative change).
No settling-time term and no torque-change cap: the weights in the index are fixed, so the tuned Q cannot lower it by
itself (Marco et al. 2016, automatic LQR tuning).
"""

import argparse
import glob
import json
import os
import shlex
import subprocess
import sys

import numpy as np
from scipy.optimize import minimize
from scipy.stats import norm, qmc

sys.path.insert(0, os.path.dirname(__file__))
import metrics  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
REFS = os.path.join(ROOT, "source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs")
PY = sys.executable
NAMES = ["q_pos", "q_psi", "q_v", "q_omega", "s"]
LO = np.array([3.0, 1.5, 1.0, -1.0, -1.0])
HI = np.array([7.0, 6.0, 5.5, 4.0, 4.0])
DEFAULT = np.array([np.log10(40000.0), np.log10(3283.0), np.log10(2500.0), 2.0, LO[4]])
R_FIXED = 400.0
L_PSI = 0.1
LOST_MM = 100.0
K_SETTLE = 1.0
T_FAIL = 30.0
OMEGA_MAX = 8.06
Q_BRYSON = np.array([40000.0, 40000.0, 3283.0, 2500.0, 2500.0, 100.0])
MAX_DEV = 1.0  # eval_tracking.py's deviation termination [m]


def weights(x):
    """log10 parameters (without s for the NMPC) -> the eval_tracking.py --mpc_trials entry."""
    q_pos, q_psi, q_v, q_om = 10.0 ** np.asarray(x[:4], dtype=float)
    s_off = len(x) < 5 or x[4] <= LO[4] + 1e-9
    return dict(Q=[q_pos, q_pos, q_psi, q_v, q_v, q_om], R=R_FIXED, S=0.0 if s_off else float(10.0 ** x[4]))


def bryson_index(a, ref_csv):
    """The time average of the MPC's stage cost with the Bryson weights over the reference motion of a run (--objective
    bryson) and its terms: position, heading, velocity, yaw rate, torque."""
    r = np.genfromtxt(ref_csv, delimiter=",", names=True)
    t_end = r["t"][np.abs(np.stack([r["vx"], r["vy"], r["omega"]], 1)).max(1) > 1e-9].max()
    dt = a["t"][1] - a["t"][0]
    w = (a["t"] <= t_end + 1e-9) & (a["failed"] < 0.5)
    u = np.stack([a[f"u_{j}"] - np.interp(a["t"], r["t"], r[f"tau_{j + 1}"]) for j in range(4)], 1)
    terms = np.array([Q_BRYSON[0] * ((a["x"] - a["x_ref"]) ** 2 + (a["y"] - a["y_ref"]) ** 2)[w].sum(),
                      Q_BRYSON[2] * (metrics.wrap(a["yaw"] - a["yaw_ref"]) ** 2)[w].sum(),
                      Q_BRYSON[3] * ((a["vx"] - a["vx_ref"]) ** 2 + (a["vy"] - a["vy_ref"]) ** 2)[w].sum(),
                      Q_BRYSON[5] * ((a["wz"] - a["wz_ref"]) ** 2)[w].sum(),
                      R_FIXED * (u ** 2).sum(1)[w].sum()])
    n = int(np.floor(t_end / dt + 1e-6)) + 1  # the steps t <= t_end
    if a["failed"].max() > 0 or a["t"][-1] < t_end - dt:  # lost: its missing steps
        terms[0] += max(n - int(w.sum()), 0) * Q_BRYSON[0] * MAX_DEV ** 2
    terms /= max(n, int(w.sum()))
    return dict(bryson=float(terms.sum()), bryson_terms=terms.tolist())


def path_metrics(csv, t_end, ref_csv=None):
    a = np.genfromtxt(csv, delimiter=",", names=True)
    e = np.hypot(a["x"] - a["x_ref"], a["y"] - a["y_ref"]) * 1e3
    e_psi = (a["yaw"] - a["yaw_ref"] + np.pi) % (2 * np.pi) - np.pi
    u = np.stack([a[f"u_{j}"] for j in range(4)], 1)
    w = np.stack([a[f"w_{j}"] for j in range(4)], 1)
    lost = bool(a["failed"].max() > 0 or a["t"][-1] < t_end - 0.05 - 1e-6)  # the log stops at the last step <= t_end
    ts = metrics.settling_time(metrics.load_log(csv))[0]
    return dict(rmse_mm=float(np.sqrt(np.mean(e ** 2))), max_mm=float(e.max()),
                rmse_psi_deg=float(np.degrees(np.sqrt(np.mean(e_psi ** 2)))),
                du_rms_mnm=float(1e3 * np.sqrt(np.mean(np.diff(u, axis=0) ** 2))),
                u_rms_mnm=float(1e3 * np.sqrt(np.mean(u ** 2))),
                overspeed_steps=int(np.sum(np.abs(w).max(1) > OMEGA_MAX)), lost=lost,
                settle_s=None if np.isnan(ts) else float(ts), **(bryson_index(a, ref_csv) if ref_csv else {}))


def runs_of(t):
    """{start: {path: metrics}} and {start: offset} of a trial (one start without an offset in the runs without
    --starts, which store "paths")."""
    return t.get("runs", {"": t.get("paths")}), t.get("starts", {"": [0.0, 0.0, 0.0]})


def parts(t):
    """(tracking error [mm], mean settling time [s], torque-change RMS [mNm]) of a trial: the tracking error and the
    torque change from the starts without an initial error, the settling time from the others (0 without any)."""
    runs, starts = runs_of(t)
    track = [m for s, r in runs.items() if not any(starts[s]) for m in r.values()]
    turn = [m for s, r in runs.items() if any(starts[s]) for m in r.values()]
    e = np.mean([LOST_MM if m["lost"] else m["rmse_mm"] + L_PSI * 1e3 * np.radians(m["rmse_psi_deg"]) for m in track])
    ts = np.mean([T_FAIL if m["lost"] or m.get("settle_s") is None else m["settle_s"] for m in turn]) if turn else 0.0
    return float(e), float(ts), float(np.mean([m["du_rms_mnm"] for m in track]))


def objective(t, du_cap):
    if t.get("objective") == "bryson":  # mean over the paths, geometric mean over the starts
        return float(np.exp(np.mean([np.log(np.mean([m["bryson"] for m in r.values()])) for r in runs_of(t)[0].values()])))
    e, ts, du = parts(t)
    return float((e + K_SETTLE * ts) * max(1.0, du / du_cap) ** 2)


def run_batch(xs, out, tune_dir, workers, hold, eval_args="", starts=None, controller="mpc"):
    """One Isaac process per start: every weight set on every tuning path. Returns {start: {path: metrics}} of each
    set (the start "" without --starts)."""
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "trials.json"), "w") as f:
        json.dump([weights(x) for x in xs], f, indent=1)
    files = sorted(glob.glob(os.path.join(tune_dir, "*.csv")))
    ends = {os.path.basename(f)[:-4]: np.loadtxt(f, delimiter=",", skiprows=1, usecols=0)[-1] for f in files}
    res = [{} for _ in xs]
    for s, (dx, dy, dpsi) in (starts or {"": [0.0, 0.0, 0.0]}).items():
        o = os.path.join(out, s) if s else out
        cmd = [PY, "-u", "scripts/rsl_rl/eval_tracking.py", "--controller", controller, "--mpc_trials",
               os.path.join(out, "trials.json"), "--mpc_workers", str(workers), "--traj_dir", tune_dir, "--out", o,
               "--hold", str(hold), "--start_offset", str(dx), str(dy), str(np.radians(dpsi)), "--headless"] \
            + shlex.split(eval_args)
        for attempt in range(2):
            with open(o + ".log", "w") as log:
                subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            text = open(o + ".log").read()
            if f"[eval] {controller}" in text and not any(k in text for k in ("Traceback", "PhysX error", "out of memory")):
                break
            print(f"[bo] {o}: the Isaac run failed (attempt {attempt + 1}), see {o}.log", flush=True)
        else:
            raise SystemExit("two failed Isaac runs in a row")
        for k in range(len(xs)):
            res[k][s] = {n: path_metrics(os.path.join(o, f"trial_{k:03d}", n + ".csv"), e + hold,
                                         os.path.join(tune_dir, n + ".csv")) for n, e in ends.items()}
    return res


class GP:
    """Zero-mean GP on standardised targets, Matern 5/2 with one length scale per input, inputs in [0, 1]^d."""

    def __init__(self, X, y):
        self.X, self.mu, self.sd = X, y.mean(), y.std() + 1e-12
        self.y = (y - self.mu) / self.sd
        d = X.shape[1]
        bounds = [(np.log(0.03), np.log(3.0))] * d + [(np.log(0.05), np.log(20.0)), (np.log(1e-6), np.log(0.5))]
        rng = np.random.default_rng(0)
        best = None
        for start in [np.r_[np.full(d, np.log(0.3)), 0.0, np.log(1e-2)]] + \
                [np.array([rng.uniform(*b) for b in bounds]) for _ in range(5)]:
            r = minimize(self._nll, start, method="L-BFGS-B", bounds=bounds)
            if best is None or r.fun < best.fun:
                best = r
        self.theta = best.x
        self._factor()

    @staticmethod
    def _k(A, B, ls, sf2):
        r = np.sqrt(np.maximum(np.sum(((A[:, None, :] - B[None, :, :]) / ls) ** 2, -1), 0.0)) * np.sqrt(5.0)
        return sf2 * (1.0 + r + r ** 2 / 3.0) * np.exp(-r)

    def _parts(self, theta):
        d = self.X.shape[1]
        return np.exp(theta[:d]), np.exp(theta[d]), np.exp(theta[d + 1])

    def _nll(self, theta):
        ls, sf2, sn2 = self._parts(theta)
        K = self._k(self.X, self.X, ls, sf2) + (sn2 + 1e-9) * np.eye(len(self.X))
        try:
            L = np.linalg.cholesky(K)
        except np.linalg.LinAlgError:
            return 1e10
        a = np.linalg.solve(L.T, np.linalg.solve(L, self.y))
        return 0.5 * self.y @ a + np.sum(np.log(np.diag(L)))

    def _factor(self):
        ls, sf2, sn2 = self._parts(self.theta)
        K = self._k(self.X, self.X, ls, sf2) + (sn2 + 1e-9) * np.eye(len(self.X))
        self.L = np.linalg.cholesky(K)
        self.alpha = np.linalg.solve(self.L.T, np.linalg.solve(self.L, self.y))

    def add(self, x, y):
        """Kriging believer: x with the target y, the hyperparameters kept."""
        self.X = np.vstack([self.X, x])
        self.y = np.r_[self.y, (y - self.mu) / self.sd]
        self._factor()

    def predict(self, Xs):
        ls, sf2, _ = self._parts(self.theta)
        Ks = self._k(Xs, self.X, ls, sf2)
        v = np.linalg.solve(self.L, Ks.T)
        var = np.maximum(sf2 - np.sum(v ** 2, 0), 1e-12)
        return self.mu + self.sd * Ks @ self.alpha, self.sd * np.sqrt(var)

    def lengthscales(self):
        return self._parts(self.theta)[0]


def expected_improvement(gp, Xs, best):
    m, s = gp.predict(Xs)
    z = (best - m) / s
    return (best - m) * norm.cdf(z) + s * norm.pdf(z)


def propose(X, y, n, seed):
    """n points in [0, 1]^d: EI of a GP on y = log J, maximised over Sobol points + local refinement, one at a time,
    the GP told its own mean at each chosen point (kriging believer)."""
    gp = GP(X, y)
    print("[bo] GP length scales (unit cube): " + ", ".join(f"{a} {b:.2f}" for a, b in zip(NAMES, gp.lengthscales())),
          flush=True)
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        best = gp.y.min() * gp.sd + gp.mu
        cand = qmc.Sobol(X.shape[1], seed=rng).random(4096)
        top = gp.X[np.argsort(gp.y)[:5]]
        cand = np.vstack([cand, np.clip(top[rng.integers(0, len(top), 2048)] + rng.normal(0, 0.05, (2048, X.shape[1])),
                                        0, 1)])
        ei = expected_improvement(gp, cand, best)
        x_best, ei_best = cand[np.argmax(ei)], ei.max()
        for x0 in cand[np.argsort(ei)[-5:]]:
            r = minimize(lambda x: -expected_improvement(gp, x[None], best)[0], x0, method="L-BFGS-B",
                         bounds=[(0, 1)] * X.shape[1])
            if -r.fun > ei_best:
                x_best, ei_best = r.x, -r.fun
        out.append(x_best)
        gp.add(x_best, gp.predict(x_best[None])[0][0])
    return np.array(out)


def family(path):
    return path.split("_")[1]  # tune_<family>_<i>_<heading>


def report(trials, du_cap, md):
    """Markdown tables of the trials: the current weights vs. the best, the best few, the trade-off with the torque
    activity (non-dominated trials) and the GP's length scales (which parameters matter)."""
    J = np.array([objective(t, du_cap) for t in trials])
    track, settle, du = np.array([parts(t) for t in trials]).T
    order = np.argsort(J)
    k0, kb = 0, int(order[0])
    runs0, starts = runs_of(trials[0])
    turn = [s for s in starts if any(starts[s])]
    track_start = next(s for s in starts if not any(starts[s]))
    names = sorted(runs0[track_start])
    fams = sorted({family(p) for p in names})

    def wcells(t):
        q = t["weights"]["Q"]
        return f"{q[0]:.3g} | {q[2]:.3g} | {q[3]:.3g} | {q[5]:.3g} | {t['weights']['S']:.3g}"

    def fam(t, f, key):
        return np.mean([m[key] for p, m in runs_of(t)[0][track_start].items() if family(p) == f])

    def settle_cell(t, s):
        ms = list(runs_of(t)[0][s].values())
        ok = [m["settle_s"] for m in ms if not m["lost"] and m["settle_s"] is not None]
        return f"{np.mean(ok):.2f}" + (f" ({len(ms) - len(ok)} nem)" if len(ok) < len(ms) else "") if ok else "nem"

    nmpc = trials[0].get("controller") in ("nmpc", "ofnmpc")
    bryson = trials[0].get("objective") == "bryson"
    lines = [f"# Az {'OF-NMPC' if trials[0].get('controller') == 'ofnmpc' else 'NMPC' if nmpc else 'MPC'} súlyainak Bayes-optimalizálása ({len(trials)} próba)", "",
             "`tools/tune_mpc_bo.py`: zárt hurok Isaacben (eval_tracking.py), a `refs/tune_mpc` pályáin (a "
             "tanítópálya-generátorból, nem a tesztpályák): " + ", ".join(names) + ". r = 400 rögzített"
             + ("; s nincs (az NMPC költségében nincs nyomatékváltozás-tag), csak a 4 Q-paraméter." if nmpc
                else "; s nincs (S = 0, az MPC-ben 2026-10-28 óta), csak a 4 Q-paraméter." if len(trials[0]["u"]) == 4
                else "."),
             "",
             (f"Célfüggvény: a zárt hurkú Bryson-index: futásonként az MPC lépésköltségének időátlaga a Bryson-súlyokkal, "
              "z̃ᵀ Q_B z̃ + ũᵀ R ũ (5 mm, 1°, 20 mm/s, 0.1 rad/s, 50 mNm; a valódi állapot hibái, ũ = u − a referencianyomaték) "
              "a referencia mozgásának végéig; elvesztett futás: a hiányzó lépésekre az 1 m-es eltérés pozíciótagja. "
              "Az indulás pályáinak átlaga, az indulások mértani közepe ("
              + ", ".join(f"{s}: {starts[s][0]:g}, {starts[s][1]:g} m, {starts[s][2]:g}°" for s in starts) + ")."
              if bryson else
              f"Célfüggvény: a pályák átlagában RMSE_pos + 0.1 m · RMSE_ψ [mm]"
              + (" a kezdeti hiba nélküli futásokon, + 1 mm/s × az átlagos beállási idő (1 cm és 2° alatt legalább 2 s; "
                 f"soha vagy elveszett: {T_FAIL:g} s) a kezdeti hibás indulásokon ("
                 + ", ".join(f"{s}: {starts[s][0]:g}, {starts[s][1]:g} m, {starts[s][2]:g}°" for s in turn) + ")"
                 if turn else "")
              + f", szorozva max(1, Δu_RMS / {du_cap:.2f} mNm)²-tel "
              + ("(az LTV-MPC optimalizálásának sapkája: ott a Bryson-súlyok nyomatékváltozásának háromszorosa)"
                 if nmpc else "(a sapka a jelenlegi súlyok nyomatékváltozásának háromszorosa)")
              + "; elvesztett pálya: 100 mm.")
             + (f" Kiértékelési opciók: `{trials[0]['eval_args']}`." if trials[0].get("eval_args") else ""), "",
             "## Jelenlegi és legjobb súlyok", "",
             "| | q_pos | q_ψ | q_v | q_ω | s | J | " + " | ".join(f"RMSE {f} [mm]" for f in fams)
             + "".join(f" | beállás {s} [s]" for s in turn) + " | max [mm] | RMSE ψ [°] | Δu RMS [mNm] |",
             "|" + "---|" * (10 + len(fams) + len(turn))]
    for label, k in (("jelenlegi", k0), (f"legjobb (#{kb})", kb)):
        t = trials[k]
        ps = list(runs_of(t)[0][track_start].values())
        lines.append(f"| {label} | {wcells(t)} | {J[k]:.2f} | " + " | ".join(f"{fam(t, f, 'rmse_mm'):.2f}" for f in fams)
                     + "".join(f" | {settle_cell(t, s)}" for s in turn)
                     + f" | {max(m['max_mm'] for m in ps):.2f} | {np.mean([m['rmse_psi_deg'] for m in ps]):.3f} | "
                     f"{du[k]:.2f} |")
    lines += ["", "## A legjobb 8 próba", "", "| # | batch | q_pos | q_ψ | q_v | q_ω | s | J | követési hiba [mm] | "
              + ("átl. beállás [s] | " if turn else "") + "Δu RMS [mNm] |", "|" + "---|" * (11 if turn else 10)]
    for k in order[:8]:
        lines.append(f"| {k} | {trials[k]['batch']} | {wcells(trials[k])} | {J[k]:.2f} | {track[k]:.2f} | "
                     + (f"{settle[k]:.2f} | " if turn else "") + f"{du[k]:.2f} |")
    other, oname = (settle, "átl. beállás [s]") if turn else (du, "Δu RMS [mNm]")
    nd = [k for k in np.argsort(other)
          if not np.any((other < other[k]) & (track <= track[k]) | (other <= other[k]) & (track < track[k]))]
    lines += ["", "## Kompromisszum: követési hiba és " + ("beállási idő" if turn else "nyomatékaktivitás")
              + " (nem dominált próbák)", "",
              f"| # | q_pos | q_ψ | q_v | q_ω | s | követési hiba [mm] | {oname} |", "|---|---|---|---|---|---|---|---|"]
    for k in nd:
        lines.append(f"| {k} | {wcells(trials[k])} | {track[k]:.2f} | {other[k]:.2f} |")
    if bryson:
        lines += ["", "## A Bryson-index tagjai (az indulás pályáinak átlaga)", "",
                  "| | indulás | index | pozíció | irány | sebesség | ψ̇ | nyomaték |", "|---|---|---|---|---|---|---|---|"]
        for label, k in (("jelenlegi", k0), (f"legjobb (#{kb})", kb)):
            for s, r in runs_of(trials[k])[0].items():
                terms = np.mean([m["bryson_terms"] for m in r.values()], axis=0)
                lines.append(f"| {label} | {s} | {np.mean([m['bryson'] for m in r.values()]):.3g} | "
                             + " | ".join(f"{v:.3g}" for v in terms) + " |")
    gp = GP(np.array([t["u"] for t in trials]), np.log(J))
    lines += ["", "## Melyik paraméter számít (a GP hosszskálái, egységkockában: kicsi = érzékeny)", "",
              "| " + " | ".join(NAMES) + " |", "|" + "---|" * len(NAMES),
              "| " + " | ".join(f"{v:.2f}" for v in gp.lengthscales()) + " |", ""]
    t = trials[kb]["weights"]
    lines += ["A legjobb súlyok az eval_tracking.py-nak:", "", "```",
              f"--mpc_Q {' '.join(f'{v:.6g}' for v in t['Q'])} --mpc_R {t['R']:g} --mpc_S {t['S']:.6g}", "```", ""]
    with open(md, "w") as f:
        f.write("\n".join(lines))
    print("\n".join(lines))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="logs/tune_mpc/bo")
    ap.add_argument("--tune_dir", default=os.path.join(REFS, "tune_mpc"))
    ap.add_argument("--batches", type=int, default=14, help="total number of batches (resumes from OUT/trials.jsonl)")
    ap.add_argument("--batch", type=int, default=8, help="trials per batch (one Isaac process)")
    ap.add_argument("--workers", type=int, default=10, help="MPC worker processes")
    ap.add_argument("--hold", type=float, default=1.0)
    ap.add_argument("--du_cap", type=float, default=None,
                    help="torque-change RMS cap [mNm per step] (default: 3x that of the current weights, batch 0)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--report", default=None, help="only write the tables of OUT/trials.jsonl to this markdown file")
    ap.add_argument("--eval_args", default="", help="extra options of eval_tracking.py, e.g. \"--obs_noise\"")
    ap.add_argument("--warm_from", default=None, help="trials.jsonl of an earlier run: its best trials start this one")
    ap.add_argument("--starts", nargs="+", default=None, metavar="NAME=DX,DY,DPSI_DEG",
                    help="initial errors, each an Isaac process per batch, e.g. track=0,0,0 y30_psi90=0,0.3,90")
    ap.add_argument("--paths", nargs="+", default=None, help="a subset of the tuning paths (file names without .csv)")
    ap.add_argument("--controller", choices=("mpc", "nmpc", "ofnmpc"), default="mpc",
                    help="the LTV-MPC, the NMPC or the offset-free NMPC (ofnmpc: tuned by the NMPC's procedure, with "
                    "its estimator gain fixed by --of_lambda)")
    ap.add_argument("--of_lambda", type=float, default=None,
                    help="--controller ofnmpc only: the fixed estimator gain lambda, passed to eval_tracking.py "
                    "(default: eval_tracking.py's, 0.1); recorded in every trial's eval_args")
    ap.add_argument("--objective", choices=("perf", "bryson"), default="perf",
                    help="perf: tracking error + settling time, torque-change cap; bryson: the closed-loop Bryson index")
    args = ap.parse_args()
    if args.of_lambda is not None:
        if args.controller != "ofnmpc":
            raise SystemExit("--of_lambda needs --controller ofnmpc")
        args.eval_args = (args.eval_args + f" --of_lambda {args.of_lambda:g}").strip()
    global NAMES, LO, HI, DEFAULT
    out = os.path.join(ROOT, args.out)
    os.makedirs(out, exist_ok=True)
    db = os.path.join(out, "trials.jsonl")
    trials = [json.loads(line) for line in open(db)] if os.path.exists(db) else []
    if trials and trials[0].get("controller", "mpc") != args.controller:
        raise SystemExit(f"{db} holds trials of --controller {trials[0].get('controller', 'mpc')}")
    if trials and trials[0].get("objective", "perf") != args.objective and not args.report:
        raise SystemExit(f"{db} holds trials of --objective {trials[0].get('objective', 'perf')}")
    if not (trials and len(trials[0]["u"]) == 5):  # s only in the LTV-MPC runs before 2026-10-31
        NAMES, LO, HI, DEFAULT = NAMES[:4], LO[:4], HI[:4], DEFAULT[:4]
    if args.report:
        return report(trials, args.du_cap or 3.0 * trials[0]["du_rms_mnm"], args.report)
    starts = {s.split("=")[0]: [float(v) for v in s.split("=")[1].split(",")] for s in args.starts} if args.starts else None
    if starts and all(any(v) for v in starts.values()):
        raise SystemExit("--starts needs one start without an initial error (the tracking term)")
    tune_dir = args.tune_dir
    if args.paths:  # the subset as links, eval_tracking.py runs every csv of --traj_dir
        tune_dir = os.path.join(out, "refs")
        os.makedirs(tune_dir, exist_ok=True)
        for n in args.paths:
            if not os.path.exists(os.path.join(tune_dir, n + ".csv")):
                os.symlink(os.path.join(os.path.abspath(args.tune_dir), n + ".csv"), os.path.join(tune_dir, n + ".csv"))
    sobol = qmc.Sobol(len(NAMES), seed=args.seed).random(2 * args.batch)
    u0 = (DEFAULT - LO) / (HI - LO)
    for b in range(len(trials) // args.batch, args.batches):
        if b == 0 and args.warm_from:
            old = [json.loads(line) for line in open(args.warm_from)]
            J_old = [objective(t, 3.0 * old[0]["du_rms_mnm"]) for t in old]
            best = []
            for k in np.argsort(J_old):
                u = np.array(old[k]["u"])[:len(NAMES)]  # s dropped
                if all(np.abs(u - v).max() > 0.05 for v in best):
                    best.append(u)
                if len(best) == 4:
                    break
            mids = [u0 + f * (best[0] - u0) for f in (0.25, 0.5, 0.75)]
            U = np.vstack([u0] + best + mids)[:args.batch]
        elif b == 0:
            U = np.vstack([u0, sobol[:args.batch - 1]])
        elif b == 1:
            U = sobol[:args.batch] if args.warm_from else sobol[args.batch - 1:2 * args.batch - 1]
        else:
            du_cap = args.du_cap or 3.0 * trials[0]["du_rms_mnm"]
            X = np.array([t["u"] for t in trials])
            y = np.log([objective(t, du_cap) for t in trials])
            U = propose(X, y, args.batch, args.seed + b)
        xs = LO + U * (HI - LO)
        res = run_batch(xs, os.path.join(out, f"batch_{b:02d}"), tune_dir, args.workers, args.hold, args.eval_args,
                        starts, args.controller)
        with open(db, "a") as f:
            for u, x, runs in zip(U, xs, res):
                t = dict(batch=b, u=u.tolist(), log10=x.tolist(), weights=weights(x), eval_args=args.eval_args,
                         controller=args.controller)
                if args.objective != "perf":
                    t["objective"] = args.objective
                if starts:
                    t.update(starts=starts, runs=runs)
                else:
                    t["paths"] = runs[""]
                t["du_rms_mnm"] = parts(t)[2]
                trials.append(t)
                f.write(json.dumps(t) + "\n")
        du_cap = args.du_cap or 3.0 * trials[0]["du_rms_mnm"]
        J = [objective(t, du_cap) for t in trials]
        k = int(np.argmin(J))
        e, ts, _ = parts(trials[k])
        print(f"[bo] batch {b}: {len(trials)} trials; J of this batch "
              + " ".join(f"{j:.2f}" for j in J[-args.batch:]) + f"; best J {J[k]:.3f} (tracking {e:.2f} mm, settling "
              f"{ts:.2f} s; trial {k}: " + ", ".join(f"{n} {10 ** v:.4g}" for n, v in zip(NAMES, trials[k]["log10"]))
              + f"); current weights J {J[0]:.3f}; du cap {du_cap:.2f} mNm", flush=True)


if __name__ == "__main__":
    main()
