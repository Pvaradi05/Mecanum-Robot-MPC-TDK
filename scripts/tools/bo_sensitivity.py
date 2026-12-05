"""One-at-a-time sensitivity of the Bayesian optimisation's objective around its best weights, measured in the closed
loop exactly as tools/tune_mpc_bo.py measures a trial (the run's own objective, starts, tuning paths, eval options and
hold, through tune_mpc_bo.run_batch): every parameter of --params swept over its grid with the others at the best
trial's values, plus --repeats copies of the best weights (each copy is another env, so another draw of the
observation noise: the spread of J at fixed weights, against which the sweeps are read). All in one batch (one Isaac
process per start).

    python scripts/tools/bo_sensitivity.py --trials logs/tune_mpc/bo_bryson_noise/trials.jsonl \
        --out logs/tune_mpc/sens_ltv          # --controller from the trials
"""

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import tune_mpc_bo as bo  # noqa: E402

GRIDS = {  # log10, within the optimisation's bounds (tune_mpc_bo.LO / HI)
    "q_pos": [3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0],
    "q_psi": [1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 5.0, 6.0],
    "q_v": [1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.5, 5.5],
    "q_omega": [-1.0, -0.5, 0.0, 0.5, 1.0, 2.0, 3.0, 4.0],
}
INDEX = {"q_pos": 0, "q_psi": 1, "q_v": 2, "q_omega": 3}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials", required=True, help="trials.jsonl of a --objective bryson optimisation")
    ap.add_argument("--out", required=True)
    ap.add_argument("--params", nargs="+", default=["q_pos", "q_psi", "q_omega"], choices=list(GRIDS))
    ap.add_argument("--repeats", type=int, default=6)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--hold", type=float, default=1.0, help="as the optimisation (tune_mpc_bo.py default)")
    args = ap.parse_args()

    trials = [json.loads(line) for line in open(args.trials)]
    J = [bo.objective(t, None) for t in trials]
    k = int(np.argmin(J))
    best = np.array(trials[k]["log10"][:4])
    controller = trials[0].get("controller", "mpc")
    starts, eval_args = trials[0]["starts"], trials[0]["eval_args"]
    tune_dir = os.path.join(os.path.dirname(os.path.abspath(args.trials)), "refs")
    print(f"[sens] {controller}: best trial {k} (J {J[k]:.3f}): " + ", ".join(
        f"{n} {10 ** v:.4g}" for n, v in zip(INDEX, best)), flush=True)

    xs, labels = [], []
    for p in args.params:
        for v in GRIDS[p]:
            x = best.copy()
            x[INDEX[p]] = v
            xs.append(x)
            labels.append(dict(group=p, value=v))
    for r in range(args.repeats):
        xs.append(best.copy())
        labels.append(dict(group="repeat", value=r))
    out = os.path.join(bo.ROOT, args.out)
    res = bo.run_batch(np.array(xs), os.path.join(out, "batch"), tune_dir, args.workers, args.hold, eval_args, starts,
                       controller)
    with open(os.path.join(out, "sensitivity.jsonl"), "w") as f:
        for x, lab, runs in zip(xs, labels, res):
            t = dict(**lab, log10=x.tolist(), weights=bo.weights(x), controller=controller, objective="bryson",
                     starts=starts, runs=runs, eval_args=eval_args, best_trial=k, best_J_in_bo=J[k])
            t["J"] = bo.objective(t, None)
            f.write(json.dumps(t) + "\n")
            print(f"[sens] {lab['group']} {lab['value']}: J {t['J']:.3f}", flush=True)
    print(f"[sens] -> {out}/sensitivity.jsonl", flush=True)


if __name__ == "__main__":
    main()
