"""Handoff 3, Step A: one evaluation under exactly the conditions of one BO trial of the NMPC's tuning.

To make the conditions identical (not merely similar), the evaluation re-runs the NMPC tuning's BATCH 0 as a whole
through tune_mpc_bo.py's own run_batch: the same 8 weight vectors in the same order (the NMPC's final weights are trial
index 2), the same three starts, the same three tuning paths (--paths links), 10 workers, hold 1 s, eval_tracking.py's
default --max_deviation, eval_args "--obs_noise". The observation noise comes from one generator per Isaac process whose
draws depend on the number of envs and their order, so only the same batch composition reproduces a trial's noise.
J is computed with tune_mpc_bo.objective (the Bryson objective: mean over the paths, geometric mean over the starts) and
reported for trial index 2; the other 7 trials are recorded too. Only new folders are written.

    python experiments/thesis/t5_lambda_eval.py --controller nmpc --seed 0 --tag nmpc_s0        # reproducibility check
    python experiments/thesis/t5_lambda_eval.py --controller ofnmpc --of_lambda 0.1 --seed 1 --tag of_l0.1_s1
Raw logs: logs/tune_mpc/ofnmpc_lambda_select/<tag>/ (not in git); summary: results/thesis/05_tuning/step_a/<tag>.json.
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402

sys.path.insert(0, os.path.join(common.ROOT, "scripts", "tools"))
import metrics  # noqa: E402
import tune_mpc_bo as bo  # noqa: E402

NMPC_TRIALS = os.path.join(common.ROOT, "logs", "tune_mpc", "bo_nmpc_bryson_noise", "trials.jsonl")
LOGS = os.path.join(common.ROOT, "logs", "tune_mpc", "ofnmpc_lambda_select")
OUT = os.path.join(common.RESULTS, "05_tuning", "step_a")
STARTS = {"track": [0.0, 0.0, 0.0], "y30_psi90": [0.0, 0.3, 90.0], "y30_psi150": [0.0, 0.3, 150.0]}
PATHS = ("tune_smooth_001_tangent", "tune_polygon_000_fixed", "tune_tight_000_fixed")
FINAL = 2      # index of the NMPC's final weights in its batch 0


def dhat_stats(csv):
    """d_hat behaviour of an OF-NMPC log: RMS of the fluctuation (std over the run) and peak |d_hat| per axis."""
    a = np.genfromtxt(csv, delimiter=",", names=True)
    if "d_hat_xi" not in a.dtype.names:
        return None
    D = np.c_[a["d_hat_xi"], a["d_hat_eta"], a["d_hat_psi"]]
    return {"std": D.std(0).tolist(), "absmax": np.abs(D).max(0).tolist(), "mean": D.mean(0).tolist()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", choices=("nmpc", "ofnmpc"), required=True)
    ap.add_argument("--of_lambda", type=float, default=None)
    ap.add_argument("--seed", type=int, default=0, help="eval_tracking.py --seed (0 = the BO trials)")
    ap.add_argument("--tag", required=True)
    ap.add_argument("--infra_args", default=os.environ.get("INFRA_EVAL_ARGS", ""),
                    help="machine-specific eval_tracking.py options that do not change the evaluation (Kit root)")
    args = ap.parse_args()
    if (args.controller == "ofnmpc") != (args.of_lambda is not None):
        raise SystemExit("--of_lambda goes with --controller ofnmpc only")
    trials = [json.loads(line) for line in open(NMPC_TRIALS)]
    batch0 = [t for t in trials if t["batch"] == 0]
    assert len(batch0) == 8 and np.allclose(batch0[FINAL]["weights"]["Q"],
                                            [10274.7, 10274.7, 1489.69, 26.5071, 26.5071, 0.40873], rtol=1e-5)
    xs = np.array([t["log10"] for t in batch0])
    out = os.path.join(LOGS, args.tag)
    if os.path.exists(out):
        raise SystemExit(f"{out} exists: never overwrite a run")
    tune_dir = os.path.join(out, "refs")              # the --paths subset as links, as tune_mpc_bo.main does
    os.makedirs(tune_dir)
    for n in PATHS:
        os.symlink(os.path.join(bo.REFS, "tune_mpc", n + ".csv"), os.path.join(tune_dir, n + ".csv"))
    eval_args = "--obs_noise"
    if args.of_lambda is not None:
        eval_args += f" --of_lambda {args.of_lambda:g}"
    if args.seed != 0:
        eval_args += f" --seed {args.seed}"
    eval_args_run = (eval_args + " " + args.infra_args).strip()
    res = bo.run_batch(xs, os.path.join(out, "batch"), tune_dir, 10, 1.0, eval_args_run, STARTS, args.controller)
    recs = []
    for k, (x, runs) in enumerate(zip(xs, res)):
        t = dict(batch=0, log10=x.tolist(), weights=bo.weights(x), eval_args=eval_args, controller=args.controller,
                 objective="bryson", starts=STARTS, runs=runs)
        t["J"] = bo.objective(t, None)
        t["J_per_start"] = {s: float(np.mean([m["bryson"] for m in r.values()])) for s, r in runs.items()}
        t["bryson_terms_per_start"] = {s: np.mean([m["bryson_terms"] for m in r.values()], 0).tolist()
                                       for s, r in runs.items()}
        if k == FINAL:
            t["d_hat"] = {s: {n: dhat_stats(os.path.join(out, "batch", s, f"trial_{k:03d}", n + ".csv"))
                              for n in PATHS} for s in STARTS}
        recs.append(t)
    os.makedirs(OUT, exist_ok=True)
    summary = common.run_metadata({"tag": args.tag, "controller": args.controller, "of_lambda": args.of_lambda,
                                   "seed": args.seed, "eval_args": eval_args, "infra_args": args.infra_args,
                                   "logs": out, "final_index": FINAL, "J_final": recs[FINAL]["J"],
                                   "J_all": [r["J"] for r in recs],
                                   "nmpc_recorded_J_final": bo.objective(batch0[FINAL], None), "trials": recs})
    common.write_json(os.path.join(OUT, f"{args.tag}.json"), summary)
    print(f"[stepA] {args.tag}: J(final weights) = {recs[FINAL]['J']:.4f}  (NMPC recorded "
          f"{summary['nmpc_recorded_J_final']:.4f}); per start "
          f"{ {s: round(v, 3) for s, v in recs[FINAL]['J_per_start'].items()} }", flush=True)


if __name__ == "__main__":
    main()
