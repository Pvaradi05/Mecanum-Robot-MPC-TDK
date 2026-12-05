#!/bin/bash
# Thesis handoff 3, Step B (2026-12-05): the offset-free NMPC's weights by EXACTLY the procedure of the NMPC stage of
# logs/runs/tune_bryson_noise.sh: Bryson objective, --obs_noise, the starts track / y30_psi90 / y30_psi150, the three
# tuning paths, 4 batches x 8 trials, 10 workers, seed 0, R = 400, warm-started from the LTV-MPC's trials
# (logs/tune_mpc/bo_bryson_noise/trials.jsonl). The only differences: --controller ofnmpc, --of_lambda LAMBDA (Step A's
# lambda*, the first argument) and the output folder. INFRA: machine-specific options (this account's Kit root, see
# env.sh) appended to --eval_args; they do not change the evaluation.
# Start detached: setsid nohup bash logs/runs/tune_ofnmpc_bryson_noise.sh <lambda*> > logs/runs/tune_ofnmpc_bryson_noise.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
LAMBDA=${1:?usage: tune_ofnmpc_bryson_noise.sh <lambda*>}
PY=${PY:-/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python}
[ -f env.sh ] && source env.sh > /dev/null
INFRA=${INFRA:-"--kit_args '$KIT_PORTABLE'"}
ARGS="--objective bryson --batch 8 --workers 10 --starts track=0,0,0 y30_psi90=0,0.3,90
      y30_psi150=0,0.3,150 --paths tune_smooth_001_tangent tune_polygon_000_fixed tune_tight_000_fixed"
LTV=logs/tune_mpc/bo_bryson_noise
OF=logs/tune_mpc/bo_ofnmpc_bryson_noise
$PY -u scripts/tools/tune_mpc_bo.py --controller ofnmpc --of_lambda $LAMBDA --out $OF --batches 4 \
    --warm_from $LTV/trials.jsonl --eval_args="--obs_noise $INFRA" $ARGS
[ -s $OF/trials.jsonl ] || { echo "[bryson] OF-NMPC optimisation FAILED"; exit 1; }
$PY scripts/tools/tune_mpc_bo.py --controller ofnmpc --out $OF --report logs/eval/ofnmpc_bo_bryson_noise_table.md > /dev/null
echo "[bryson] OF-NMPC: $(grep -- "^--mpc_Q" logs/eval/ofnmpc_bo_bryson_noise_table.md)"
echo "[bryson] DONE"
