#!/bin/bash
# The Bayesian optimisations on the closed-loop Bryson index (2026-10-31; tune_mpc_bo.py --objective bryson): per run
# the time average of the MPC's stage cost with the Bryson weights (5 mm, 1 deg, 20 mm/s, 0.1 rad/s, 50 mNm), the
# paths' mean per start, the starts' geometric mean; no settling-time term, no torque-change cap (the RL's reward is
# no such combination either). With the policy's training observation noise (--obs_noise), S = 0, on the path and from
# 30 cm + 90 deg and 30 cm + 150 deg (within the RL's training starts: 40 cm, 180 deg), the three tuning paths of
# tune_mpc_bo_turn.sh. 1) The LTV-MPC from scratch (the Bryson weights, Sobol points, then the GP), 8 batches;
# 2) the NMPC warm-started from 1), 4 batches. No evaluation afterwards (its criteria come later).
# Start detached: setsid nohup bash logs/runs/tune_bryson_noise.sh > logs/runs/tune_bryson_noise.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
ARGS="--objective bryson --batch 8 --workers 10 --eval_args=--obs_noise --starts track=0,0,0 y30_psi90=0,0.3,90
      y30_psi150=0,0.3,150 --paths tune_smooth_001_tangent tune_polygon_000_fixed tune_tight_000_fixed"
LTV=logs/tune_mpc/bo_bryson_noise
NMPC=logs/tune_mpc/bo_nmpc_bryson_noise
$PY -u scripts/tools/tune_mpc_bo.py --out $LTV --batches ${LTV_BATCHES:-8} $ARGS
[ -s $LTV/trials.jsonl ] || { echo "[bryson] LTV-MPC optimisation FAILED"; exit 1; }
$PY scripts/tools/tune_mpc_bo.py --out $LTV --report logs/eval/mpc_bo_bryson_noise_table.md > /dev/null
echo "[bryson] LTV-MPC: $(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md)"
$PY -u scripts/tools/tune_mpc_bo.py --controller nmpc --out $NMPC --batches ${NMPC_BATCHES:-4} --warm_from $LTV/trials.jsonl $ARGS
[ -s $NMPC/trials.jsonl ] || { echo "[bryson] NMPC optimisation FAILED"; exit 1; }
$PY scripts/tools/tune_mpc_bo.py --controller nmpc --out $NMPC --report logs/eval/nmpc_bo_bryson_noise_table.md > /dev/null
echo "[bryson] NMPC: $(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)"
echo "[bryson] DONE"
