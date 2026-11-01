#!/bin/bash
# The LTV-MPC's Bayesian optimisation with the noise and large heading errors (2026-10-31), without the torque-change
# penalty (S = 0; tune_mpc_bo.py no longer searches s): the objective of tune_mpc_bo_turn.sh (logs/tune_mpc/bo_turn: the
# tracking error without an initial error + 1 mm/s x the settling time from 30 cm + 90 deg and 30 cm + 150 deg, on
# three tuning paths; du cap 3 x the Bryson weights') with the policy's training observation noise (--obs_noise: with it
# that run's weights track at 2.5 mm but chatter, logs/eval/noise_accuracy_table.md), warm-started from it (s dropped).
# 6 batches; resume with BATCHES=8 if the best still improves. No evaluation afterwards (its criteria come later; the
# 2026-10-31 run had one, removed while it optimised: tune_nmpc_noise.sh writes its table and goes on with the NMPC).
# Start detached: setsid nohup bash logs/runs/tune_ltv_noise.sh > logs/runs/tune_ltv_noise.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
BO=logs/tune_mpc/bo_turn_noise
$PY -u scripts/tools/tune_mpc_bo.py --out $BO --batches ${BATCHES:-6} --batch 8 --workers 10 --eval_args=--obs_noise \
    --warm_from logs/tune_mpc/bo_turn/trials.jsonl --starts track=0,0,0 y30_psi90=0,0.3,90 y30_psi150=0,0.3,150 \
    --paths tune_smooth_001_tangent tune_polygon_000_fixed tune_tight_000_fixed
[ -s $BO/trials.jsonl ] || { echo "[ltv noise] optimisation FAILED"; exit 1; }
$PY scripts/tools/tune_mpc_bo.py --out $BO --report logs/eval/mpc_bo_turn_noise_table.md > /dev/null
echo "[ltv noise] best weights: $(grep -- "^--mpc_Q" logs/eval/mpc_bo_turn_noise_table.md)"
