#!/bin/bash
# Is the Bryson-index objective of the Bayesian optimisations flat along q_omega? (2026-11-17, a question for the
# defence: the LTV-MPC's q_omega is ~315x the NMPC's.) One-at-a-time closed-loop sweeps around each optimisation's best
# weights, measured exactly as the optimisation measured a trial (tools/bo_sensitivity.py): q_pos, q_psi, q_omega over
# their search ranges, the others at the best; and 6 repeats of the best weights (the spread of J from the observation
# noise alone). The LTV-MPC first, then the NMPC (one after the other: the NMPC's time budget is wall-clock).
# -> logs/tune_mpc/sens_{ltv,nmpc}/sensitivity.jsonl; the report: tools/report_bo_flatness.py
# Start detached: setsid nohup bash logs/runs/bo_sensitivity.sh > logs/runs/bo_sensitivity.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
$PY -u scripts/tools/bo_sensitivity.py --trials logs/tune_mpc/bo_bryson_noise/trials.jsonl --out logs/tune_mpc/sens_ltv
$PY -u scripts/tools/bo_sensitivity.py --trials logs/tune_mpc/bo_nmpc_bryson_noise/trials.jsonl --out logs/tune_mpc/sens_nmpc
echo "[sens] DONE $(date +%H:%M)"
