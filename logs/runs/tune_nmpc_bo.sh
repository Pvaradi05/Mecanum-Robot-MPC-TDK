#!/bin/bash
# Bayesian optimisation of the NMPC's weights (q_pos, q_psi, q_v, q_omega; r = 400; no s: the NMPC's cost has no
# torque-change term) in the closed loop, the LTV-MPC's tune_mpc_bo.sh for --controller nmpc: the same tuning paths
# (refs/tune_mpc), bounds, objective and budget (14 batches x 8 trials, each batch one Isaac process, the controllers in
# 10 worker processes). The torque-change cap is the LTV-MPC run's (3 x 3.0893 mNm, the Bryson weights' there), so both
# controllers are tuned on the same objective. Then the report -> logs/eval/nmpc_bo_table.md.
# Run as a user who does not own the Isaac Lab env: TMPDIR, --kit_args --portable-root (README, "NMPC"); PYTHONPATH
# picks this tree's package. Resumes from logs/tune_mpc/bo_nmpc/trials.jsonl.
# Start detached: setsid nohup bash logs/runs/tune_nmpc_bo.sh > logs/runs/tune_nmpc_bo.log 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
export TMPDIR=$HOME/.cache/isaaclab_tmp PYTHONPATH=$PWD/source/mecanum_tracking_ws ACADOS_SOURCE_DIR=${ACADOS_SOURCE_DIR:-$HOME/acados}
mkdir -p $TMPDIR
CAP=9.267810279685108  # 3 x trials[0]["du_rms_mnm"] of logs/tune_mpc/bo (the LTV-MPC run)
$PY -u scripts/tools/tune_mpc_bo.py --controller nmpc --out logs/tune_mpc/bo_nmpc --batches ${BATCHES:-14} --batch 8 \
    --workers ${WORKERS:-10} --du_cap $CAP --eval_args="--kit_args '--portable-root $HOME/.cache/isaacsim_portable'"
[ -s logs/tune_mpc/bo_nmpc/trials.jsonl ] || { echo "[nmpc bo] FAILED"; exit 1; }
$PY scripts/tools/tune_mpc_bo.py --controller nmpc --out logs/tune_mpc/bo_nmpc --du_cap $CAP \
    --report logs/eval/nmpc_bo_table.md > /dev/null
echo "[nmpc bo] best weights: $(grep -- "^--mpc_Q" logs/eval/nmpc_bo_table.md)"
echo "[nmpc bo] DONE"
