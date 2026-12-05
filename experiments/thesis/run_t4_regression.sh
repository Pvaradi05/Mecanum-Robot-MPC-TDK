#!/bin/bash
# Handoff 2, T4: rerun the Task 3b NMPC lanes (fixed heading of 20261205_092015, aligned tangent of
# 20261205_095622_aligned) with the current code WITHOUT the new option, same settings and references, for comparison
# with the stored logs (experiments/thesis/t4_regression_compare.py).
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
C=results/thesis/03_model_validation/closed_loop_logs
B=results/thesis/04_ofnmpc/t4_regression/$(date +%Y%m%d_%H%M%S)
mkdir -p $B
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
git rev-parse HEAD > $B/commit.txt
run() {
    $PY -u scripts/rsl_rl/eval_tracking.py --controller nmpc $NMPC_W --out $B/$1 --traj_dir $2 --headless \
        --kit_args "$KIT_PORTABLE" > $B/$1.log 2>&1
    echo "[t4] $1 exit $?"
}
run nmpc_fixed $C/20261205_092015/refs_fixed &
run nmpc_tangent $C/20261205_095622_aligned/refs_tangent &
wait
echo "[t4] done -> $B"
