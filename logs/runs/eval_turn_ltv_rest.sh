#!/bin/bash
# The LTV-MPC runs of the tune_mpc_bo_turn.sh grid that never ran (2026-10-31): its grid() and ev() shared the variable
# `name`, so every output folder name grew by the previous run's and from 70 deg on the log names were too long for the
# file system (the runs did not start). The 24 that ran were moved to their right folders; here the other 48: Bryson,
# the tracking-only BO weights and the large-angle BO weights at 70 deg (test_corners_slow) and 90..180 deg.
# Start detached: setsid nohup bash logs/runs/eval_turn_ltv_rest.sh > logs/runs/eval_turn_ltv_rest.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
declare -A Q=([mpc_bryson]="--mpc_Q 40000 40000 3283 2500 2500 100" [mpc_bo]="--mpc_Q 1e+07 1e+07 1e+06 17.5888 17.5888 15.22"
              [mpc_boturn]="$(grep -- "^--mpc_Q" logs/eval/mpc_bo_turn_table.md)")
for C in mpc_bryson mpc_bo mpc_boturn; do
    for A in 70 90 120 150 175 180; do
        d=$(printf "%03d" $A); rad=$(awk "BEGIN { printf \"%.6f\", $A * atan2(0, -1) / 180 }")
        for SET in test_shapes test_dynamic_slow test_corners_slow; do
            [ -d logs/eval/${C}_y30_psi$d/$SET ] && continue
            $PY -u scripts/rsl_rl/eval_tracking.py --controller mpc ${Q[$C]} --start_offset 0 0.3 $rad \
                --out logs/eval/${C}_y30_psi$d/$SET --traj_dir $R/$SET --headless > logs/runs/eval_${C}_y30_psi${d}_$SET.log 2>&1
            grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_${C}_y30_psi${d}_$SET.log && echo "FAILED $C $A $SET"
        done
    done
done
echo "[ltv rest] DONE"
