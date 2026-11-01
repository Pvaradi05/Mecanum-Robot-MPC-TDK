#!/bin/bash
# Tracking accuracy with the policy's training observation noise (2026-10-31; eval_tracking.py --obs_noise), before any
# optimisation with the noise: if the noise-free tuned weights track well enough with it, none is needed. The LTV-MPC and
# the NMPC with the same weights: trial #53 of the noise-free large-heading-error optimisation (logs/tune_mpc/bo_turn,
# the best with s = 0, J 2.35; its best #50 had s = 1.06, but the MPC has no S since 2026-10-28). On the three path
# types (the test sets), on the path, from 30 cm sideways + 30 deg and from 30 cm sideways + 120 deg
# -> logs/eval/noise_accuracy_table.md (tools/report_path_types.py).
# Start detached: setsid nohup bash logs/runs/eval_noise_accuracy.sh > logs/runs/eval_noise_accuracy.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
W="--mpc_Q 3.49422e+06 3.49422e+06 1e+06 37.9462 37.9462 12.5365 --mpc_R 400"
lane() {  # lane CONTROLLER: the three starts on every test set -> logs/eval/CONTROLLER_turnw_noise[_y30_psiDDD]/SET
    local c=$1 START off SET name
    for START in "" "y30_psi030 0 0.3 0.523599" "y30_psi120 0 0.3 2.094395"; do
        set -- $START
        name=${c}_turnw_noise${1:+_$1}; off=${1:+--start_offset $2 $3 $4}
        for SET in test_shapes test_dynamic_slow test_corners_slow; do
            $PY -u scripts/rsl_rl/eval_tracking.py --controller $c $W --obs_noise $off --out logs/eval/$name/$SET \
                --traj_dir $R/$SET --headless > logs/runs/eval_${name}_$SET.log 2>&1
            grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_${name}_$SET.log && echo "FAILED $name $SET"
        done
    done
}
lane mpc > logs/runs/eval_noise_accuracy_mpc.out 2>&1 &
lane nmpc
wait
T=logs/eval/noise_accuracy_table.md
rm -f $T
$PY scripts/tools/report_path_types.py --out $T --title "A pályán indulva, zajjal (--obs_noise)" --controllers \
    "mpc_turnw_noise=LTV-MPC" "nmpc_turnw_noise=NMPC" > /dev/null
for A in 030 120; do
    $PY scripts/tools/report_path_types.py --out $T --after_settling \
        --title "30 cm oldalra + ${A#0}° irányhibával indulva, zajjal: a beállás után" --controllers \
        "mpc_turnw_noise_y30_psi$A=LTV-MPC" "nmpc_turnw_noise_y30_psi$A=NMPC" > /dev/null
done
cat logs/runs/eval_noise_accuracy_mpc.out
echo "[noise accuracy] DONE"
