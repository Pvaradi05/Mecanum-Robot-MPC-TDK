#!/bin/bash
# eval_noise_accuracy.sh from farther (2026-10-31): the LTV-MPC settled from 30 cm sideways + 120 deg; is 30 cm too
# close? The same weights (logs/tune_mpc/bo_turn #53), the noise and the test sets, 120 deg from 50 cm and from 100 cm
# sideways, the NMPC alongside. Lost above 2 m (eval_tracking.py --max_deviation; 1 m would end the 100 cm runs at once)
# -> logs/eval/noise_far_table.md, with the 30 cm rows of eval_noise_accuracy.sh.
# Start detached: setsid nohup bash logs/runs/eval_noise_far.sh > logs/runs/eval_noise_far.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
W="--mpc_Q 3.49422e+06 3.49422e+06 1e+06 37.9462 37.9462 12.5365 --mpc_R 400"
lane() {  # lane CONTROLLER -> logs/eval/CONTROLLER_turnw_noise_yDD_psi120/SET
    local c=$1 START SET name
    for START in "y50_psi120 0 0.5 2.094395" "y100_psi120 0 1.0 2.094395"; do
        set -- $START
        name=${c}_turnw_noise_$1
        for SET in test_shapes test_dynamic_slow test_corners_slow; do
            $PY -u scripts/rsl_rl/eval_tracking.py --controller $c $W --obs_noise --start_offset $2 $3 $4 \
                --max_deviation 2.0 --out logs/eval/$name/$SET --traj_dir $R/$SET --headless > logs/runs/eval_${name}_$SET.log 2>&1
            grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_${name}_$SET.log && echo "FAILED $name $SET"
        done
    done
}
lane mpc > logs/runs/eval_noise_far_mpc.out 2>&1 &
lane nmpc
wait
T=logs/eval/noise_far_table.md
rm -f $T
for D in 30 50 100; do
    $PY scripts/tools/report_path_types.py --out $T --after_settling \
        --title "$D cm oldalra + 120° irányhibával indulva, zajjal: a beállás után" --controllers \
        "mpc_turnw_noise_y${D}_psi120=LTV-MPC" "nmpc_turnw_noise_y${D}_psi120=NMPC" > /dev/null
done
cat logs/runs/eval_noise_far_mpc.out
echo "[noise far] DONE"
