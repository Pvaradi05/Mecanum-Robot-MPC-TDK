#!/bin/bash
# The RL (torque_turn_seed0) from 100 cm sideways + 120 deg with the noise (2026-10-31), next to the LTV-MPC and the
# NMPC of eval_noise_far.sh (bo_turn #53 weights): it learnt starts up to 40 cm, so this is beyond them. Lost above 2 m.
# Start detached: setsid nohup bash logs/runs/eval_rl_far.sh > logs/runs/eval_rl_far.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
TURN=logs/rsl_rl/mecanum_tracking_torque/2026-10-31_14-06-12_torque_turn_seed0/model_325.pt
for SET in test_shapes test_dynamic_slow test_corners_slow; do
    $PY -u scripts/rsl_rl/eval_tracking.py --controller policy --checkpoint $TURN --obs_noise --start_offset 0 1.0 2.094395 \
        --max_deviation 2.0 --out logs/eval/rl_turn_seed0_noise_y100_psi120/$SET --traj_dir $R/$SET --headless \
        > logs/runs/eval_rl_turn_seed0_noise_y100_psi120_$SET.log 2>&1 &
done
wait
grep -lE "Traceback|PhysX error|out of memory" logs/runs/eval_rl_turn_seed0_noise_y100_psi120_*.log && echo FAILED
echo "[rl far] DONE"
