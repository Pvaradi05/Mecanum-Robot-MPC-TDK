#!/bin/bash
# The RL with the 7 mm position kernel (torque_precise_seed0, Mecanum-Tracking-Torque-Precise-v0, early stop at 297) on
# the sets of eval_sharp_policy.sh and the 30 cm / 45 deg and 30 cm / 30 deg start errors. One run at a time.
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
CKPT=logs/rsl_rl/mecanum_tracking_torque/2026-10-30_14-30-39_torque_precise_seed0/model_297.pt
ev() {
    name=$1; shift
    $PY -u scripts/rsl_rl/eval_tracking.py --controller policy --checkpoint $CKPT "$@" --headless > logs/runs/eval_rl_precise_seed0_$name.log 2>&1
    grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_rl_precise_seed0_$name.log && echo "FAILED $name"
}
O=logs/eval/rl_precise_seed0
ev test_shapes --out $O/test_shapes --traj_dir $R/test_shapes
ev test_shapes_y30_psi30 --out $O/test_shapes_y30_psi30 --traj_dir $R/test_shapes --start_offset 0 0.3 0.523599
ev test_shapes_y40_psi45 --out $O/test_shapes_y40_psi45 --traj_dir $R/test_shapes --start_offset 0 0.4 0.785398
ev test_dynamic_slow --out $O/test_dynamic_slow --traj_dir $R/test_dynamic_slow
ev test_corners_slow --out $O/test_corners_slow --traj_dir $R/test_corners_slow
echo DONE
