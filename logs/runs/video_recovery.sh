#!/bin/bash
# Recovery video (2026-10-31): the LTV-MPC, the NMPC and the RL from 100 cm sideways + 120 deg, side by side, with the
# observation noise, on the circle of test_shapes (0.1 m/s), 15 s; the MPCs with the best weights of their Bryson-index
# optimisation (logs/eval/{mpc,nmpc}_bo_bryson_noise_table.md), the RL torque_turn_seed0. Lost above 2 m.
# -> logs/videos/recovery_100cm_120deg.mp4 (tools/compose_recovery_video.py)
# Start detached: setsid nohup bash logs/runs/video_recovery.sh > logs/runs/video_recovery.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs/test_shapes
RAW=logs/videos/raw/recovery
TURN=$(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_turn_seed0/model_*.pt | tail -1)
COMMON="--task Mecanum-Tracking-Torque-Eval-v0 --traj_dir $R --shapes circle --start_offset 0 1.0 2.094395 --obs_noise
        --max_deviation 2.0 --max_steps 300 --cam_window 15 --width 640 --height 480 --cam_elev 60 --marker_scale 0.35
        --line_radius 0.008 --extra_s 0 --headless --enable_cameras"
rec() {  # rec NAME CONTROLLER-OPTIONS...
    local name=$1; shift
    $PY -u scripts/rsl_rl/play_shapes.py "$@" $COMMON --raw_dir $RAW/$name > $RAW/$name.log 2>&1
    grep -q "\[shapes\] raw videos" $RAW/$name.log || echo "FAILED $name"
}
rm -rf $RAW; mkdir -p $RAW
rec ltv --controller mpc $(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md) &
rec nmpc --controller nmpc $(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md) &
rec rl --controller policy --checkpoint $TURN &
wait
$PY scripts/tools/compose_recovery_video.py --raw $RAW/ltv $RAW/nmpc $RAW/rl \
    --who "LTV-MPC=linearizált, BO-súlyok" "NMPC=nemlineáris, BO-súlyok" "RL=±180°-on tanítva" \
    --title "Visszatérés 100 cm-ről, 120°-os irányhibával" \
    --subtitle "bal: LTV-MPC · közép: NMPC · jobb: RL|kör pálya (R = 75 cm), 0.1 m/s, fix irány, megfigyelési zajjal, valós idő" \
    --out logs/videos/recovery_100cm_120deg.mp4
echo "[video] DONE"
