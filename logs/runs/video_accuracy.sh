#!/bin/bash
# Accuracy video for final evaluation 2 (2026-11-01): the LTV-MPC, the NMPC and the RL side by side at the highest
# speed (0.12 m/s, the references of eval_final_accuracy.sh), starting on the path, one full lap each of a smooth
# (shapes_figure8), a tight (dynamic_rose) and two sharp-cornered paths (corners_sharp_square, corners_straight_turn), one
# episode after the other; observation noise, fixed heading; the controllers of eval_final_accuracy.sh. Below the
# camera frames a true-scale zoom around the reference point and the position error over time with the running RMSE.
# -> logs/videos/accuracy_s120.mp4 (tools/compose_accuracy_video.py)
# Start detached: setsid nohup bash logs/runs/video_accuracy.sh > logs/runs/video_accuracy.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=logs/eval/final_accuracy/refs_s120
RAW=logs/videos/raw/accuracy_s120
SHAPES="shapes_figure8 dynamic_rose corners_sharp_square corners_straight_turn"
TURN=$(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_turn_seed0/model_*.pt | tail -1)
COMMON="--task Mecanum-Tracking-Torque-Eval-v0 --traj_dir $R --shapes $SHAPES --obs_noise --width 640 --height 480
        --cam_elev 60 --marker_scale 0.35 --line_radius 0.008 --extra_s 1.0 --headless --enable_cameras"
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
SUB2="bal: LTV-MPC · közép: NMPC · jobb: RL · a pályán indulva, fix irány, megfigyelési zajjal, valós idő"
$PY scripts/tools/compose_accuracy_video.py --raw $RAW/ltv $RAW/nmpc $RAW/rl --shape $SHAPES \
    --who "LTV-MPC=linearizált, BO-súlyok" "NMPC=nemlineáris, BO-súlyok" "RL=±180°-on tanítva" \
    --title "Pályakövetési pontosság, 0.12 m/s" \
    --subtitle "1/4 · sima pálya: nyolcas|$SUB2" \
               "2/4 · szűk pálya: háromszirmú rózsa|$SUB2" \
               "3/4 · sokszög pálya: éles sarkú négyzet (60 × 60 cm)|$SUB2" \
               "4/4 · sokszög pálya: 1 m egyenes, éles 135°-os fordulás, 0.5 m egyenes|$SUB2" \
    --out logs/videos/accuracy_s120.mp4
echo "[video] DONE $(date +%H:%M)"
