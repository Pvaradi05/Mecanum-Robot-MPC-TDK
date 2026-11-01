#!/bin/bash
# Recovery video for final evaluation 1 (2026-11-01): the LTV-MPC, the NMPC and the RL from 100 cm sideways + 120 deg,
# side by side, on one path of each type of logs/eval/final_recovery/refs (polygon: square_small, smooth: figure8, tight:
# rose), 20 s each, one episode after the other; observation noise, 0.1 m/s, fixed heading, lost above 2 m; the MPCs with
# the best weights of their Bryson-index optimisation, the RL torque_turn_seed0 (as eval_final_recovery.sh).
# Other starts: video_recovery_paths.sh D_CM ANGLE_DEG (2026-11-01: also 30 cm + 45 deg and 30 cm + 135 deg).
# -> logs/videos/recovery_paths_<D>cm_<A>deg.mp4 (tools/compose_recovery_video.py)
# Start detached: setsid nohup bash logs/runs/video_recovery_paths.sh > logs/runs/video_recovery_paths.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
D=${1:-100}  # [cm]
A=${2:-120}  # [deg]
R=logs/eval/final_recovery/refs
RAW=logs/videos/raw/recovery_paths_${D}cm_${A}deg
Y=$(echo "$D / 100" | bc -l)  # [m]
PSI=$(echo "$A * 3.14159265358979 / 180" | bc -l)  # [rad]
SHAPES="square_small figure8 rose"
TURN=$(ls -v logs/rsl_rl/mecanum_tracking_torque/*_torque_turn_seed0/model_*.pt | tail -1)
COMMON="--task Mecanum-Tracking-Torque-Eval-v0 --traj_dir $R --shapes $SHAPES --start_offset 0 $Y $PSI --obs_noise
        --max_deviation 2.0 --max_steps 400 --cam_window 20 --width 640 --height 480 --cam_elev 60 --marker_scale 0.35
        --line_radius 0.008 --extra_s 1.0 --headless --enable_cameras"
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
SUB2="bal: LTV-MPC · közép: NMPC · jobb: RL · 0.1 m/s, fix irány, megfigyelési zajjal, valós idő"
$PY scripts/tools/compose_recovery_video.py --raw $RAW/ltv $RAW/nmpc $RAW/rl --shape $SHAPES \
    --who "LTV-MPC=linearizált, BO-súlyok" "NMPC=nemlineáris, BO-súlyok" "RL=±180°-on tanítva" \
    --title "Visszatérés $D cm-ről, $A°-os irányhibával" \
    --subtitle "1/3 · sokszög pálya: éles sarkú négyzet (60 × 60 cm)|$SUB2" \
               "2/3 · sima pálya: nyolcas|$SUB2" \
               "3/3 · szűk pálya: háromszirmú rózsa|$SUB2" \
    --out logs/videos/recovery_paths_${D}cm_${A}deg.mp4
echo "[video] DONE $(date +%H:%M)"
