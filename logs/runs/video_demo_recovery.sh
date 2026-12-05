#!/bin/bash
# Presentation demo video 3 (2026-11-16): recovery from 100 cm sideways + 135 deg, the RL, the NMPC and the LTV-MPC one
# after the other (~15 s). The protocol of video_recovery_paths.sh (final evaluation 1): figure8 of
# logs/eval/final_recovery/refs, observation noise, 0.1 m/s, fixed heading, lost above 2 m, the MPCs with the best
# weights of their Bryson-index optimisation, the RL torque_turn_seed0; here a black robot, its heading (white arrow) and
# the reference heading (red arrow), 10 s raw each, shown until 1.2 s after settling at 2x (tools/compose_demo_recovery.py).
# -> thesis_media/videos/demo_recovery_100cm_135deg.mp4
# Options: --record_only (the Isaac runs only), --compose_only (the video from the existing raw runs).
# Start detached: setsid nohup bash logs/runs/video_demo_recovery.sh > logs/runs/video_demo_recovery.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
RAW=logs/videos/raw/demo_recovery_100cm_135deg
PSI=$(echo "135 * 3.14159265358979 / 180" | bc -l)
TURN=logs/rsl_rl/mecanum_tracking_torque/2026-10-31_14-06-12_torque_turn_seed0/model_325.pt
COMMON="--task Mecanum-Tracking-Torque-Eval-v0 --traj_dir logs/eval/final_recovery/refs --shapes figure8
        --start_offset 0 1.0 $PSI --obs_noise --max_deviation 2.0 --max_steps 200 --cam_window 8 --cam_zoom 1.15
        --width 1920 --height 1080 --cam_elev 55 --marker_scale 0.5 --line_radius 0.012 --extra_s 1.0
        --robot_color 0.025 0.025 0.03 --heading_arrows 0.4 --headless --enable_cameras"
rec() {  # rec NAME CONTROLLER-OPTIONS...
    local name=$1; shift
    $PY -u scripts/rsl_rl/play_shapes.py "$@" $COMMON --raw_dir $RAW/$name > $RAW/$name.log 2>&1
    grep -q "\[shapes\] raw videos" $RAW/$name.log || echo "FAILED $name"
}
if [ "$1" != "--compose_only" ]; then
    rm -rf $RAW; mkdir -p $RAW
    rec rl --controller policy --checkpoint $TURN &
    rec nmpc --controller nmpc $(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md) &
    rec ltv --controller mpc $(grep -- "^--mpc_Q" logs/eval/mpc_bo_bryson_noise_table.md) &
    wait
fi
[ "$1" == "--record_only" ] && exit 0
$PY scripts/tools/compose_demo_recovery.py --raw $RAW/rl $RAW/nmpc $RAW/ltv --shape figure8 \
    --who "RL=megerősítéses tanulás" "NMPC=nemlineáris prediktív szabályozó" "LTV-MPC=linearizált prediktív szabályozó" \
    --title "Visszatérés 100 cm-ről, 135°-os irányhibával" --after_s 1.2 --speed 2 --fps 40 \
    --out logs/videos/demo_recovery_100cm_135deg.mp4
FF=$($PY -c "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())")
$FF -loglevel error -y -i logs/videos/demo_recovery_100cm_135deg.mp4 -c:v libx264 -crf 18 -preset slow -pix_fmt yuv420p \
    -movflags +faststart thesis_media/videos/demo_recovery_100cm_135deg.mp4
echo "[video] DONE $(date +%H:%M)"
