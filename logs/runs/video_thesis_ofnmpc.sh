#!/bin/bash
# Thesis handoff 5, Task E (2026-12-06): videos of the offset-free NMPC, following video_accuracy.sh and
# video_demo_recovery.sh (same play_shapes.py protocol, camera style and compose tools; the overlays are in Hungarian
# like the existing thesis_media/videos/).
#   1. NMPC and OF-NMPC side by side on the circle at 0.10 m/s (logs/eval/final_accuracy/refs_s100/shapes_circle, the
#      accuracy evaluation's reference), starting on the path, fixed heading, observation noise, real time
#      -> thesis_media/videos/accuracy_circle_s100_nmpc_ofnmpc.mp4
#   2. OF-NMPC recovering from 100 cm sideways + 135 deg on the circle (logs/eval/final_recovery/refs/circle, the
#      handoff-4 Step 2 case), observation noise, lost above 2 m, shown until 1.2 s after settling at 2x
#      -> thesis_media/videos/demo_recovery_ofnmpc_100cm_135deg.mp4
# OF-NMPC = --controller ofnmpc --of_lambda 0.02 with the NMPC's weights (as eval_thesis_ofnmpc.sh).
cd "$(dirname "$0")/../.."
source env.sh > /dev/null
NMPC_W=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
OF="--controller ofnmpc --of_lambda 0.02 $NMPC_W"
INFRA=(--kit_args "$KIT_PORTABLE")
FF=$($PY -c "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())")
rec() {  # rec RAW NAME OPTIONS...
    local raw=$1 name=$2; shift 2
    $PY -u scripts/rsl_rl/play_shapes.py "$@" --raw_dir $raw/$name "${INFRA[@]}" > $raw/$name.log 2>&1
    grep -q "\[shapes\] raw videos" $raw/$name.log || echo "FAILED $raw/$name"
}
# 1. accuracy, circle, 0.10 m/s (one run at a time: the NMPC's 40 ms budget is not loaded by a parallel run)
RAW1=logs/videos/raw/thesis_accuracy_circle_s100
if [ ! -e $RAW1 ]; then
    mkdir -p $RAW1
    C1="--task Mecanum-Tracking-Torque-Eval-v0 --traj_dir logs/eval/final_accuracy/refs_s100 --shapes shapes_circle
        --obs_noise --width 640 --height 480 --cam_elev 60 --marker_scale 0.35 --line_radius 0.008 --extra_s 1.0
        --headless --enable_cameras"
    rec $RAW1 nmpc --controller nmpc $NMPC_W $C1
    rec $RAW1 ofnmpc $OF $C1
fi
SUB="bal: NMPC · jobb: OF-NMPC (zavarbecslő, λ = 0.02) · a pályán indulva, fix irány, megfigyelési zajjal, valós idő"
$PY scripts/tools/compose_accuracy_video.py --raw $RAW1/nmpc $RAW1/ofnmpc --shape shapes_circle \
    --who "NMPC=nemlineáris, BO-súlyok" "OF-NMPC=NMPC + zavarbecslő" \
    --title "Pályakövetési pontosság: kör, 0.10 m/s" --subtitle "kör pálya|$SUB" \
    --out logs/videos/accuracy_circle_s100_nmpc_ofnmpc.mp4
$FF -loglevel error -y -i logs/videos/accuracy_circle_s100_nmpc_ofnmpc.mp4 -c:v libx264 -crf 18 -preset slow \
    -pix_fmt yuv420p -movflags +faststart thesis_media/videos/accuracy_circle_s100_nmpc_ofnmpc.mp4
# 2. recovery, 100 cm / 135 deg, circle
RAW2=logs/videos/raw/thesis_demo_recovery_ofnmpc_100cm_135deg
PSI=2.356194  # 135 deg exactly as eval_thesis_ofnmpc.sh passed it (awk %g), so the run is the evaluation's run
if [ ! -e $RAW2 ]; then
    mkdir -p $RAW2
    rec $RAW2 ofnmpc $OF --task Mecanum-Tracking-Torque-Eval-v0 --traj_dir logs/eval/final_recovery/refs --shapes circle \
        --start_offset 0 1.0 $PSI --obs_noise --max_deviation 2.0 --max_steps 400 --cam_window 8 --cam_zoom 1.15 \
        --width 1920 --height 1080 --cam_elev 55 --marker_scale 0.5 --line_radius 0.012 --extra_s 1.0 \
        --robot_color 0.025 0.025 0.03 --heading_arrows 0.4 --headless --enable_cameras
fi
$PY scripts/tools/compose_demo_recovery.py --raw $RAW2/ofnmpc --shape circle \
    --who "OF-NMPC=NMPC + zavarbecslő (λ = 0.02)" \
    --title "Visszatérés 100 cm-ről, 135°-os irányhibával" --after_s 1.2 --speed 2 --fps 40 \
    --out logs/videos/demo_recovery_ofnmpc_100cm_135deg.mp4
$FF -loglevel error -y -i logs/videos/demo_recovery_ofnmpc_100cm_135deg.mp4 -c:v libx264 -crf 18 -preset slow \
    -pix_fmt yuv420p -movflags +faststart thesis_media/videos/demo_recovery_ofnmpc_100cm_135deg.mp4
echo "[video] DONE $(date +%H:%M)"
