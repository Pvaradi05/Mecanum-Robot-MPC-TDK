#!/bin/bash
# Handoff 5 Task A: Fig. 3-2 scene renders (render_training_scene.py, TDK policy). Raw renders + logs under
# logs/eval/thesis_figures/scene_*; the PNGs are copied to results/thesis/07_figures/.
set -e
source "$(dirname "$0")/../../env.sh"
CKPT=logs/rsl_rl/mecanum_tracking_torque/2026-10-31_14-06-12_torque_turn_seed0/model_325.pt
OUT=results/thesis/07_figures
run() {  # name, extra args...
  local name=$1; shift
  [ -n "$ONLY" ] && [ "$ONLY" != "$name" ] && return 0
  local D=logs/eval/thesis_figures/$name; mkdir -p "$D"
  $PY scripts/rsl_rl/render_training_scene.py --task Mecanum-Tracking-Torque-Turn-v0 --checkpoint $CKPT \
      --out_dir "$D" --prefix "$name" --settle_renders 30 --headless --enable_cameras --kit_args "$KIT_PORTABLE" "$@" > "$D/run.log" 2>&1
  grep -a "^\[scene\]" "$D/run.log"
  cp "$D"/${name}_t*.png $OUT/
}
run scene_many --num_envs 100 --spacing 1.5 --seed 11 --cam_azim 45 --cam_elev 38 --cam_dist ${MANY_DIST:-19.5} \
    --lookat_dy ${MANY_DY:-2.5} --width 3200 --height 2000 --times 3.0 6.0 9.0
run scene_few --num_envs 9 --spacing 1.3 --seed 11 --cam_azim 60 --cam_elev 40 --cam_dist ${FEW_DIST:-5.4} \
    --lookat_dy ${FEW_DY:-0.8} --width 3200 --height 2000 --times 2.5 5.5 8.5
