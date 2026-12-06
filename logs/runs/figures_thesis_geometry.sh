#!/bin/bash
# Handoff 5 Tasks B2 and D: wheel, roller and robot renders from robot_measured.urdf (Isaac Sim RTX path tracing).
# Raw renders + log under logs/eval/thesis_figures/geometry; the PNGs and render_cameras.json go to
# results/thesis/07_figures/.
set -e
source "$(dirname "$0")/../../env.sh"
D=logs/eval/thesis_figures/geometry; mkdir -p "$D"
$PY scripts/tools/render_urdf_geometry.py --out_dir "$D" --width 3200 --spp 256 --headless --enable_cameras \
    --kit_args "$KIT_PORTABLE" > "$D/run.log" 2>&1
grep -a "^\[render\] /\|^\[render\] logs" "$D/run.log"
cp "$D"/*.png "$D"/render_cameras.json results/thesis/07_figures/
