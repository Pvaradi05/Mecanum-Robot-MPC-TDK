#!/bin/bash
# The NMPC's Bayesian optimisation with the noise and large heading errors (2026-10-31), after the LTV-MPC's
# (tune_ltv_noise.sh, logs/tune_mpc/bo_turn_noise; waits for it and writes its table): the same objective and du cap
# (3 x the Bryson weights' torque change in the LTV-MPC run), warm-started from the LTV-MPC's trials (near the reference
# both behave alike: with the same weights the same accuracy, logs/eval/noise_accuracy_table.md), 4 batches; resume with
# BATCHES=6 if the best still improves. Alongside, a quick check: the NMPC with the LTV-MPC's best weights, with the
# noise, on the path and from 30 cm + 30 deg, 30 cm + 120 deg, 100 cm + 120 deg, next to its noise-free tuned weights
# (bo_turn #53, eval_noise_accuracy.sh / eval_noise_far.sh) -> logs/eval/nmpc_ltvw_noise_table.md. No evaluation
# with the NMPC's own result (its criteria come later).
# Start detached: setsid nohup bash logs/runs/tune_nmpc_noise.sh > logs/runs/tune_nmpc_noise.out 2>&1 < /dev/null &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
LTV_BO=logs/tune_mpc/bo_turn_noise
while pgrep -f "tune_mpc_bo.py --out $LTV_BO " > /dev/null; do sleep 60; done
[ "$(wc -l < $LTV_BO/trials.jsonl)" -ge 48 ] || { echo "[nmpc noise] the LTV-MPC optimisation did not finish"; exit 1; }
$PY scripts/tools/tune_mpc_bo.py --out $LTV_BO --report logs/eval/mpc_bo_turn_noise_table.md > /dev/null
W=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_turn_noise_table.md)
CAP=$($PY -c "import json; print(repr(3.0 * json.loads(open('$LTV_BO/trials.jsonl').readline())['du_rms_mnm']))")
echo "[nmpc noise] LTV-MPC best weights: $W (du cap $CAP mNm)"
lane() {  # lane START... ("" = on the path; NAME DX DY DPSI) -> logs/eval/nmpc_ltvw_noise[_NAME]/SET
    local START SET name off
    for START in "$@"; do
        set -- $START
        name=nmpc_ltvw_noise${1:+_$1}; off=${1:+--start_offset $2 $3 $4 --max_deviation 2.0}
        for SET in test_shapes test_dynamic_slow test_corners_slow; do
            $PY -u scripts/rsl_rl/eval_tracking.py --controller nmpc $W --obs_noise $off --out logs/eval/$name/$SET \
                --traj_dir $R/$SET --headless > logs/runs/eval_${name}_$SET.log 2>&1
            grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_${name}_$SET.log && echo "FAILED $name $SET"
        done
    done
}
(lane "" "y30_psi030 0 0.3 0.523599"; echo "[nmpc noise] lane 1 done") > logs/runs/tune_nmpc_noise_lane1.out 2>&1 &
(lane "y30_psi120 0 0.3 2.094395" "y100_psi120 0 1.0 2.094395"; echo "[nmpc noise] lane 2 done") \
    > logs/runs/tune_nmpc_noise_lane2.out 2>&1 &
$PY -u scripts/tools/tune_mpc_bo.py --controller nmpc --out logs/tune_mpc/bo_nmpc_turn_noise --batches ${BATCHES:-4} \
    --batch 8 --workers 10 --du_cap $CAP --eval_args=--obs_noise --warm_from $LTV_BO/trials.jsonl \
    --starts track=0,0,0 y30_psi90=0,0.3,90 y30_psi150=0,0.3,150 \
    --paths tune_smooth_001_tangent tune_polygon_000_fixed tune_tight_000_fixed
[ -s logs/tune_mpc/bo_nmpc_turn_noise/trials.jsonl ] && $PY scripts/tools/tune_mpc_bo.py --controller nmpc \
    --out logs/tune_mpc/bo_nmpc_turn_noise --du_cap $CAP --report logs/eval/nmpc_bo_turn_noise_table.md > /dev/null \
    && echo "[nmpc noise] NMPC best weights: $(grep -- "^--mpc_Q" logs/eval/nmpc_bo_turn_noise_table.md)" \
    || echo "[nmpc noise] NMPC optimisation FAILED"
wait
T=logs/eval/nmpc_ltvw_noise_table.md
rm -f $T
$PY scripts/tools/report_path_types.py --out $T --title "A pályán indulva, zajjal (--obs_noise)" --controllers \
    "nmpc_turnw_noise=NMPC, zaj nélkül hangolt (bo_turn #53)" "nmpc_ltvw_noise=NMPC, az LTV-MPC zajjal hangolt súlyai" > /dev/null
for S in "y30_psi030 30 cm + 30°" "y30_psi120 30 cm + 120°" "y100_psi120 100 cm + 120°"; do
    set -- $S
    $PY scripts/tools/report_path_types.py --out $T --after_settling \
        --title "${*:2} kezdeti hibával indulva, zajjal: a beállás után" --controllers \
        "nmpc_turnw_noise_$1=NMPC, zaj nélkül hangolt (bo_turn #53)" \
        "nmpc_ltvw_noise_$1=NMPC, az LTV-MPC zajjal hangolt súlyai" > /dev/null
done
cat logs/runs/tune_nmpc_noise_lane*.out
echo "[nmpc noise] DONE"
