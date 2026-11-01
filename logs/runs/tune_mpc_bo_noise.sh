#!/bin/bash
# The MPC tuned under the policy's training observation noise (2026-10-30): the Bayesian optimisation of
# tune_mpc_bo.sh again, every trial with eval_tracking.py --obs_noise (the MPC's inputs get the same uniform noise as
# the policy's observations in training: +-5 mm / +-0.005 on every preview point, +-0.01 on the measured velocity;
# mpc_controller.MPCController._corrupt), warm-started from logs/tune_mpc/bo (8 batches instead of 14). Then the test
# sets with the same noise for every controller (RL: its observation corruption kept on) and without it.
# Waits for the RL training on the GPU (torque_precise2_seed0); alongside the optimisation, one run at a time, the
# controllers that do not depend on it. Start detached: setsid nohup bash logs/runs/tune_mpc_bo_noise.sh &
cd "$(dirname "$0")/../.."
PY=/home/bence.farkas@egroup.hu/miniconda3/envs/env_isaaclab/bin/python
R=source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs
RUNS=logs/rsl_rl/mecanum_tracking_torque
SHARP=$RUNS/2026-10-28_22-03-21_torque_sharp_seed0/model_276.pt
PRECISE=$RUNS/2026-10-30_14-30-39_torque_precise_seed0/model_297.pt
BRYSON="--mpc_Q 40000 40000 3283 2500 2500 100"
OLD_BO="--mpc_Q 1e+07 1e+07 1e+06 17.5888 17.5888 15.22"
SETS="test_shapes test_dynamic_slow test_corners_slow"
while kill -0 "$(cat logs/runs/torque_precise2_seed0.pid)" 2> /dev/null; do sleep 30; done
PRECISE2=$(ls -v $RUNS/*_torque_precise2_seed0/model_*.pt | tail -1)
echo "[noise] training done, $PRECISE2"
ev() {
    name=$1; shift
    $PY -u scripts/rsl_rl/eval_tracking.py "$@" --headless > logs/runs/eval_$name.log 2>&1
    grep -qE "Traceback|PhysX error|out of memory" logs/runs/eval_$name.log && echo "FAILED $name"
}
lane() {
    for SET in $SETS test_shapes_y30_psi30; do
        off=""; ref=$SET; [ $SET = test_shapes_y30_psi30 ] && off="--start_offset 0 0.3 0.523599" && ref=test_shapes
        ev rl_precise2_seed0_$SET --controller policy --checkpoint $PRECISE2 --out logs/eval/rl_precise2_seed0/$SET \
            --traj_dir $R/$ref $off
    done
    for SET in $SETS; do
        ev rl_sharp_seed0_obsnoise_$SET --controller policy --checkpoint $SHARP --obs_noise \
            --out logs/eval/rl_sharp_seed0_obsnoise/$SET --traj_dir $R/$SET
        ev rl_precise_seed0_obsnoise_$SET --controller policy --checkpoint $PRECISE --obs_noise \
            --out logs/eval/rl_precise_seed0_obsnoise/$SET --traj_dir $R/$SET
        ev rl_precise2_seed0_obsnoise_$SET --controller policy --checkpoint $PRECISE2 --obs_noise \
            --out logs/eval/rl_precise2_seed0_obsnoise/$SET --traj_dir $R/$SET
        ev mpc_bryson_obsnoise_$SET --controller mpc $BRYSON --obs_noise --out logs/eval/mpc_bryson_obsnoise/$SET \
            --traj_dir $R/$SET
        ev mpc_bo_obsnoise_$SET --controller mpc $OLD_BO --obs_noise --out logs/eval/mpc_bo_obsnoise/$SET \
            --traj_dir $R/$SET
    done
}
# LANE=0: the lane's runs are done (the first launch: the optimisation stopped at its argument parsing)
[ "${LANE:-1}" = 1 ] && lane > logs/runs/tune_mpc_bo_noise_lane.out 2>&1 &
$PY -u scripts/tools/tune_mpc_bo.py --out logs/tune_mpc/bo_noise --batches ${BATCHES:-8} --batch 8 --workers 10 \
    --eval_args=--obs_noise --warm_from logs/tune_mpc/bo/trials.jsonl
[ -s logs/tune_mpc/bo_noise/trials.jsonl ] || { echo "[noise] optimisation FAILED"; exit 1; }
$PY scripts/tools/tune_mpc_bo.py --out logs/tune_mpc/bo_noise --report logs/eval/mpc_bo_noise_table.md > /dev/null
NEW=$(grep -- "^--mpc_Q" logs/eval/mpc_bo_noise_table.md)
echo "[noise] best weights under noise: $NEW"
wait
for SET in $SETS; do
    ev mpc_bonoise_obsnoise_$SET --controller mpc $NEW --obs_noise --out logs/eval/mpc_bonoise_obsnoise/$SET --traj_dir $R/$SET
    ev mpc_bonoise_$SET --controller mpc $NEW --out logs/eval/mpc_bonoise/$SET --traj_dir $R/$SET
done
T=logs/eval/noise_comparison_table.md
rm -f $T
$PY scripts/tools/report_path_types.py --out $T --title "Tanítási zajjal mindkét irányítón (--obs_noise)" --controllers \
    "mpc_bryson_obsnoise=MPC, Bryson" "mpc_bo_obsnoise=MPC, BO (zajmentesen hangolt)" \
    "mpc_bonoise_obsnoise=MPC, BO (zajjal hangolt)" "rl_sharp_seed0_obsnoise=RL, 2 kernel" \
    "rl_precise_seed0_obsnoise=RL, 3 kernel (7 mm)" "rl_precise2_seed0_obsnoise=RL, 4 kernel (7 + 1.7 mm)" > /dev/null
$PY scripts/tools/report_path_types.py --out $T --title "Zaj nélkül (ideális szenzor)" --controllers \
    "mpc_wheel_kin=MPC, Bryson" "mpc_bo=MPC, BO (zajmentesen hangolt)" "mpc_bonoise=MPC, BO (zajjal hangolt)" \
    "rl_sharp_seed0=RL, 2 kernel" "rl_precise_seed0=RL, 3 kernel (7 mm)" "rl_precise2_seed0=RL, 4 kernel (7 + 1.7 mm)" > /dev/null
echo "[noise] DONE"
