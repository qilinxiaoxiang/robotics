#!/bin/bash
# usage: batch.sh LABEL ; heading-hold cases with bw-c2-s1b models -> ~/code/hdg1122/LABEL/NAME.out, status.txt
LABEL="$1"
OUT="$HOME/code/hdg1122/$LABEL"
mkdir -p "$OUT"
cd "$HOME/code/robotics/microduck-sim/guide/firmware/${SIMDIR:-mac}" || exit 1
M="$HOME/code/robotics/microduck-sim/microduck_rl/cmu/deploy/runs/bw-c2-s1b/models"
run() {
  local name="$1"; shift
  python3 brain_sim_check.py --model asbuilt --manifest current --models "$M" --volt 7.6 --drop 0.036 \
    --walk-s 8 --after-walk 1 "$@" > "$OUT/$name.out" 2> "$OUT/$name.err"
  echo "$name exit $?" >> "$OUT/status.txt"
}
run w30_s0 --vx 0.3 --seed 0 &
run w30_s1 --vx 0.3 --seed 1 &
run w30_tq+010 --vx 0.3 --yaw-torque 0.010 &
run w30_tq-010 --vx 0.3 --yaw-torque -0.010 &
run w30_tq+020 --vx 0.3 --yaw-torque 0.020 &
wait
run w25_tq+010 --vx 0.25 --yaw-torque 0.010 &
run spin_r --vx 0 --vtheta -0.5 &
run spin_l --vx 0 --vtheta 0.5 &
run arc_r --vx 0.3 --vtheta -0.5 &
run spin_r_tq --vx 0 --vtheta -0.5 --yaw-torque 0.010 &
wait
echo DONE >> "$OUT/status.txt"
