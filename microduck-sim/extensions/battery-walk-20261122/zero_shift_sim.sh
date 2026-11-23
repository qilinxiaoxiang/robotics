#!/bin/zsh
# Does the robot's hip-roll zero shift (~/duck-zero-offset.json on the A7Z since 2026-11-20 17:07: left +5.5, right -3.5,
# head roll -3.5, head yaw -5) make walk61 fall to its left on the current robot (3000 mAh battery backpack)?
# Runs on the Mac mini plain mirror, detached:
#   nohup zsh ~/code/robotics/microduck-sim/extensions/battery-walk-20261122/zero_shift_sim.sh > /dev/null 2>&1 < /dev/null &
# Four cases, at most 4 at once: zero command in walk mode (8 s) and vx 0.25 (14 s), each with and without the shift.
# Output: zero_shift_sim/<case>.out (brain_sim_check summary) and a heartbeat zero_shift_sim/heartbeat.txt.
BW=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122
MAC=$HOME/code/robotics/microduck-sim/guide/firmware/mac
PY=$HOME/.venvs/flight-sim/bin/python
OUT=$BW/zero_shift_sim
mkdir -p $OUT
HB=$OUT/heartbeat.txt
echo "$(date +%Y-%m-%dT%H:%M:%S) START pid $$" >> $HB
cd $MAC || { echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED: no $MAC" >> $HB; exit 2; }
Z=(--zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5)
run() {  # name vx walk_s [extra...]
  local name=$1 vx=$2 ws=$3; shift 3
  $PY brain_sim_check.py --model asbuilt --manifest current --vx $vx --walk-s $ws --tick-log $OUT/$name.ticks.jsonl "$@" > $OUT/$name.out 2>&1
  echo "$(date +%Y-%m-%dT%H:%M:%S) $name rc $?" >> $HB
}
run zero_none 0 8 &
run zero_shift 0 8 $Z &
run walk_none 0.25 14 &
run walk_shift 0.25 14 $Z &
wait
echo "$(date +%Y-%m-%dT%H:%M:%S) DONE" >> $HB
