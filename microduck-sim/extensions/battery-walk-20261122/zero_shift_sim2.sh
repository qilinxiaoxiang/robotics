#!/bin/zsh
# Second pass of zero_shift_sim.sh: which part of the shift tips the sim robot, and does walk61 fall left with it when the
# Fixed stand is skipped (--stand-s 0)? Mac mini plain mirror; output in zero_shift_sim/.
MAC=$HOME/code/robotics/microduck-sim/guide/firmware/mac
PY=$HOME/.venvs/flight-sim/bin/python
O=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122/zero_shift_sim
cd $MAC || exit 2
H=(--zero left_hip_roll 5.5 --zero right_hip_roll -3.5)
A=(--zero head_roll -3.5 --zero head_yaw -5)
B=(--model asbuilt --manifest current)
$PY brain_sim_check.py $B --vx 0 --walk-s 8 --stand-s 0 $H $A > $O/zero_shift_s0.out 2>&1 &
$PY brain_sim_check.py $B --vx 0 --walk-s 8 $H > $O/zero_hips.out 2>&1 &
$PY brain_sim_check.py $B --vx 0.25 --walk-s 14 --stand-s 0 $H $A > $O/walk_shift_s0.out 2>&1 &
$PY brain_sim_check.py $B --vx 0 --walk-s 8 $A > $O/zero_head.out 2>&1 &
wait
for f in zero_shift_s0 zero_hips walk_shift_s0 zero_head; do
  echo "== $f"; tail -1 $O/$f.out | $PY -c 'import json,sys; d=json.loads(sys.stdin.read()); print({k: d.get(k) for k in ["zero","fell_at","fall_dir","max_tilt","action_jumps","dist_x","yaw_deg","end_mode"]})'
done
