#!/bin/zsh
# Walking variant of repro_seeds.sh: vx 0.25 for 15 s instead of zero command, same fall condition (shift, 7.9 V, drop 0.036, mu 0.4).
# Stage Y1 yardstick: fall rate of walk61/stand61 in balance stand (zero command, 15 s, --stand-s 0) on the current
# model under the robot's conditions (zero shift, 7.9 V) with servo read drops 0.036 and with floor friction 0.4,
# seeds 0-9 each. repro_fall.sh found falls in 1 of 3 drop seeds and at mu 0.4. Mac mini, detached; at most 4 at once.
# Options: --models DIR (walk61.onnx + stand61.onnx, passed to brain_sim_check.py), --tag NAME (output in
# repro_walk/NAME/), --walk-s SECONDS (default 15). No options = the original Y1 run.
MAC=$HOME/code/robotics/microduck-sim/guide/firmware/mac
PY=$HOME/.venvs/flight-sim/bin/python
O=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122/repro_walk
M=(); WS=15
while (( $# )); do
  case $1 in
    --models) M=(--models $2); shift 2;;
    --tag) O=$O/$2; shift 2;;
    --walk-s) WS=$2; shift 2;;
    *) echo "unknown argument $1" >&2; exit 2;;
  esac
done
mkdir -p $O; HB=$O/heartbeat.txt
echo "$(date +%Y-%m-%dT%H:%M:%S) START models=${M[2]:-default} walk_s=$WS" >> $HB
cd $MAC || exit 2
R=(--zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5 --volt 7.9 $M)
n=0
for c in both; do
  case $c in drop) X=(--drop 0.036);; mu04) X=(--floor-mu 0.4);; both) X=(--drop 0.036 --floor-mu 0.4);; esac
  for s in 0 1 2 3 4 5 6 7 8 9; do
    $PY brain_sim_check.py --model asbuilt --manifest current --vx 0.25 --walk-s $WS --stand-s 0 $R $X --seed $s > $O/${c}_s$s.out 2>&1 &
    n=$((n+1)); (( n % 4 == 0 )) && wait
  done
done
wait
for f in $O/*_s*.out; do
  tail -1 $f | $PY -c 'import json,sys
try:
    d=json.loads(sys.stdin.read()); print(sys.argv[1].split("/")[-1][:-4], d.get("fell_at"), d.get("fall_dir"), d.get("max_tilt"), d.get("action_jumps"))
except Exception as e: print(sys.argv[1], "no result")' $f
done > $O/summary.txt
echo "$(date +%Y-%m-%dT%H:%M:%S) DONE" >> $HB
