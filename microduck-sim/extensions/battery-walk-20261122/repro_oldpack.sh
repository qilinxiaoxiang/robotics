#!/bin/zsh
# Stage Y1 anchor: does the fall condition of repro_seeds.sh (drop 0.036 + floor mu 0.4, zero command 15 s, 7.9 V)
# leave walk61/stand61 standing on the old 650 mAh backpack (manifest battery-20261104), where the robot stood and
# walked? 10 seeds without and 10 with the zero shift. Mac mini, detached; at most 4 at once.
MAC=$HOME/code/robotics/microduck-sim/guide/firmware/mac
PY=$HOME/.venvs/flight-sim/bin/python
O=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122/repro_oldpack
mkdir -p $O; HB=$O/heartbeat.txt
echo "$(date +%Y-%m-%dT%H:%M:%S) START" >> $HB
cd $MAC || exit 2
Z=(--zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5)
B=(--model asbuilt --manifest $HOME/code/robotics/microduck-sim/microduck_rl/cmu/model/manifests/battery-20261104.json --historical-model "Y1 anchor: 650 mAh backpack the robot walked on" --vx 0 --walk-s 15 --stand-s 0 --volt 7.9 --drop 0.036 --floor-mu 0.4)
n=0
for c in none shift; do
  for s in 0 1 2 3 4 5 6 7 8 9; do
    if [ $c = shift ]; then X=($Z); else X=(); fi
    $PY brain_sim_check.py $B $X --seed $s > $O/${c}_s$s.out 2>&1 &
    n=$((n+1)); (( n % 4 == 0 )) && wait
  done
done
wait
for f in $O/*_s*.out; do
  tail -1 $f | $PY -c 'import json,sys
try:
    d=json.loads(sys.stdin.read()); print(sys.argv[1].split("/")[-1][:-4], d.get("model",{}).get("variant"), d.get("fell_at"), d.get("fall_dir"), d.get("max_tilt"), d.get("action_jumps"))
except Exception as e: print(sys.argv[1], "no result")' $f
done > $O/summary.txt
echo "$(date +%Y-%m-%dT%H:%M:%S) DONE" >> $HB
