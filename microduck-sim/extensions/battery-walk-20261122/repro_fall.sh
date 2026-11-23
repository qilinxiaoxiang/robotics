#!/bin/zsh
# Stage Y1: which robot condition makes the sim reproduce the robot's fall in balance stand (walk mode, zero command,
# stand61) with the 3000 mAh battery backpack? Robot 2026-11-22: falls after 3.8, 10.6 and 4.1 s, pitch swinging at
# about 1 Hz and growing, leg current spikes to 1.5-2.9 A. Sim so far: walk61/stand61 drift back 0.40 m, no fall.
# Mac mini plain mirror, detached:
#   nohup zsh ~/code/robotics/microduck-sim/extensions/battery-walk-20261122/repro_fall.sh > /dev/null 2>&1 < /dev/null &
# Each cell: brain_sim_check, current model, policy from its first tick (--stand-s 0), 15 s at zero command.
# Output repro_fall/<cell>.out and repro_fall/summary.txt; heartbeat repro_fall/heartbeat.txt. At most 4 at once.
MAC=$HOME/code/robotics/microduck-sim/guide/firmware/mac
PY=$HOME/.venvs/flight-sim/bin/python
O=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122/repro_fall
mkdir -p $O
HB=$O/heartbeat.txt
echo "$(date +%Y-%m-%dT%H:%M:%S) START pid $$" >> $HB
cd $MAC || { echo "FAILED no $MAC" >> $HB; exit 2; }
Z=(--zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5)
R=($Z --volt 7.9)
typeset -A C
C[base]=""
C[shift]="$Z"
C[shift_v79]="$R"
C[real_drop]="$R --drop 0.036"
C[real_drop_s1]="$R --drop 0.036 --seed 1"
C[real_drop_s2]="$R --drop 0.036 --seed 2"
C[real_sdelay2]="$R --sensor-delay 2"
C[real_adelay2]="$R --action-delay 2"
C[real_comback3]="$R --com-x -3"
C[real_comfwd3]="$R --com-x 3"
C[real_imu+4]="$R --imu-pitch 4"
C[real_imu-4]="$R --imu-pitch -4"
C[real_imuhz100]="$R --imu-hz 100"
C[real_mu04]="$R --floor-mu 0.4"
n=0
for k in ${(k)C}; do
  ( $PY brain_sim_check.py --model asbuilt --manifest current --vx 0 --walk-s 15 --stand-s 0 ${=C[$k]} > $O/$k.out 2>&1
    echo "$(date +%Y-%m-%dT%H:%M:%S) $k rc $?" >> $HB ) &
  n=$((n+1)); (( n % 4 == 0 )) && wait
done
wait
for k in ${(ko)C}; do
  tail -1 $O/$k.out | $PY -c 'import json,sys
k=sys.argv[1]
try:
    d=json.loads(sys.stdin.read())
    print(k, {x: d.get(x) for x in ["fell_at","fall_dir","max_tilt","action_jumps","max_action","dist_x","yaw_deg"]})
except Exception as e:
    print(k, "no result", e)' $k
done > $O/summary.txt
echo "$(date +%Y-%m-%dT%H:%M:%S) DONE" >> $HB
