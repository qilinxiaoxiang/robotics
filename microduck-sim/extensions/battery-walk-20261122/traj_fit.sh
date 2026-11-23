#!/bin/zsh
# Trajectory fit sweep: one knob at a time from the base cell (current model, zero shift, 7.9 V, drop 0.036, floor mu 0.4,
# brain IMU pitch trim 4 as on app1122-184800). Each cell: balance stand (vx 0, 15 s) and walking (vx 0.25, 25 s from 1 s),
# seeds 0-2. Usage: traj_fit.sh CELL...   Output traj_fit/<cell>_{stand,walk}_s<seed>.jsonl. Mac mini, at most 4 at once.
MAC=$HOME/code/robotics/microduck-sim/guide/firmware/mac
PY=$HOME/.venvs/flight-sim/bin/python
O=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122/traj_fit
mkdir -p $O; HB=$O/heartbeat.txt
echo "$(date +%Y-%m-%dT%H:%M:%S) START $*" >> $HB
cd $MAC || exit 2
R=(--model asbuilt --manifest current --zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5 --volt 7.9 --drop 0.036 --stand-s 0)
n=0
for c in $@; do
  K=(--floor-mu 0.4)
  case $c in
    base) ;;
    mu06) K=(--floor-mu 0.6);;
    mu08) K=(--floor-mu 0.8);;
    mu10) K=(--floor-mu 1.0);;
    ipp2) K+=(--imu-pitch 2);;
    ipp4) K+=(--imu-pitch 4);;
    ipm2) K+=(--imu-pitch -2);;
    ipm4) K+=(--imu-pitch -4);;
    irp2) K+=(--imu-roll 2);;
    lplay2) K+=(--joint-play 2 --joint-play-only '^left_(ankle|knee|hip_pitch)');;
    lplay4) K+=(--joint-play 4 --joint-play-only '^left_(ankle|knee|hip_pitch)');;
    lplay6) K+=(--joint-play 6 --joint-play-only '^left_(ankle|knee|hip_pitch)');;
    aplay4) K+=(--joint-play 4);;
    kp150) K+=(--kp-rl 150);;
    fric12) K+=(--bam-friction-scale 1.2);;
    *) echo "unknown cell $c" >> $HB; continue;;
  esac
  for kind in stand walk; do
    if [[ $kind == stand ]]; then X=(--vx 0 --walk-s 15); else X=(--vx 0.25 --walk-s 25 --walk-at 1); fi
    for s in 0 1 2; do
      $PY brain_sim_check.py $R $K $X --seed $s --tick-log $O/${c}_${kind}_s$s.jsonl > $O/${c}_${kind}_s$s.out 2>&1 &
      n=$((n+1)); (( n % 4 == 0 )) && wait
    done
  done
  echo "$(date +%Y-%m-%dT%H:%M:%S) cell $c done" >> $HB
done
wait
echo "$(date +%Y-%m-%dT%H:%M:%S) DONE $*" >> $HB
