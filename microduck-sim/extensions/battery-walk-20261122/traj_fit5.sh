#!/bin/zsh
# Trajectory fit sweep, combined cells: a cell name is dot-separated knob tokens on top of the base cell (current model,
# zero shift, 7.9 V, drop 0.036, floor mu 0.4, brain IMU pitch trim 4), e.g. mu06.lplay4.ipm2. Each cell: balance stand
# (vx 0, 15 s) and walking (vx 0.25, 25 s from 1 s), seeds 0-2. Output traj_fit/<cell>_{stand,walk}_s<seed>.jsonl.
# Usage: [SEEDS="0 1 2 3 4"] traj_fit5.sh CELL...   Mac mini, at most 4 at once.
MAC=$HOME/code/robotics/microduck-sim/guide/firmware/mac
PY=$HOME/.venvs/flight-sim/bin/python
O=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122/traj_fit
mkdir -p $O; HB=$O/heartbeat.txt
echo "$(date +%Y-%m-%dT%H:%M:%S) START5 $*" >> $HB
cd $MAC || exit 2
R=(--model asbuilt --manifest current --zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5 --volt 7.9 --drop 0.036 --stand-s 0)
LP='^left_(ankle|knee|hip_pitch)'
n=0
for c in $@; do
  K=(--floor-mu 0.4); P=""; P2=""; J=()
  for tok in ${(s:.:)c}; do
    case $tok in
      base) ;;
      mu06) K+=(--floor-mu 0.6);;
      mu08) K+=(--floor-mu 0.8);;
      mu10) K+=(--floor-mu 1.0);;
      ipp2) K+=(--imu-pitch 2);;
      ipm1) K+=(--imu-pitch -1);;
      ipm2) K+=(--imu-pitch -2);;
      ipm3) K+=(--imu-pitch -3);;
      ipm4) K+=(--imu-pitch -4);;
      irp2) K+=(--imu-roll 2);;
      irm2) K+=(--imu-roll -2);;
      irm1) K+=(--imu-roll -1);;
      lplay2) P=2;;
      lplay4) P=4;;
      lplay6) P=6;;
      lplay8) P=8;;
      aplay2) K+=(--joint-play 2);;
      kp150) K+=(--kp-rl 150);;
      kp250) K+=(--kp-rl 250);;
      fric12) K+=(--bam-friction-scale 1.2);;
      soft) K+=(--sole-solref 0.04 1);;
      drop08) K+=(--drop 0.08);;
      comyp3) K+=(--com-y 3);;
      comyp6) K+=(--com-y 6);;
      comxm4) K+=(--com-x -4);;
      comxp4) K+=(--com-x 4);;
      hrplay2) P2=2;;
      hrplay4) P2=4;;
      fric125) K+=(--bam-friction-scale 1.25);;
      fric14) K+=(--bam-friction-scale 1.4);;
      gndq15) J=(--gyro-noise-dq 0.15);;
      gndq25) J=(--gyro-noise-dq 0.25);;
      gndq35) J=(--gyro-noise-dq 0.35);;
      gndq30) J=(--gyro-noise-dq 0.30);;
      *) echo "unknown token $tok in $c" >> $HB; continue 2;;
    esac
  done
  [[ -n $P ]] && K+=(--joint-play $P --joint-play-only $LP)
  [[ -n $P2 ]] && K+=(--joint-play $P2 --joint-play-only "_hip_roll\$")
  for kind in stand walk; do
    if [[ $kind == stand ]]; then X=(--vx 0 --walk-s 15); else X=(--vx 0.25 --walk-s 25 --walk-at 1); fi
    # gyro-noise cells run through the 2026-10-30 jitter study wrapper (motion-driven gyro noise; same schedule:
    # it sets walk_s = cmd_s + tail - 3 and zeroes the command after cmd_s)
    if (( ${#J} )); then
      if [[ $kind == stand ]]; then CMD=(jitter-20261018/jitter_sim.py $J --cmd-s 15 --tail 3); else CMD=(jitter-20261018/jitter_sim.py $J --cmd-s 25 --tail 3); fi
    else
      CMD=(brain_sim_check.py)
    fi
    for s in ${=SEEDS:-0 1 2}; do
      $PY $CMD $R $K $X --seed $s --tick-log $O/${c}_${kind}_s$s.jsonl > $O/${c}_${kind}_s$s.out 2>&1 &
      n=$((n+1)); (( n % 4 == 0 )) && wait
    done
  done
  echo "$(date +%Y-%m-%dT%H:%M:%S) cell $c done" >> $HB
done
wait
echo "$(date +%Y-%m-%dT%H:%M:%S) DONE5 $*" >> $HB
