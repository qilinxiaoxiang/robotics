#!/bin/zsh
# Start-sequence discriminating test (sim only). Gate conditions of cmu/simcheck/sim_suite.py (robot-condition.json base
# flags + SENSOR_NOISE + BAM 1.25, --walk-s 10), with different starts:
#   gate         --stand-s 1 --walk-at 4 (the gate's start: 1 s stand mode, 3 s stand61 at zero command)
#   gate_off     gate start + robot offsets (zero shift, IMU pitch -2 / roll -1, as repro_cand_fit.sh)
#   direct_nooff stand mode 6 s (KP 400), then walk with the command from the first policy tick
#   direct       direct + robot offsets
#   paused       stand mode 6 s, stand61 at zero command 7 s, then the command, + robot offsets
# Usage (Mac mini, detached): nohup zsh run_startcheck.sh JOBFILE OUTDIR < /dev/null > /dev/null 2>&1 &
R=$HOME/code/robotics/microduck-sim/microduck_rl-startcheck
PY=$HOME/.venvs/flight-sim/bin/python
PROBE=${0:A:h}/start_probe.py
JOBS=$1; O=$2
mkdir -p $O; HB=$O/heartbeat.txt
st() { echo "$(date +%H:%M:%S) $*" >> $HB; }
cd $R || { st "FAILED no $R"; exit 2; }
BASE=(--model asbuilt --walk-s 10 --volt 7.6 --drop 0.036 --gyro-noise-dq 0.35 --vel-noise-dq 0.26 --gyro-noise 0.02
      --vel-noise 0.02 --bam-friction-scale 1.25)
OFF=(--zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5 --imu-pitch -2 --imu-roll -1)
zmodload zsh/parameter
st "START $(wc -l < $JOBS) jobs"
while read -r pol cond vx seed extra; do
  case $pol in
    c2) M=(--models cmu/deploy/runs/bw-c2-s1b/models --manifest current);;
    c1) M=(--models cmu/deploy/runs/bw-c1-s1b/models --manifest current);;
    w650) M=(--models cmu/whole/runtime-overlay/models --manifest cmu/model/manifests/battery-20261104.json
             --historical-model "start-sequence control: walk61 on the 650 mAh model");;
    *) st "FAILED unknown policy $pol"; exit 2;;
  esac
  case $cond in
    gate) S=();;
    gate_off) S=($OFF);;
    direct_nooff) S=(--stand-s 6 --walk-at 6);;
    direct) S=(--stand-s 6 --walk-at 6 $OFF);;
    paused) S=(--stand-s 6 --walk-at 13 $OFF);;
    *_o) S=($OFF);;  # free-form name ending _o: robot offsets + flags in the rest of the line
    *) S=();;  # free-form: flags in the rest of the line
  esac
  while (( ${#jobstates} >= 4 )); do sleep 0.3; done
  N=${pol}_${cond}_vx${vx}_s$seed
  $PY $PROBE cmu/simcheck/noisy_check.py $BASE $M $S ${=extra} --vx $vx --seed $seed > $O/$N.out 2> $O/$N.err &
done < $JOBS
wait
st DONE
