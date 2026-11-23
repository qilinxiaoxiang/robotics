#!/bin/zsh
# Replay each C2 robot walk attempt in the fitted sim cell (repro_cand_fit.sh flags: current model, zero shift, drops
# 0.036, floor mu 0.4, IMU pitch -2 / roll -1, BAM friction x1.25, gyro noise 0.35 x leg rms speed) with the robot's
# start: 6 s open-loop stand mode, then walk mode with the robot's control-file commands from its walk-mode entry
# (--cmd-replay, CMD_ALPHA smoothing), the robot's yaw trim at that moment (--yaw-trim-file) and its supply median.
# COM +3 mm forward as in start-sequence-20261122 rdirect_o: with the robot offsets and COM 0 the sim's open-loop
# stand mode falls backward at 0.96 s (the robot stands 5-15 s in it), with +3 it holds at pitch -1.0 (robot -0.5..-1.1).
# Pre-clamp attempts (21:05-21:17) import mac-gapc2-pre (walk_brain before 1cb4dfeb, walking turn clamp 2.0), the rest
# mac-gapc2 (committed walk_brain with the clamp 1.0). At most 4 sims at once.
# Usage (Mac mini, detached): nohup zsh gap_run.sh VARIANT JOBFILE "EXTRA brain_sim_check ARGS" < /dev/null > /dev/null 2>&1 &
# Output sim/VARIANT/<id>_s<seed>.{jsonl,out}, heartbeat.txt (START, per-job, DONE).
G=${0:A:h}
VAR=$1; JOBS=$G/$2; EXTRA=$3
FW=$HOME/code/robotics/microduck-sim/guide/firmware
RL=$HOME/code/robotics/microduck-sim/microduck_rl/cmu/deploy/runs
PY=$HOME/.venvs/microduck-dyn/bin/python
O=$G/sim/$VAR
mkdir -p $O; HB=$O/heartbeat.txt
st() { echo "$(date +%Y-%m-%dT%H:%M:%S) $*" >> $HB; }
zmodload zsh/parameter
st "START $(wc -l < $JOBS) jobs extra=$EXTRA"
cd $FW/mac-gapc2 || { st "FAILED no $FW/mac-gapc2"; exit 2; }
while read -r id pset clamp volt trim rs seed; do
  [[ -z $id ]] && continue
  MACD=$FW/mac-gapc2; [[ $clamp == pre ]] && MACD=$FW/mac-gapc2-pre
  TF=$O/${id}_s$seed.trim.json
  echo "{\"yaw_trim\": $trim}" > $TF
  CS=$(( rs + 0.5 ))
  while (( ${#jobstates} >= 4 )); do sleep 0.3; done
  $PY $G/gap_sim.py --mac $MACD --gyro-noise-dq 0.35 --cmd-s $CS --tail 2 --volt $volt --model asbuilt --manifest current \
    --zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5 \
    --drop 0.036 --floor-mu 0.4 --imu-pitch -2 --imu-roll -1 --bam-friction-scale 1.25 --com-x 3 \
    --models $RL/bw-c2-$pset/models --stand-s 6 --walk-at 6 --cmd-replay $G/replays/$id.json --yaw-trim-file $TF \
    --seed $seed --tick-log $O/${id}_s$seed.jsonl --tick-diag ${=EXTRA} < /dev/null > $O/${id}_s$seed.out 2>&1 &
done < $JOBS
wait
st DONE
