#!/bin/zsh
# Stage B2R of ../TRAIN-CONTRACT.json, step 0: deploy_policy.py's payload gate for b2d_250, ON the Mac mini, detached.
#   cd ~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110
#   nohup zsh train/b2r_gate.sh > /dev/null 2>&1 < /dev/null &
# Waits for the mirror's simulation lock (train/mini_lock.sh run), then runs
#   deploy_policy.py check ckpt/b2d_250/walk61.onnx --name b2d-250-pack --payload-manifest manifests/flightpack-nominal.json --slots walk61,stand61
# in the mirror's microduck_rl: sim_suite on the current robot carrying the full pack, the deployed set first (reference),
# then the candidate in both slots. No file leaves the Mac mini and nothing touches the robot.
# Heartbeat train/logs/b2r_gate_heartbeat.txt: START, then DONE PASSED, DONE REJECTED (the gate said no) or FAILED (it did
# not run to a verdict). Log train/logs/b2r_gate.log; rows under microduck_rl/cmu/deploy/runs/b2d-250-pack/.
# Optional arguments: $1 manifest file name under train/manifests (default flightpack-nominal.json), $2 run name (default
# b2d-250-pack). With arguments the heartbeat is train/logs/b2r_gate_<run>_heartbeat.txt and the log b2r_gate_<run>.log;
# with none, the paths above are unchanged. $3 (optional): a planned robot variant (sim_suite.py PLANNED, for example
# battery-v2m5-20261121), passed as --variant; the manifest must be built on it. Check only: nothing is deployed.
FL=$HOME/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110
RL=$HOME/code/flight-train-mirror/robotics/microduck-sim/microduck_rl
PY=$HOME/.venvs/flight-sim/bin/python
MAN=${1:-flightpack-nominal.json}
RUN=${2:-b2d-250-pack}
VAR=${3:-}
VARFLAGS=()
if [ -n "$VAR" ]; then VARFLAGS=(--variant $VAR); fi
if [ $# -eq 0 ]; then
  HBF=$FL/train/logs/b2r_gate_heartbeat.txt
  LOGF=$FL/train/logs/b2r_gate.log
  START_NOTE=""
else
  HBF=$FL/train/logs/b2r_gate_${RUN}_heartbeat.txt
  LOGF=$FL/train/logs/b2r_gate_${RUN}.log
  START_NOTE=" manifest $MAN run $RUN${VAR:+ planned variant $VAR}"
fi
mkdir -p $FL/train/logs
cd $RL || { echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED: no $RL" >> $HBF; exit 2; }
echo "$(date +%Y-%m-%dT%H:%M:%S) START pid $$${START_NOTE} (waits for the mirror's lock, then two suites)" >> $HBF
echo "$(date +%Y-%m-%dT%H:%M:%S) b2r_gate.sh pid $$" >> $LOGF
zsh $FL/train/mini_lock.sh run $PY cmu/deploy/deploy_policy.py check $FL/train/ckpt/b2d_250/walk61.onnx \
  --name $RUN $VARFLAGS --payload-manifest $FL/train/manifests/$MAN --slots walk61,stand61 >> $LOGF 2>&1
RC=$?
if [ $RC -eq 0 ]; then
  echo "$(date +%Y-%m-%dT%H:%M:%S) DONE PASSED: $(grep 'gate passed' $LOGF | tail -1 | cut -c1-300)" >> $HBF
elif grep -q "deploy_policy: the candidate is worse" $LOGF; then
  echo "$(date +%Y-%m-%dT%H:%M:%S) DONE REJECTED: $(grep -E '^    .*worse' $LOGF | tail -8 | tr '\n' '|' | cut -c1-900)" >> $HBF
else
  echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED exit $RC: $(tail -2 $LOGF | tr '\n' ' ' | cut -c1-400)" >> $HBF
fi
exit $RC
