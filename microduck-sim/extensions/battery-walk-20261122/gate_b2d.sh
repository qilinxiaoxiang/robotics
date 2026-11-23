#!/bin/zsh
# Stage Y1 of ./TRAIN-CONTRACT.json: the deploy gate for b2d_250 on the current robot (3000 mAh battery backpack, no
# payload), ON the Mac mini in the plain mirror ~/code/robotics, detached:
#   nohup zsh ~/code/robotics/microduck-sim/extensions/battery-walk-20261122/gate_b2d.sh > /dev/null 2>&1 < /dev/null &
# Runs deploy_policy.py check (contract + sim_suite on --variant current, walk61 run by the same code as reference)
# with b2d_250 in the walk61 and stand61 slots. Check only: nothing is copied to the robot.
# Heartbeat gate_b2d_heartbeat.txt: START, then DONE PASSED, DONE REJECTED (the gate said no) or FAILED.
BW=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122
RL=$HOME/code/robotics/microduck-sim/microduck_rl
PY=$HOME/.venvs/flight-sim/bin/python
ONNX=$HOME/code/robotics/microduck-sim/extensions/flight-20261110/train/ckpt/b2d_250/walk61.onnx
HBF=$BW/gate_b2d_heartbeat.txt
LOGF=$BW/gate_b2d.log
cd $RL || { echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED: no $RL" >> $HBF; exit 2; }
echo "$(date +%Y-%m-%dT%H:%M:%S) START pid $$" >> $HBF
$PY cmu/deploy/deploy_policy.py check $ONNX --name bw-b2d250 --slots walk61,stand61 > $LOGF 2>&1
RC=$?
if [ $RC -eq 0 ]; then
  echo "$(date +%Y-%m-%dT%H:%M:%S) DONE PASSED: $(grep 'gate passed' $LOGF | tail -1 | cut -c1-300)" >> $HBF
elif grep -q -i "gate failed\|rejected\|worse than" $LOGF; then
  echo "$(date +%Y-%m-%dT%H:%M:%S) DONE REJECTED rc $RC: $(tail -3 $LOGF | tr '\n' ' ' | cut -c1-400)" >> $HBF
else
  echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED rc $RC: $(tail -3 $LOGF | tr '\n' ' ' | cut -c1-400)" >> $HBF
fi
