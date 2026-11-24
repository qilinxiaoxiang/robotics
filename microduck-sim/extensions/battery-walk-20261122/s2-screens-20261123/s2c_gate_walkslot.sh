#!/bin/zsh
# Stage S2 screen C again, in the robot routine's configuration: the candidate in the walk slot only (deploy_policy.py's
# default --slots walk61), stand61 = the deployed stand policy. The first run (s2c_screens.sh) passed
# --slots walk61,stand61, which also puts the candidate in the stand slot; the robot routine does not do that.
# On the Mac mini, detached:  nohup zsh s2c_gate_walkslot.sh > run_walkslot.log 2>&1 < /dev/null &
# Check only, nothing installed. Heartbeat: heartbeat_walkslot.txt (START, one line per policy, DONE).
E=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122
M=~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl
O=$E/s2-screens-20261123
PY=~/.venvs/flight-sim/bin/python
HB=$O/heartbeat_walkslot.txt
mkdir -p $O/check_walkslot
cd $M || { echo "$(date +%FT%T) FAILED no $M" >> $HB; exit 2; }
echo "$(date +%FT%T) START pid $$" >> $HB
for r in bw-s2c-a1 bw-s2c-a2 bw-s2c-b1 bw-s2c-b2 bw-s2c-ref-s1s2; do
  $PY cmu/deploy/deploy_policy.py check $O/models/$r/walk61.onnx --name $r-walkslot > $O/check_walkslot/$r.log 2>&1
  echo "$(date +%FT%T) check $r exit $?" >> $HB
  cp cmu/deploy/runs/$r-walkslot/suite-current.out $O/check_walkslot/$r.suite.out 2>/dev/null
done
echo "$(date +%FT%T) DONE" >> $HB
