#!/bin/zsh
# Stage Y2 tip replay ON the Mac mini (one sim at a time via mini_lock.sh): com-tip-test-20261123/sim-foot-contact/sim_tip.py
# (unchanged, run from the mirror) on results.jsonl lines 5 and 19 (rear tips) and 6 (forward), for the current body
# (mesh sole) and the sole1 foot-contact manifest. Outputs tip_<name>.json here; summarize.py of that folder prints brackets.
#   nohup zsh y2_tip.sh > /dev/null 2>&1 < /dev/null &
E=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122
O=$E/y2-yardstick-20261123
TIP=$E/com-tip-test-20261123
LOCK=~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110/train/mini_lock.sh
PY=~/.venvs/flight-sim/bin/python
MM=~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl/cmu/model/manifests
cd $TIP/sim-foot-contact || exit 1
zsh $LOCK run $PY sim_tip.py $O/tip_windows3_rows_used.json $TIP/results.jsonl $O/tip_mesh.json --lines 5,19,6 > $O/tip_mesh.log 2>&1
echo "$(date +%FT%T) tip mesh exit $?" >> $O/heartbeat.txt
zsh $LOCK run $PY sim_tip.py $O/tip_windows3_rows_used.json $TIP/results.jsonl $O/tip_sole1.json --lines 5,19,6 --manifest $MM/battery-v2m5-w918-sole1-20261123.json > $O/tip_sole1.log 2>&1
echo "$(date +%FT%T) tip sole1 exit $?" >> $O/heartbeat.txt
$PY summarize.py $O/tip_mesh.json $O/tip_sole1.json > $O/tip_summary.txt 2>&1
echo "$(date +%FT%T) TIP DONE" >> $O/heartbeat.txt
