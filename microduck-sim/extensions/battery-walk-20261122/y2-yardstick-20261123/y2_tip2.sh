#!/bin/zsh
# Stage Y2 item (a): tip replay (sim_tip.py, lines 2,5,6,7) for the crowned sole at BAM friction scale 3 and 5, ON the Mac mini.
E=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122
O=$E/y2-yardstick-20261123
TIP=$E/com-tip-test-20261123
LOCK=~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110/train/mini_lock.sh
PY=~/.venvs/flight-sim/bin/python
cd $TIP/sim-foot-contact || exit 1
for bs in 3.0 5.0; do
  zsh $LOCK run $PY $O/y2_patch_run.py 1 $bs sim_tip.py $O/tip_windows3_rows_used.json $TIP/results.jsonl $O/tip_crown_b$bs.json --lines 2,5,6,7 --manifest $O/manifests/m918_crown.json > $O/tip_crown_b$bs.log 2>&1
  echo "$(date +%FT%T) tip crown b $bs exit $?" >> $O/heartbeat.txt
done
$PY summarize.py $O/tip_crown_b3.0.json $O/tip_crown_b5.0.json > $O/tip_crown_b_summary.txt 2>&1
echo "$(date +%FT%T) TIP2 DONE" >> $O/heartbeat.txt
