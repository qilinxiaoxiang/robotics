#!/bin/zsh
# Stage Y2 (coordinator item a), ON the Mac mini: does the open-loop stand hold with the crowned sole once joint stiction
# is harder? stand_place_test.py (unchanged) through y2_patch_run.py for each manifest x stiction-hard x BAM friction scale,
# then the tip replay (sim_tip.py lines 2,5,6,7) for the crown at the stiction values. One sim at a time (mini_lock.sh).
#   nohup zsh y2_stand.sh > /dev/null 2>&1 < /dev/null &
E=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122
O=$E/y2-yardstick-20261123
TIP=$E/com-tip-test-20261123
LOCK=~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110/train/mini_lock.sh
PY=~/.venvs/flight-sim/bin/python
mkdir -p $O/stand
cd $TIP/sim-foot-contact || exit 1
for man in m918_crown m918_box m650_crown; do
  for st in 1 3 10 30 100; do
    for bs in 1.0 1.25; do
      zsh $LOCK run $PY $O/y2_patch_run.py $st $bs stand_place_test.py $O/manifests/$man.json > $O/stand/${man}_st${st}_b${bs}.txt 2>&1
      echo "$(date +%FT%T) stand $man st $st b $bs exit $?" >> $O/heartbeat.txt
    done
  done
done
echo "$(date +%FT%T) STAND DONE" >> $O/heartbeat.txt
for st in 1 10 100; do
  zsh $LOCK run $PY $O/y2_patch_run.py $st 1.0 sim_tip.py $O/tip_windows3_rows_used.json $TIP/results.jsonl $O/tip_crown_st$st.json --lines 2,5,6,7 --manifest $O/manifests/m918_crown.json > $O/tip_crown_st$st.log 2>&1
  echo "$(date +%FT%T) tip crown st $st exit $?" >> $O/heartbeat.txt
done
$PY summarize.py $O/tip_crown_st1.json $O/tip_crown_st10.json $O/tip_crown_st100.json > $O/tip_crown_summary.txt 2>&1
echo "$(date +%FT%T) STAND+TIP DONE" >> $O/heartbeat.txt
