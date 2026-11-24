#!/bin/zsh
# Stage Y2 item (a) follow-up, ON the Mac mini: --stiction-hard 1..100 did not change the crowned-sole stand on the 918 g
# body (stand/), so the servo stiction budget itself (BAM friction scale 2, 3, 5) is tried, crown and box, open-loop stand.
#   nohup zsh y2_stand2.sh > /dev/null 2>&1 < /dev/null &
E=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122
O=$E/y2-yardstick-20261123
LOCK=~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110/train/mini_lock.sh
PY=~/.venvs/flight-sim/bin/python
cd $E/com-tip-test-20261123/sim-foot-contact || exit 1
for man in m918_crown m918_box; do
  for bs in 2.0 3.0 5.0; do
    zsh $LOCK run $PY $O/y2_patch_run.py 1 $bs stand_place_test.py $O/manifests/$man.json > $O/stand/${man}_st1_b${bs}.txt 2>&1
    echo "$(date +%FT%T) stand2 $man b $bs exit $?" >> $O/heartbeat.txt
  done
done
echo "$(date +%FT%T) STAND2 DONE" >> $O/heartbeat.txt
