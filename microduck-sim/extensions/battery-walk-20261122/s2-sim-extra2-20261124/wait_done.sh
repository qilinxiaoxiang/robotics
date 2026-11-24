#!/bin/zsh
# Wait up to 9 minutes for DONE in both heartbeat files, then print them.
O=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122/s2-sim-extra2-20261124
i=0
while [ $i -lt 108 ]; do
  if grep -q DONE $O/hb_bw-s2c-b1.txt 2>/dev/null && grep -q DONE $O/hb_bw-s2c-b2.txt 2>/dev/null; then break; fi
  sleep 5
  i=$((i + 1))
done
cat $O/hb_bw-s2c-b1.txt $O/hb_bw-s2c-b2.txt
