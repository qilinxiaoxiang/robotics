#!/bin/sh
# round 2 chain on the Mac mini; heartbeat r5_status.txt after each config
cd ~/code/flight-train-mirror/scratch-fixedstand || exit 1
for n in $(cat r5_runs.txt); do
  echo "$(date +%H:%M:%S) start $n" >> r5_status.txt
  ~/.venvs/flight-sim/bin/python standsim.py cfg_$n.json $n.json > $n.log 2>&1
  echo "$(date +%H:%M:%S) end $n exit $?" >> r5_status.txt
done
echo DONE >> r5_status.txt
