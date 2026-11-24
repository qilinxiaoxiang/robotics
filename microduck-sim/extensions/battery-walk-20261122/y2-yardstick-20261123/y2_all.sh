#!/bin/zsh
# Stage Y2 chain ON the Mac mini: run the cell files given as arguments in order (y2_run.sh), then the measures
# (y2_metrics.py -> results.json). Start detached:
#   nohup zsh y2_all.sh y2_cells_AB.txt y2_cells_C.txt > /dev/null 2>&1 < /dev/null &
O=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122/y2-yardstick-20261123
PY=~/.venvs/flight-sim/bin/python
cd $O || exit 1
for f in "$@"; do
  zsh $O/y2_run.sh $O/$f
  cells=($(grep -v '^#' $O/$f | cut -d'|' -f1))
  $PY $O/y2_metrics.py $O/results.json --replay-dir $O/replay $cells >> $O/metrics.log 2>&1
  echo "$(date +%FT%T) metrics $f exit $?" >> $O/heartbeat.txt
done
echo "$(date +%FT%T) ALL DONE" >> $O/heartbeat.txt
