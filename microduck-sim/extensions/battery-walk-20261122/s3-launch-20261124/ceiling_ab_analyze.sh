#!/bin/zsh
# ON the Mac mini, no simulation: y2_metrics.py over the bw-s3-ceil-ab tick logs, one glob per policy, cell and limit,
# then ceiling_ab_summ.py.  zsh ceiling_ab_analyze.sh  -> <run dir>/metrics_ab.json, <run dir>/ceiling_ab.json
O=~/code/microduck-train-aws/bw-s3-ceil-ab/out/runs/bw-s3-ceil-ab
PY=~/.venvs/flight-sim/bin/python
Y2=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122/y2-yardstick-20261123/y2_metrics.py
cells=()
for t in frozen-b2 bw-s3-w0-1_5999 bw-s3-wh-2_5999; do
  for scr in A Bp Bn; do
    for l in I147 I175; do cells+=("$O/ticks/${t}_${scr}_s*_${l}.jsonl"); done
  done
done
$PY $Y2 $O/metrics_ab.json $cells > $O/metrics_ab.log 2>&1 || { echo "y2_metrics failed"; tail -5 $O/metrics_ab.log; exit 1; }
$PY ~/code/s3reads-20261124/ceiling_ab_summ.py $O > $O/ceiling_ab.json && echo "written $O/ceiling_ab.json"
