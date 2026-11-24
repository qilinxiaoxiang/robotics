#!/bin/zsh
# Corrected turn-start screen for one S2 policy (bw-s2c-b1 or bw-s2c-b2; model_4999), Mac mini, no training.
#   nohup zsh run_extra2.sh bw-s2c-b1 > log_bw-s2c-b1.txt 2>&1 < /dev/null &
# Correction against s2-sim-extra-20261123/run_extra.sh: the model folder holds the run's model_4999 in BOTH slots
# (walk61.onnx and stand61.onnx), as on the robot; the earlier screen had Pollen's runtime-overlay stand61 in the stand
# slot. sha1 of both slots = model_4999 (b1 5dfc533e2bd4..., b2 46966383f587..., checked 2026-11-24).
# Same robot condition as the earlier screen: cmu/mac/brain_sim_check.py --model asbuilt --manifest current,
# 7.2 V, drop 0.036, BAM friction x1.25. Same paused start: stand mode 1 s, zero walk command to 6 s, then 6 s of command.
# Cells, 12 seeds each, every run with a --tick-log:
#   st_tn vtheta -0.5 / st_tp +0.5 / st_tn10 -1.0 / st_tp10 +1.0 / st_vx vx 0.25
# Heartbeat: hb_<run>.txt, START, one line per cell, DONE.
R=$1
case $R in bw-s2c-b1|bw-s2c-b2) ;; *) echo "bad run $R"; exit 2;; esac
E=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122
M=~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl
O=$E/s2-sim-extra2-20261124
MD=$O/models/$R
PY=~/.venvs/flight-sim/bin/python
HB=$O/hb_$R.txt
NPAR=${NPAR:-6}
mkdir -p $O/out $O/ticks
cd $M || exit 3
COND=(--model asbuilt --manifest current --volt 7.2 --drop 0.036 --bam-friction-scale 1.25)
echo "$(date +%FT%T) START $R pid $$ walk61=$(shasum $MD/walk61.onnx | cut -c1-12) stand61=$(shasum $MD/stand61.onnx | cut -c1-12)" >> $HB
for cell in st_tn st_tp st_tn10 st_tp10 st_vx; do
  case $cell in
    st_tn)   SCH=(--stand-s 1 --walk-at 6 --walk-s 6 --after-walk 0 --vx 0 --vtheta -0.5);;
    st_tp)   SCH=(--stand-s 1 --walk-at 6 --walk-s 6 --after-walk 0 --vx 0 --vtheta 0.5);;
    st_tn10) SCH=(--stand-s 1 --walk-at 6 --walk-s 6 --after-walk 0 --vx 0 --vtheta -1.0);;
    st_tp10) SCH=(--stand-s 1 --walk-at 6 --walk-s 6 --after-walk 0 --vx 0 --vtheta 1.0);;
    st_vx)   SCH=(--stand-s 1 --walk-at 6 --walk-s 6 --after-walk 0 --vx 0.25);;
  esac
  n=0
  for k in 0 1 2 3 4 5 6 7 8 9 10 11; do
    stem=${R}_${cell}_s$k
    $PY cmu/mac/brain_sim_check.py $COND $SCH --models $MD --seed $k --tick-log $O/ticks/$stem.jsonl > $O/out/$stem.out 2> $O/out/$stem.err &
    n=$((n + 1))
    if [ $((n % NPAR)) -eq 0 ]; then wait; fi
  done
  wait
  echo "$(date +%FT%T) cell $cell done" >> $HB
done
echo "$(date +%FT%T) DONE" >> $HB
