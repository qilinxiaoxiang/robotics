#!/bin/zsh
# Record-only sim readings for one S2 policy (bw-s2c-a1, a2, b1, b2; model_4999), Mac mini, no training.
#   nohup zsh run_extra.sh bw-s2c-b1 > log_bw-s2c-b1.txt 2>&1 < /dev/null &
# Every sim is cmu/mac/brain_sim_check.py (walk_brain's Brain with its heading hold), --model asbuilt --manifest current,
# the S2 screens' robot condition that brain_sim_check itself takes: 7.2 V, drop 0.036, BAM friction x1.25
# (the screens' gyro/velocity noise lives in noisy_check.py, not used here). Models: s2-screens-20261123/models/<run>
# (walk61 = model_4999, stand61 = runtime-overlay stand61; sha1 checked against the source onnx 2026-11-23).
# Cells, 12 seeds each:
#   back04 / back02 / fwd025: direct start as the screens (stand 6 s, command at 6 s), 10 s at vx -0.4 / -0.2 / +0.25
#   st_tn / st_tp / st_vx: paused start (stand mode 1 s, stand61 at zero command to 6 s), then 6 s at
#                          vtheta -0.5 / vtheta +0.5 / vx 0.25
# Heartbeat: hb_<run>.txt, START, one line per cell, DONE.
R=$1
case $R in bw-s2c-a1|bw-s2c-a2|bw-s2c-b1|bw-s2c-b2) ;; *) echo "bad run $R"; exit 2;; esac
E=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122
M=~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl
O=$E/s2-sim-extra-20261123
MD=$E/s2-screens-20261123/models/$R
PY=~/.venvs/flight-sim/bin/python
HB=$O/hb_$R.txt
NPAR=${NPAR:-6}
mkdir -p $O/out $O/ticks
cd $M || exit 3
COND=(--model asbuilt --manifest current --volt 7.2 --drop 0.036 --bam-friction-scale 1.25)
echo "$(date +%FT%T) START $R pid $$ walk61=$(shasum $MD/walk61.onnx | cut -c1-12)" >> $HB
for cell in back04 back02 fwd025 st_tn st_tp st_vx; do
  case $cell in
    back04) SCH=(--stand-s 6 --walk-at 6 --walk-s 10 --after-walk 0 --vx -0.4);;
    back02) SCH=(--stand-s 6 --walk-at 6 --walk-s 10 --after-walk 0 --vx -0.2);;
    fwd025) SCH=(--stand-s 6 --walk-at 6 --walk-s 10 --after-walk 0 --vx 0.25);;
    st_tn)  SCH=(--stand-s 1 --walk-at 6 --walk-s 6 --after-walk 0 --vx 0 --vtheta -0.5);;
    st_tp)  SCH=(--stand-s 1 --walk-at 6 --walk-s 6 --after-walk 0 --vx 0 --vtheta 0.5);;
    st_vx)  SCH=(--stand-s 1 --walk-at 6 --walk-s 6 --after-walk 0 --vx 0.25);;
  esac
  n=0
  for k in 0 1 2 3 4 5 6 7 8 9 10 11; do
    stem=${R}_${cell}_s$k
    TL=()
    if [ $cell = fwd025 ]; then TL=(--tick-log $O/ticks/$stem.jsonl); fi
    $PY cmu/mac/brain_sim_check.py $COND $SCH --models $MD --seed $k $TL > $O/out/$stem.out 2> $O/out/$stem.err &
    n=$((n + 1))
    if [ $((n % NPAR)) -eq 0 ]; then wait; fi
  done
  wait
  echo "$(date +%FT%T) cell $cell done" >> $HB
done
echo "$(date +%FT%T) DONE" >> $HB
