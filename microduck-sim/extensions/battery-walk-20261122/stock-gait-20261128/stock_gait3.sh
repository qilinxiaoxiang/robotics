#!/bin/zsh
# Stage Y6 attempt 3 (battery-walk-20261122/TRAIN-CONTRACT.json). Runs ON the Mac mini, detached, under the sim lock:
#   cd ~/code/stockgait-mirror-20261128/microduck-sim/extensions/battery-walk-20261122/stock-gait-20261128 && \
#   nohup zsh ../mini_bw.sh run zsh stock_gait3.sh > chain3.log 2>&1 < /dev/null &
# No training. Short start: open-loop stand 0.2 s (attempt 2: the brain's fixed stand pose tips Pollen's 737.2 g body
# forward at 0.76 s, before any policy tick), policy at zero command to 3 s, then vx 0.25 for 15 s; no noise.
# Cells: official body (--model stock) x {walk61, stock-s1, stock-s2, cur-s2, b2}; 918 g body x {walk61, stock-s1, b2}
# as the start check (their attempt-2 readings came from the 6 s stand). 2 seeds each.
G=${0:A:h}
RL=$G/../../../microduck_rl
PY=$HOME/.venvs/flight-sim/bin/python
rm -f $G/out3/rc.txt; mkdir -p $G/ticks3 $G/out3
hb() { echo "$(date +%FT%T) $1" > $G/heartbeat3.txt; echo "$(date +%FT%T) $1"; }
hb "RUNNING start"
cd $RL || { hb "FAILED no repo"; exit 3; }
REASON="stage Y6: Pollen's official body, the body the S1 control arm trained on"
run() {  # body policy seed
  local body=$1 pol=$2 k=$3 margs
  if [ $body = cur ]; then margs=(--model asbuilt --manifest current); else margs=(--model stock --historical-model "$REASON"); fi
  $PY cmu/mac/brain_sim_check.py $margs --models $G/models/$pol --stand-s 0.2 --walk-at 3 --walk-s 15 --after-walk 0 \
    --vx 0.25 --seed $k --tick-log $G/ticks3/${body}_${pol}_s$k.jsonl > $G/out3/${body}_${pol}_s$k.out 2> $G/out3/${body}_${pol}_s$k.err
  echo "$body $pol s$k rc $?" >> $G/out3/rc.txt
}
for k in 0 1; do
  for p in walk61 stock-s1 stock-s2 cur-s2 b2; do run stock $p $k & done
  for p in walk61 stock-s1 b2; do run cur $p $k & done
  wait
  hb "RUNNING seed $k done"
done
n=$(grep -c "rc 0" $G/out3/rc.txt)
if [ "$n" -eq 16 ]; then hb "DONE 16 of 16"; else hb "FAILED $n of 16 rc 0"; exit 1; fi
