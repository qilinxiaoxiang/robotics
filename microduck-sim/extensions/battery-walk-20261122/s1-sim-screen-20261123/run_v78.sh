#!/bin/zsh
# Fresh-pack end (7.8 V) turn and zero cases, after run_v8.sh (which ran a-d at 7.2 V and walk at 7.8 / 6.8 V).
# Same one-at-a-time wait as run_v8.sh. Seed 0 only.
S=~/code/robotics/microduck-sim/extensions/battery-walk-20261122/s1-sim-screen-20261123
PY=~/.venvs/flight-sim/bin/python
V=7.8
cd ~/code/robotics/microduck-sim/microduck_rl || exit 1
for k in turnLhi turnRhi zerohi; do mkdir -p $S/v8_out/$k $S/v8_ticks/$k; done

waitfree() {
  local n=0
  while pgrep -f "venvs/flight-sim/bin/python|\.venv/bin/python" > /dev/null; do
    n=$((n + 1))
    if [ $n -gt 20 ]; then echo "BUSY 40 min, giving up"; exit 3; fi
    echo "$(date +%T) busy, waiting 120 s"; sleep 120
  done
}

run() {  # run KIND POLICY VOLT ARGS...
  local kind=$1 P=$2 volt=$3; shift 3
  waitfree
  local cmd=($PY cmu/mac/brain_sim_check.py --model asbuilt --manifest current --models $S/models/$P --stand-s 6 --walk-at 6
             --after-walk 0 --volt $volt --seed 0 --tick-log $S/v8_ticks/$kind/${P}_${kind}_s0.jsonl "$@")
  echo "$(date +%T) START $kind $P volt $volt"
  echo "[mac-mini] cd ~/code/robotics/microduck-sim/microduck_rl && ${cmd[*]}" >> $S/v8_out/commands_v8.txt
  "${cmd[@]}" > $S/v8_out/$kind/${P}_${kind}_s0.out 2> $S/v8_out/$kind/${P}_${kind}_s0.err
  echo "$(date +%T) END $kind $P exit $?"
}

for P in bw-s1-cur-s1 bw-s1-cur-s2 bw-s1-ref-walk61; do
  run turnLhi $P $V --walk-s 6 --vx 0 --vtheta 0.5
  run turnRhi $P $V --walk-s 6 --vx 0 --vtheta -0.5
done
for P in bw-s1-cur-s1 bw-s1-cur-s2; do
  run zerohi $P $V --walk-s 15 --vx 0 --vtheta-seq 0 0.002 --vtheta-seq 0.04 0
done
cd $S
for pair in "walk 15 walk_v72" "turnL 6 turn_left_v72" "turnR 6 turn_right_v72" "zero 15 zero_v72" \
            "walkhi 15 walk_v78" "turnLhi 6 turn_left_v78" "turnRhi 6 turn_right_v78" "zerohi 15 zero_v78" \
            "walklo 15 walk_v68"; do
  set -- ${=pair}
  $PY metrics.py v8_out/$1 v8_ticks/$1 6 $2 $3
done > v8_out/rows.jsonl
echo ALLDONE
