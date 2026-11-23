#!/bin/zsh
# S1 screen rerun at the battery-backpack supply (2026-11-23). One run at a time; before each run wait while any other
# flight-sim/.venv python runs on this host (2 min steps, 40 min cap). Seed 0 only (nominal cell is deterministic).
# Usage: zsh run_v8.sh VOLT [VOLT_HI VOLT_LO]   (hi/lo: extra straight-walk rows at the supply p95/p5)
S=~/code/robotics/microduck-sim/extensions/battery-walk-20261122/s1-sim-screen-20261123
PY=~/.venvs/flight-sim/bin/python
V=$1; VH=$2; VL=$3
cd ~/code/robotics/microduck-sim/microduck_rl || exit 1
mkdir -p $S/v8_out $S/v8_ticks
for k in walk turnL turnR zero walkhi walklo; do mkdir -p $S/v8_out/$k $S/v8_ticks/$k; done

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
  run walk $P $V --walk-s 15 --vx 0.25
  run turnL $P $V --walk-s 6 --vx 0 --vtheta 0.5
  run turnR $P $V --walk-s 6 --vx 0 --vtheta -0.5
done
for P in bw-s1-cur-s1 bw-s1-cur-s2; do
  run zero $P $V --walk-s 15 --vx 0 --vtheta-seq 0 0.002 --vtheta-seq 0.04 0
done
if [ -n "$VH" ]; then
  for P in bw-s1-cur-s1 bw-s1-cur-s2 bw-s1-ref-walk61; do
    run walkhi $P $VH --walk-s 15 --vx 0.25
    run walklo $P $VL --walk-s 15 --vx 0.25
  done
fi
cd $S
$PY metrics.py v8_out/walk v8_ticks/walk 6 15 walk_v8 > v8_out/rows.jsonl
$PY metrics.py v8_out/turnL v8_ticks/turnL 6 6 turn_left_v8 >> v8_out/rows.jsonl
$PY metrics.py v8_out/turnR v8_ticks/turnR 6 6 turn_right_v8 >> v8_out/rows.jsonl
$PY metrics.py v8_out/zero v8_ticks/zero 6 15 zero_v8 >> v8_out/rows.jsonl
if [ -n "$VH" ]; then
  $PY metrics.py v8_out/walkhi v8_ticks/walkhi 6 15 walk_v8_supply_p95 >> v8_out/rows.jsonl
  $PY metrics.py v8_out/walklo v8_ticks/walklo 6 15 walk_v8_supply_p5 >> v8_out/rows.jsonl
fi
echo ALLDONE
