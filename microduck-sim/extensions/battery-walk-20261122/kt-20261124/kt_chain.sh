#!/bin/zsh
# Runs ON the Mac mini, detached (nohup zsh kt_chain.sh > log 2>&1 < /dev/null &). Stage KT of
# battery-walk-20261122/TRAIN-CONTRACT.json, run bw-kt-1: frozen groundpick61 / sitstand61 with a fixed pitch trim on
# their inputs 0:6, whole brain cycle, 918 g body, robot conditions, 32 episodes per cell, seed 1; then the best trim
# per skill and trim 0 again on seed 2; then the combine. No training. One cell at a time under the sim lock
# (mini_bw.sh run); a lock refusal for load (exit 4) waits 2 min and asks again, up to LOCK_WAIT_MAX tries.
# Order: 0 smoke (bend trim 6, 8 episodes, bw-kt-smoke; gate: classes filled, stand-phase falls <= 1)
#        1 KY repeat (bend, stand61 entry, KY cycle, trim 0; gate: backward skill falls >= 19 of 32)
#        2-3 controls (bend, sit: stand61 entry, brain cycle, trim 0)
#        4-21 sweep (bend then sit, rcn030_w918 entry, trims -4 0 2 4 6 8 10 14 18; gate after cell 4: stand-phase
#             falls <= 1 of 32)
#        22-25 seed 2 (per skill the trim with the most completed cycles, ties to the smaller |trim|, and trim 0)
#        then the combine into kt-20261124/kt_sweep.json and kt_sweep.txt.
# Heartbeat: kt-20261124/out/bw-kt-1/heartbeat.json after every cell (state RUNNING, WAITING_LOCK, DONE or FAILED).
EM=/Users/shawnxiang/code/skill-train-mirror/extensions/battery-walk-20261122
KT=$EM/kt-20261124
R=/Users/shawnxiang/code/skill-train-mirror/microduck_rl
PY=/Users/shawnxiang/code/flight-train-mirror/robotics/microduck-sim/microduck_rl/.venv/bin/python
Y=cmu/finetune/kaggle/skill_yardstick.py
RCN=$KT/models/rcn030_w918.onnx
S61=$R/cmu/whole/runtime-overlay/models/stand61.onnx
O=$KT/out/bw-kt-1
HB=$O/heartbeat.json
GATE=$KT/kt_gate.py
LOCK_WAIT_MAX=90
TOTAL=27
cd $R || exit 3
export PYTHONPATH=src
mkdir -p $O/cells $O/logs $O/smoke
START=$(date +%Y-%m-%dT%H:%M:%S%z)
IDX=0
LAST=-

hb() { $PY $GATE heartbeat $HB $IDX $TOTAL "$1" $START "$2" "$3" "$4" }

# run_cell <name> <run-name> <out json> <args...>: the cell under the lock, retried while the lock refuses for load
run_cell() {
  local name=$1 run=$2 out=$3
  shift 3
  local tries=0 rc=4
  while [ $rc -eq 4 ] && [ $tries -lt $LOCK_WAIT_MAX ]; do
    tries=$((tries + 1))
    hb $name $LAST RUNNING "cell $IDX try $tries"
    zsh $EM/mini_bw.sh run timeout 1800 $PY $Y --run-name $run "$@" --out $out >> $O/logs/$name.log 2>&1
    rc=$?
    if [ $rc -eq 4 ]; then
      hb $name 4 WAITING_LOCK "lock refused for load (try $tries of $LOCK_WAIT_MAX), next look in 2 min"
      sleep 120
    fi
  done
  LAST=$rc
  echo "$(date +%FT%T) cell $IDX $name exit $rc (tries $tries)"
  hb $name $rc RUNNING "cell $IDX done"
  return $rc
}

stop() {
  hb "$1" $LAST FAILED "$2"
  echo "$(date +%FT%T) FAILED: $2"
  exit 1
}

echo "$(date +%FT%T) START pid $$"
hb start - RUNNING "chain started"

# 0 smoke
IDX=0
run_cell smoke_bend_t6_rcn030 bw-kt-smoke $O/smoke/bend_t6_rcn030_s1.json --cell bend --cycle brain --episodes 8 \
  --seed 1 --trim-deg 6 --stander $RCN
$PY $GATE smoke $O/smoke/bend_t6_rcn030_s1.json >> $O/logs/gates.txt 2>&1 || stop smoke "smoke gate: $(tail -1 $O/logs/gates.txt)"

# 1 KY repeat
IDX=1
run_cell ky_bend_t0_stand61 bw-kt-1 $O/cells/bend_t0_stand61_ky_s1.json --cell bend --cycle ky --episodes 32 --seed 1 \
  --stander $S61
$PY $GATE ky $O/cells/bend_t0_stand61_ky_s1.json >> $O/logs/gates.txt 2>&1 || stop ky "ky gate: $(tail -1 $O/logs/gates.txt)"

# 2-3 controls
IDX=2
run_cell ctrl_bend_t0_stand61 bw-kt-1 $O/cells/bend_t0_stand61_s1.json --cell bend --cycle brain --episodes 32 \
  --seed 1 --stander $S61
IDX=3
run_cell ctrl_sit_t0_stand61 bw-kt-1 $O/cells/sit_t0_stand61_s1.json --cell sit --cycle brain --episodes 32 \
  --seed 1 --stander $S61

# 4-21 sweep
IDX=3
for sk in bend sit; do
  for t in -4 0 2 4 6 8 10 14 18; do
    IDX=$((IDX + 1))
    run_cell ${sk}_t${t}_rcn030 bw-kt-1 $O/cells/${sk}_t${t}_rcn030_s1.json --cell $sk --cycle brain --episodes 32 \
      --seed 1 --trim-deg $t --stander $RCN
    if [ $IDX -eq 4 ]; then
      $PY $GATE entry $O/cells/${sk}_t${t}_rcn030_s1.json >> $O/logs/gates.txt 2>&1 || \
        stop entry "entry gate: $(tail -1 $O/logs/gates.txt)"
    fi
  done
done

# 22-25 seed 2
for sk in bend sit; do
  best=$($PY $Y --run-name bw-kt-1 --pick-best $O/cells --cell $sk --seed 1 2>/dev/null | tail -1)
  echo "$(date +%FT%T) $sk best trim on seed 1: $best" | tee -a $O/logs/gates.txt
  [ "$best" = none ] && continue
  for t in $best 0; do
    IDX=$((IDX + 1))
    [ -f $O/cells/${sk}_t${t}_rcn030_s2.json ] && continue
    run_cell ${sk}_t${t}_rcn030_s2 bw-kt-1 $O/cells/${sk}_t${t}_rcn030_s2.json --cell $sk --cycle brain \
      --episodes 32 --seed 2 --trim-deg $t --stander $RCN
  done
done

# combine
IDX=26
$PY $Y --run-name bw-kt-1 --combine-kt $O/cells --out-json $KT/kt_sweep.json --out-txt $KT/kt_sweep.txt \
  > $O/logs/combine.log 2>&1
LAST=$?
echo "$(date +%FT%T) combine exit $LAST"
if [ $LAST -eq 0 ]; then
  hb combine $LAST DONE "chain finished"
else
  hb combine $LAST FAILED "combine failed"
fi
echo "$(date +%FT%T) DONE"
