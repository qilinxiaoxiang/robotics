#!/bin/zsh
# Runs ON the Mac mini, detached: cd ~/code/walkstep-mirror/y4 && nohup zsh y4_chain.sh > out/bw-y4-1.chain.log 2>&1 < /dev/null &
# Stage Y4 of battery-walk-20261122/TRAIN-CONTRACT.json, run bw-y4-1: every walk-mode stretch of the evening logs of
# 2026-11-24 (out/stretches.json, from y4_prep.py) replayed through brain_sim_check.py (via the suite's noisy_check.py)
# with rcn030_w918 in walk61 and stand61, 918 g body, real-condition flags, 16 seeds per cell, one cell at a time under
# the sim lock (mini_bw.sh run). A lock refusal for load (exit 4) waits 2 min and asks again, up to LOCK_WAIT_MAX tries.
# A failed cell is recorded in the heartbeat and the chain goes on. Then y4_combine.py writes y4_replay.json/.txt.
# No training. Heartbeat: out/bw-y4-1/heartbeat.json after every cell (RUNNING, WAITING_LOCK, DONE or FAILED).
Y=/Users/shawnxiang/code/walkstep-mirror/y4
WT=/Users/shawnxiang/code/walkstep-mirror/microduck_rl-walkstep
BSC=$WT/cmu/mac/brain_sim_check.py
PY=/Users/shawnxiang/.venvs/flight-sim/bin/python
RUN=bw-y4-1
O=$Y/out/$RUN
HB=$O/heartbeat.json
ST=$Y/out/stretches.json
LOCK_WAIT_MAX=60
# shortest first so the first numbers come early; the 17:18:56 stretches, then 17:13:37, then the 17:01:11 burst log
CELLS=(1718_s2 1718_s4 1718_s3 1718_s1 1713_s1 1701_s1)
TOTAL=${#CELLS}
cd $Y || exit 3
mkdir -p $O/logs
START=$(date +%Y-%m-%dT%H:%M:%S%z)
IDX=0
LAST=-

hb() { $PY $Y/y4_hb.py $HB $IDX $TOTAL "$1" $START "$2" "$3" "$4" "$5" }

echo "$(date +%FT%T) START pid $$"
hb start - RUNNING "chain started"
for c in $CELLS; do
  IDX=$((IDX + 1))
  tries=0
  rc=4
  while [ $rc -eq 4 ] && [ $tries -lt $LOCK_WAIT_MAX ]; do
    tries=$((tries + 1))
    hb $c $LAST RUNNING "cell $IDX of $TOTAL try $tries"
    zsh $Y/mini_bw.sh run $PY $Y/y4_cell.py --bsc $BSC --run-name $RUN --cell $c --stretches $ST \
      --models $Y/models-rcn030 --seeds 0-15 --workers 8 --out $Y/out/cells --python $PY >> $O/logs/$c.log 2>&1
    rc=$?
    if [ $rc -eq 4 ]; then
      hb $c 4 WAITING_LOCK "lock refused for load (try $tries of $LOCK_WAIT_MAX), next look in 2 min"
      sleep 120
    fi
  done
  LAST=$rc
  echo "$(date +%FT%T) cell $IDX $c exit $rc (tries $tries)"
  if [ $rc -ne 0 ]; then
    hb $c $rc RUNNING "cell $IDX done with exit $rc" "$c exit $rc"
  else
    hb $c $rc RUNNING "cell $IDX done"
  fi
done
IDX=$TOTAL
$PY $Y/y4_combine.py --cells $Y/out/cells/$RUN --stretches $ST --out-json $Y/y4_replay.json --out-txt $Y/y4_replay.txt \
  > $O/logs/combine.log 2>&1
LAST=$?
echo "$(date +%FT%T) combine exit $LAST"
if [ $LAST -eq 0 ]; then
  hb combine $LAST DONE "chain finished"
else
  hb combine $LAST FAILED "combine failed"
fi
echo "$(date +%FT%T) DONE"
