#!/bin/zsh
# Near-ball move screen (battery-walk-20261122/TRAIN-CONTRACT.json yardstick stage). Runs ON the Mac mini, detached,
# under the sim lock:
#   cd ~/code/stockgait-mirror-20261128/microduck-sim/extensions/battery-walk-20261122/near-ball-20261128 && \
#   nohup zsh ../mini_bw.sh run zsh moves.sh > chain.log 2>&1 < /dev/null &
# No training. 918 g body (--model asbuilt --manifest current), the robot-like noise of s2-screens-20261123/s2c_screens.sh.
# Cells: policy {s3, walk61} x 19 moves (moves.tsv, from make_moves.py / moves.json) x seeds 0..9 = 380 runs,
# 8 in parallel. Tick logs with sim ground truth (--tick-diag), gzipped after each run. yaw_diag_check.py is
# cmu/simcheck/noisy_check.py unchanged plus the trunk's world yaw in each diag row (tick_diag logs no orientation).
# Heartbeat: heartbeat.txt (time, RUNNING/DONE/FAILED, runs finished of 380). Exit codes: out/rc.txt.
G=${0:A:h}
RL=$G/../../../microduck_rl
PY=$HOME/.venvs/flight-sim/bin/python
mkdir -p $G/ticks $G/out
: > $G/out/rc.txt
TOTAL=380
hb() { echo "$(date +%FT%T) $1" > $G/heartbeat.txt; echo "$(date +%FT%T) $1"; }
hb "RUNNING start 0 of $TOTAL"
cd $RL || { hb "FAILED no repo"; exit 3; }
[ -f $G/moves.tsv ] || { hb "FAILED no moves.tsv"; exit 3; }
run() {  # policy move walk_s after_walk seed
  local pol=$1 mv=$2 ws=$3 aw=$4 k=$5
  local stem=${pol}_${mv}_s$k
  $PY $G/yaw_diag_check.py --model asbuilt --manifest current --models $G/models/$pol --volt 7.2 \
    --stand-s 6 --walk-at 6 --walk-s $ws --after-walk $aw --vx 0 --vtheta 0 --cmd-replay $G/replays/$mv.json \
    --gyro-noise-dq 0.20 --gyro-noise 0.02 --drop 0.036 --bam-friction-scale 1.25 --vel-noise-dq 0.26 --vel-noise 0.02 \
    --seed $k --tick-log $G/ticks/$stem.jsonl --tick-diag > $G/out/$stem.out 2> $G/out/$stem.err
  local rc=$?
  gzip -f $G/ticks/$stem.jsonl
  echo "$pol $mv s$k rc $rc" >> $G/out/rc.txt
}
jobs_list=()
for k in 0 1 2 3 4 5 6 7 8 9; do
  for pol in s3 walk61; do
    while IFS=$'\t' read -r mv ws aw; do
      [ -n "$mv" ] && jobs_list+=("$pol $mv $ws $aw $k")
    done < $G/moves.tsv
  done
done
[ ${#jobs_list} -eq $TOTAL ] || { hb "FAILED job list has ${#jobs_list}, expected $TOTAL"; exit 3; }
n=0
for j in $jobs_list; do
  run ${=j} &
  n=$((n + 1))
  if [ $((n % 8)) -eq 0 ]; then
    wait
    hb "RUNNING $n of $TOTAL ($(grep -c 'rc 0' $G/out/rc.txt) rc 0)"
  fi
done
wait
ok=$(grep -c "rc 0" $G/out/rc.txt)
if [ "$ok" -eq $TOTAL ]; then hb "DONE $ok of $TOTAL"; else hb "FAILED $ok of $TOTAL rc 0"; exit 1; fi
