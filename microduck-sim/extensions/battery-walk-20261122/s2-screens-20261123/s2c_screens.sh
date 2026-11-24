#!/bin/zsh
# Stage S2 reject-only sim screens for the four S2 attempt-1 policies (bw-s2c-a1, a2, b1, b2; model_4999) plus the
# S1 seed 2 reference (bw-s2c-ref-s1s2 = bw-s1-cur-s2 model_3999), ON the Mac mini, detached:
#   nohup zsh s2c_screens.sh > run.log 2>&1 < /dev/null &
# Screens (case P form of w918-screen-20261123/run_w918.sh check 2 and y2-yardstick-20261123/y2_par.sh: noisy_check.py
# wrapping brain_sim_check.py with walk_brain's Brain and its heading hold, 7.2 V, gyro noise 0.20/0.02, vel noise
# 0.26/0.02, drop 0.036, BAM friction x1.25, stand 6 s, walk at 6 s for 20 s, --model asbuilt --manifest current):
#   A  vx 0.25 vtheta 0, 12 seeds      B  vx 0.25 vtheta +0.3 and -0.3, 12 seeds each
#   C  deploy_policy.py check <onnx> --name bw-s2c-<run> --slots walk61,stand61 (check only, nothing installed)
# Measures: y2-yardstick-20261123/y2_metrics.py on the tick logs, then s2c_summary.py -> results.json.
# Heartbeat heartbeat.txt: START, one line per policy/screen, DONE or FAILED.
E=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122
M=~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl
O=$E/s2-screens-20261123
PY=~/.venvs/flight-sim/bin/python
HB=$O/heartbeat.txt
NPAR=${NPAR:-5}
K=$M/cmu/finetune/kaggle/out
STAND=$M/cmu/whole/runtime-overlay/models/stand61.onnx
typeset -A SRC
SRC=(bw-s2c-a1 $K/bw-s2c-a1/runs/bw-s2c-a1/model_4999.onnx
     bw-s2c-a2 $K/bw-s2c-a1/runs/bw-s2c-a2/model_4999.onnx
     bw-s2c-b1 $K/bw-s2c-b1/runs/bw-s2c-b1/model_4999.onnx
     bw-s2c-b2 $K/bw-s2c-b1/runs/bw-s2c-b2/model_4999.onnx
     bw-s2c-ref-s1s2 $K/bw-s1-cur-s1/runs/bw-s1-cur-s2/model_3999.onnx)
RUNS=(bw-s2c-a1 bw-s2c-a2 bw-s2c-b1 bw-s2c-b2 bw-s2c-ref-s1s2)
SW=$(sysctl -n vm.swapusage | sed -E 's/.*used = ([0-9.]+)M.*/\1/' | cut -d. -f1)
if [ "$SW" -gt 4096 ]; then echo "$(date +%FT%T) FAILED swap $SW MB" >> $HB; exit 4; fi
mkdir -p $O/models $O/ticks $O/out $O/check
cd $M || { echo "$(date +%FT%T) FAILED no $M" >> $HB; exit 2; }
echo "$(date +%FT%T) START pid $$ npar $NPAR variant=$($PY -c 'import json;print(json.load(open("cmu/model/current.json"))["variant"])') manifest=$(shasum -a 256 $M/cmu/model/manifests/battery-v2m5-w918-20261123.json | cut -c1-12) stand61=$(shasum $STAND | cut -c1-12)" >> $HB
for r in $RUNS; do
  [ -f $SRC[$r] ] || { echo "$(date +%FT%T) FAILED missing $SRC[$r]" >> $HB; exit 3; }
  mkdir -p $O/models/$r
  cp $SRC[$r] $O/models/$r/walk61.onnx
  cp $STAND $O/models/$r/stand61.onnx
  echo "$(date +%FT%T) model $r walk61=$(shasum $O/models/$r/walk61.onnx | cut -c1-12)" >> $HB
done
# A and B: NPAR sims at a time
for scr in A Bp Bn; do
  case $scr in
    A) VT=0.0;; Bp) VT=0.3;; Bn) VT=-0.3;;
  esac
  for r in $RUNS; do
    n=0
    for k in 0 1 2 3 4 5 6 7 8 9 10 11; do
      stem=${r}_${scr}_s$k
      ( $PY $M/cmu/simcheck/noisy_check.py --model asbuilt --manifest current --models $O/models/$r --volt 7.2 --stand-s 6.0 --walk-at 6.0 --walk-s 20.0 --vx 0.25 --vtheta $VT --gyro-noise-dq 0.20 --gyro-noise 0.02 --drop 0.036 --bam-friction-scale 1.25 --vel-noise-dq 0.26 --vel-noise 0.02 --seed $k --tick-log $O/ticks/$stem.jsonl > $O/out/$stem.out 2> $O/out/$stem.err; echo "$(date +%FT%T) $stem exit $?" >> $O/sims.txt ) &
      n=$((n + 1))
      if [ $((n % NPAR)) -eq 0 ]; then wait; fi
    done
    wait
    echo "$(date +%FT%T) screen $scr $r done" >> $HB
  done
done
cells=()
for r in $RUNS; do for scr in A Bp Bn; do cells+=("$O/ticks/${r}_${scr}_s*.jsonl"); done; done
$PY $E/y2-yardstick-20261123/y2_metrics.py $O/metrics.json $cells > $O/metrics.log 2>&1
echo "$(date +%FT%T) metrics exit $?" >> $HB
$PY $O/s2c_summary.py $O > $O/summary_AB.txt 2>&1
echo "$(date +%FT%T) summary AB exit $?" >> $HB
# C: deploy gate, check only, one at a time
for r in $RUNS; do
  $PY cmu/deploy/deploy_policy.py check $SRC[$r] --name $r --slots walk61,stand61 > $O/check/$r.log 2>&1
  echo "$(date +%FT%T) check $r exit $?" >> $HB
done
$PY $O/s2c_summary.py $O > $O/summary.txt 2>&1
echo "$(date +%FT%T) summary exit $?" >> $HB
echo "$(date +%FT%T) DONE" >> $HB
