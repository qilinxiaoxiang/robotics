#!/bin/zsh
# Stage Y2, ON the Mac mini: the y2_run.sh cell form, run NPAR sims at a time (each its own process, .out/.err), then
# y2_metrics.py. Refuses to start when swap use is over 4 GB. Start detached:
#   nohup zsh y2_par.sh <cells file> [NPAR] > /dev/null 2>&1 < /dev/null &
E=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122
M=~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl
O=$E/y2-yardstick-20261123
PY=~/.venvs/flight-sim/bin/python
HB=$O/heartbeat.txt
CELLS=$O/$1
NPAR=${2:-5}
SW=$(sysctl -n vm.swapusage | sed -E 's/.*used = ([0-9.]+)M.*/\1/' | cut -d. -f1)
if [ "$SW" -gt 4096 ]; then echo "$(date +%FT%T) PAR REFUSED swap $SW MB" >> $HB; exit 4; fi
mkdir -p $O/ticks $O/out
cd $M || exit 1
echo "$(date +%FT%T) PAR START $1 npar $NPAR" >> $HB
n=0
while IFS='|' read -r name pol seeds man extra; do
  [[ -z "$name" || "$name" == \#* ]] && continue
  for k in ${=seeds}; do
    stem=${name}_s$k
    ( $PY $M/cmu/simcheck/noisy_check.py --model asbuilt ${=man} --models $pol --volt 7.2 --stand-s 6.0 --walk-at 6.0 --walk-s 20.0 --vx 0.25 --gyro-noise-dq 0.20 --gyro-noise 0.02 --drop 0.036 --bam-friction-scale 1.25 --vel-noise-dq 0.26 --vel-noise 0.02 ${=extra} --seed $k --tick-log $O/ticks/$stem.jsonl > $O/out/$stem.out 2> $O/out/$stem.err; echo "$(date +%FT%T) $stem exit $?" >> $HB ) &
    n=$((n + 1))
    if [ $((n % NPAR)) -eq 0 ]; then wait; fi
  done
done < $CELLS
wait
cells=($(grep -v '^#' $CELLS | cut -d'|' -f1))
$PY $O/y2_metrics.py $O/results.json --replay-dir $O/replay $cells >> $O/metrics.log 2>&1
echo "$(date +%FT%T) PAR DONE $1 metrics exit $?" >> $HB
