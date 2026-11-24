#!/bin/zsh
# Stage Y2 (TRAIN-CONTRACT.json line W) sim cells, ON the Mac mini, one sim at a time through mini_lock.sh run.
#   nohup zsh y2_run.sh <cells file> > /dev/null 2>&1 < /dev/null &
# Cells file: one cell per line, "name|policy dir|seeds|manifest args|extra flags". Every cell runs the case P form of
# w918-screen-20261123/run_w918.sh check 2 (noisy_check.py wrapping brain_sim_check.py with walk_brain's Brain and its
# heading hold: 7.2 V, gyro noise 0.20/0.02, vel noise 0.26/0.02, drop 0.036, BAM friction x1.25, stand 6 s, walk at
# 6 s for --walk-s, vx 0.25) plus the cell's extra flags (which may override --walk-s, add --turn-replay etc).
# Heartbeat: heartbeat.txt (START, one line per run with exit code, DONE).
E=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122
M=~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl
O=$E/y2-yardstick-20261123
LOCK=~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110/train/mini_lock.sh
PY=~/.venvs/flight-sim/bin/python
HB=$O/heartbeat.txt
CELLS=$1
mkdir -p $O/ticks $O/out
cd $M || exit 1
echo "$(date +%FT%T) START $CELLS" >> $HB
while IFS='|' read -r name pol seeds man extra; do
  [[ -z "$name" || "$name" == \#* ]] && continue
  for k in ${=seeds}; do
    stem=${name}_s$k
    zsh $LOCK run $PY $M/cmu/simcheck/noisy_check.py --model asbuilt ${=man} --models $pol --volt 7.2 --stand-s 6.0 --walk-at 6.0 --walk-s 20.0 --vx 0.25 --gyro-noise-dq 0.20 --gyro-noise 0.02 --drop 0.036 --bam-friction-scale 1.25 --vel-noise-dq 0.26 --vel-noise 0.02 ${=extra} --seed $k --tick-log $O/ticks/$stem.jsonl > $O/out/$stem.out 2> $O/out/$stem.err
    echo "$(date +%FT%T) $stem exit $?" >> $HB
  done
done < $CELLS
echo "$(date +%FT%T) DONE $CELLS" >> $HB
