#!/bin/zsh
# Gate-case sensor-noise ablation, record only (2026-11-23). Runs ON the Mac mini, one sim at a time through
# mini_lock.sh run. Case vx0.25/direct exactly as sim_suite.py built it at 06:36 (cmu/deploy/runs/bw-s1-cur-s1/
# suite-current.jsonl.err): noisy_check.py --model asbuilt --walk-s 10.0 --manifest current --volt 7.6 --drop 0.036
# --gyro-noise-dq 0.35 --vel-noise-dq 0.26 --gyro-noise 0.02 --vel-noise 0.02 --bam-friction-scale 1.25 --vx 0.25
# --stand-s 6.0 --walk-at 6.0 --seed k, seeds 0 1 2. Variants change only the noise flags (or --volt for C).
M=~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl
S=~/code/robotics/microduck-sim/extensions/battery-walk-20261122/s1-sim-screen-20261123
PY=~/.venvs/flight-sim/bin/python
LOCK=~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110/train/mini_lock.sh
S1=$M/cmu/deploy/runs/bw-s1-cur-s1/models
W61=$S/models/bw-s1-ref-walk61
mkdir -p $S/ga_out $S/ga_ticks
cd $M || exit 1
GATE=(--gyro-noise-dq 0.35 --vel-noise-dq 0.26 --gyro-noise 0.02 --vel-noise 0.02)
GYRO=(--gyro-noise-dq 0.35 --vel-noise-dq 0 --gyro-noise 0.02 --vel-noise 0)
VEL=(--gyro-noise-dq 0 --vel-noise-dq 0.26 --gyro-noise 0 --vel-noise 0.02)
NONE=(--gyro-noise-dq 0 --vel-noise-dq 0 --gyro-noise 0 --vel-noise 0)

run() {  # run NAME KIND MODELS VOLT NSEEDS NOISE... ; NAME/KIND without underscores; seeds 0..NSEEDS-1
  local name=$1 kind=$2 models=$3 volt=$4 ns=$5; shift 5
  for k in {0..$((ns - 1))}; do
    local cmd=($PY $M/cmu/simcheck/noisy_check.py --model asbuilt --walk-s 10.0 --models $models --manifest current
               --volt $volt --drop 0.036 "$@" --bam-friction-scale 1.25 --vx 0.25 --stand-s 6.0 --walk-at 6.0 --seed $k
               --tick-log $S/ga_ticks/${name}_${kind}_s$k.jsonl)
    echo "[mac-mini] cd $M && zsh mini_lock.sh run ${cmd[*]}" >> $S/ga_out/commands_ga.txt
    echo "$(date +%T) START $name $kind seed $k"
    zsh $LOCK run "${cmd[@]}" > $S/ga_out/${name}_${kind}_s$k.out 2> $S/ga_out/${name}_${kind}_s$k.err
    echo "$(date +%T) END $name $kind seed $k exit $?"
  done
}

run bw-s1-cur-s1 A1gate $S1 7.6 6 $GATE
run bw-s1-cur-s1 A2gyro $S1 7.6 6 $GYRO
run bw-s1-cur-s1 A3vel $S1 7.6 6 $VEL
run bw-s1-cur-s1 A4none $S1 7.6 6 $NONE
run bw-s1-ref-walk61 A1gate $W61 7.6 3 $GATE
run bw-s1-ref-walk61 A2gyro $W61 7.6 3 $GYRO
run bw-s1-cur-s1 C72gate $S1 7.2 3 $GATE
cd $S
$PY metrics.py ga_out ga_ticks 6 10 > ga_out/rows.jsonl
echo ALLDONE
