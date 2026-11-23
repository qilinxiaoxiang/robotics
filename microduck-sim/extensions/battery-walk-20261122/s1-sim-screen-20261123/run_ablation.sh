#!/bin/zsh
# Fitted-cell ablation, record only (SIM-TO-REAL-GAPS 5.1 cell). Usage on the Mac mini: zsh run_ablation.sh POLICY SET [SET ...]
# Doc start (--stand-s 0 --walk-at 1), 25 s walk at vx 0.25, seeds 0-9 at 7.2 + 0.122 k V, tool jitter_sim.py.
S=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122/s1-sim-screen-20261123
PY=$HOME/.venvs/flight-sim/bin/python
cd $HOME/code/robotics/microduck-sim/microduck_rl/cmu/mac || exit 2
mkdir -p $S/ab_out $S/ab_ticks
P=$1; shift
COMMON=(--cmd-s 25 --tail 3 --model asbuilt --manifest current --stand-s 0 --walk-at 1 --vx 0.25 --walk-s 25)
GY=(--gyro-noise-dq 0.35); DR=(--drop 0.036); IMU=(--imu-pitch -2 --imu-roll -1); FR=(--bam-friction-scale 1.25); MU=(--floor-mu 0.4)
ZO=(--zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5)
for SET in "$@"; do
  case $SET in
    A) X=($ZO $DR $MU $IMU $FR);;
    B) X=($GY $ZO $MU $IMU $FR);;
    C) X=($GY $DR $MU $IMU $FR);;
    D) X=($GY $ZO $DR $MU $FR);;
    E) X=($GY $ZO $DR $MU $IMU);;
    F) X=($GY $ZO $DR $IMU $FR);;
    G) X=();;
    H) X=($GY);;
    I) X=($ZO);;
    *) echo "unknown set $SET"; exit 2;;
  esac
  for k in 0 1 2 3 4 5 6 7 8 9; do
    V=$(printf "%.3f" $((7.2 + k * 0.122)))
    N=${P}_ab${SET}_s$k
    echo "$PY jitter-20261018/jitter_sim.py $COMMON $X --volt $V --models $S/models/$P --seed $k" > $S/ab_out/$N.cmd
    $PY jitter-20261018/jitter_sim.py $COMMON $X --volt $V --models $S/models/$P --seed $k --tick-log $S/ab_ticks/$N.jsonl \
      > $S/ab_out/$N.out 2> $S/ab_out/$N.err &
  done
  wait
done
echo DONE
