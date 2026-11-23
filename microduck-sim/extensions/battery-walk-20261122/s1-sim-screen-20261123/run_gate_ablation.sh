#!/bin/zsh
# Gate-case sensor-noise ablation, record only (2026-11-23). Runs ON the Mac mini, one sim at a time through
# mini_lock.sh run. Case vx0.25/direct exactly as sim_suite.py built it at 06:36 (cmu/deploy/runs/bw-s1-cur-s1/
# suite-current.jsonl.err): noisy_check.py --model asbuilt --walk-s 10.0 --manifest current --volt 7.6 --drop 0.036
# --gyro-noise-dq 0.35 --vel-noise-dq 0.26 --gyro-noise 0.02 --vel-noise 0.02 --bam-friction-scale 1.25 --vx 0.25
# --stand-s 6.0 --walk-at 6.0 --seed k, seeds 0 1 2. Variants change only the noise flags (or --volt for C).
#
# Usage: zsh run_gate_ablation.sh              the 06:45 gate-case batch (ga_out/, unchanged)
#        zsh run_gate_ablation.sh CASE...      single-factor cases (fa_out/; R reruns A2gyro into farep_out/):
#   R  A2gyro rerun (gate case, 7.6 V, walk 10 s), harness check against the 06:45 3/6
#   Single-factor cases: bw-s1-cur-s1 unless named, 6 seeds, 7.2 V, vx 0.25 direct (stand 6 s, walk at 6 s, walk 20 s),
#   tool defaults otherwise (drop 0, friction 1.0, no noise, sensor delay 1 tick, IMU every tick):
#   A drop 0.036 | B friction x1.25 | C gyro 0.35/0.02 + drop 0.036 + friction 1.25 | D --sensor-delay 2 | E --imu-hz 35
#   F command schedule fa_schedule.json (walk 8 s, zero 6 s, walk 6 s) | G F + gyro 0.35 | H G on walk61
#   I gyro 0.20/0.02 | J gyro 0.25/0.02 | K I on walk61 | Y gyro 0.35/0.02 (baseline for I/J at 7.2 V, 20 s)
#   L gyro 0.20/0.02 + drop 0.036 + friction 1.25 | M L + vel noise 0.26/0.02 | N M with gyro 0.25 | O M on walk61
#   P M on bw-s1-cur-s2 | Q M + brain zero shift (--zero left_hip_roll 5.5, right_hip_roll -3.5, head_roll -3.5, head_yaw -5)
M=~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl
S=~/code/robotics/microduck-sim/extensions/battery-walk-20261122/s1-sim-screen-20261123
PY=~/.venvs/flight-sim/bin/python
LOCK=~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110/train/mini_lock.sh
S1=$M/cmu/deploy/runs/bw-s1-cur-s1/models
W61=$S/models/bw-s1-ref-walk61
OUT=ga
cd $M || exit 1
GATE=(--gyro-noise-dq 0.35 --vel-noise-dq 0.26 --gyro-noise 0.02 --vel-noise 0.02)
GYRO=(--gyro-noise-dq 0.35 --vel-noise-dq 0 --gyro-noise 0.02 --vel-noise 0)
VEL=(--gyro-noise-dq 0 --vel-noise-dq 0.26 --gyro-noise 0 --vel-noise 0.02)
NONE=(--gyro-noise-dq 0 --vel-noise-dq 0 --gyro-noise 0 --vel-noise 0)
SCHED=(--cmd-replay $S/fa_schedule.json)
S2=$S/models/bw-s1-cur-s2
CELL20=(--gyro-noise-dq 0.20 --gyro-noise 0.02 --drop 0.036 --bam-friction-scale 1.25)
VEL26=(--vel-noise-dq 0.26 --vel-noise 0.02)
ZERO=(--zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5)

run() {  # run NAME KIND MODELS VOLT NSEEDS NOISE... ; NAME/KIND without underscores; seeds 0..NSEEDS-1
  local name=$1 kind=$2 models=$3 volt=$4 ns=$5; shift 5
  mkdir -p $S/${OUT}_out $S/${OUT}_ticks
  for k in {0..$((ns - 1))}; do
    local cmd=($PY $M/cmu/simcheck/noisy_check.py --model asbuilt --walk-s 10.0 --models $models --manifest current
               --volt $volt --drop 0.036 "$@" --bam-friction-scale 1.25 --vx 0.25 --stand-s 6.0 --walk-at 6.0 --seed $k
               --tick-log $S/${OUT}_ticks/${name}_${kind}_s$k.jsonl)
    echo "[mac-mini] cd $M && zsh mini_lock.sh run ${cmd[*]}" >> $S/${OUT}_out/commands_${OUT}.txt
    echo "$(date +%T) START $name $kind seed $k"
    zsh $LOCK run "${cmd[@]}" > $S/${OUT}_out/${name}_${kind}_s$k.out 2> $S/${OUT}_out/${name}_${kind}_s$k.err
    echo "$(date +%T) END $name $kind seed $k exit $?"
  done
}

run1() {  # run1 NAME KIND MODELS FLAGS... ; single-factor base, 6 seeds, into fa_out/
  local name=$1 kind=$2 models=$3; shift 3
  mkdir -p $S/fa_out $S/fa_ticks
  for k in {0..5}; do
    local cmd=($PY $M/cmu/simcheck/noisy_check.py --model asbuilt --manifest current --models $models --volt 7.2
               --stand-s 6.0 --walk-at 6.0 --walk-s 20.0 --vx 0.25 "$@" --seed $k
               --tick-log $S/fa_ticks/${name}_${kind}_s$k.jsonl)
    echo "[mac-mini] cd $M && zsh mini_lock.sh run ${cmd[*]}" >> $S/fa_out/commands_fa.txt
    echo "$(date +%T) START $name $kind seed $k"
    zsh $LOCK run "${cmd[@]}" > $S/fa_out/${name}_${kind}_s$k.out 2> $S/fa_out/${name}_${kind}_s$k.err
    echo "$(date +%T) END $name $kind seed $k exit $?"
  done
}

if [ $# -eq 0 ]; then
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
  exit 0
fi

for c in "$@"; do
  case $c in
    R) OUT=farep; run bw-s1-cur-s1 A2gyro $S1 7.6 6 $GYRO; OUT=ga ;;
    A) run1 bw-s1-cur-s1 FAdrop $S1 --drop 0.036 ;;
    B) run1 bw-s1-cur-s1 FBfric $S1 --bam-friction-scale 1.25 ;;
    C) run1 bw-s1-cur-s1 FCgyrodropfric $S1 $GYRO --drop 0.036 --bam-friction-scale 1.25 ;;
    D) run1 bw-s1-cur-s1 FDdelay2 $S1 --sensor-delay 2 ;;
    E) run1 bw-s1-cur-s1 FEimuhz35 $S1 --imu-hz 35 ;;
    F) run1 bw-s1-cur-s1 FFsched $S1 $SCHED ;;
    G) run1 bw-s1-cur-s1 FGschedgyro $S1 $SCHED $GYRO ;;
    H) run1 bw-s1-ref-walk61 FHschedgyro $W61 $SCHED $GYRO ;;
    I) run1 bw-s1-cur-s1 FIgyro20 $S1 --gyro-noise-dq 0.20 --gyro-noise 0.02 ;;
    J) run1 bw-s1-cur-s1 FJgyro25 $S1 --gyro-noise-dq 0.25 --gyro-noise 0.02 ;;
    K) run1 bw-s1-ref-walk61 FKgyro20 $W61 --gyro-noise-dq 0.20 --gyro-noise 0.02 ;;
    Y) run1 bw-s1-cur-s1 FYgyro35 $S1 --gyro-noise-dq 0.35 --gyro-noise 0.02 ;;
    L) run1 bw-s1-cur-s1 FLg20dropfric $S1 $CELL20 ;;
    M) run1 bw-s1-cur-s1 FMg20cell $S1 $CELL20 $VEL26 ;;
    N) run1 bw-s1-cur-s1 FNg25cell $S1 --gyro-noise-dq 0.25 --gyro-noise 0.02 --drop 0.036 --bam-friction-scale 1.25 $VEL26 ;;
    O) run1 bw-s1-ref-walk61 FOg20cell $W61 $CELL20 $VEL26 ;;
    P) run1 bw-s1-cur-s2 FPg20cell $S2 $CELL20 $VEL26 ;;
    Q) run1 bw-s1-cur-s1 FQg20cellzero $S1 $CELL20 $VEL26 $ZERO ;;
    # 2026-11-23 15:30: schedule F with walk_wired.py's walk-mode stops on (3 rad in 3 of 10 ticks, 30 deg tilt);
    # the robot trial showed S1 trips the 3 rad stop on right_hip_yaw 1-2.5 s after the key is released.
    U) run1 bw-s1-cur-s1 FUschedguard $S1 $SCHED --wired-guards ;;
    V) run1 bw-s1-cur-s2 FVschedguard $S2 $SCHED --wired-guards ;;
    W) run1 bw-s1-ref-walk61 FWschedguard $W61 $SCHED --wired-guards ;;
    X) run1 bw-s1-stock-s1 FXschedguard $S/models/bw-s1-stock-s1 $SCHED --wired-guards ;;
    *) echo "unknown case $c" ;;
  esac
done
cd $S
[ -d farep_out ] && $PY metrics.py farep_out farep_ticks 6 10 > farep_out/rows.jsonl
[ -d fa_out ] && $PY metrics.py fa_out fa_ticks 6 20 > fa_out/rows.jsonl
echo ALLDONE
