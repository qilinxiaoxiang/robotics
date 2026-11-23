#!/bin/zsh
# Score a walk61/stand61 policy set in the fitted cell, the sim cell whose walking matched the robot on the 3000 mAh
# backpack (traj_fit cell ipm2.gndq35.fric125.irm1): current model, zero shift (left_hip_roll 5.5, right_hip_roll -3.5,
# head_roll -3.5, head_yaw -5), supply drawn per seed from 7.2-8.3 V (fixed 7.9 V until 2026-11-22), servo read drops 0.036, floor mu 0.4, IMU pitch -2 (brain trim 6 against the
# sim's trim 4) and roll -1, BAM friction x1.25, and motion-driven gyro noise 0.35 x rms leg joint speed
# (jitter-20261018/jitter_sim.py --gyro-noise-dq 0.35). Runs: 10 seeds balance stand (vx 0, 15 s, --stand-s 0) and
# 10 seeds walking (vx 0.25 for 25 s from 1 s). jitter_sim.py passes --models through to brain_sim_check.py.
# Usage (on the Mac mini, detached):
#   nohup zsh repro_cand_fit.sh [--models DIR] [--tag NAME] [--seeds "0 1 ..."] [--manifest PATH] [--no-shift]
#     [--gyro-dq K] [--bam F] [--extra "ARGS"] < /dev/null > /dev/null 2>&1 &
# --manifest: mass manifest other than current (passes --historical-model to brain_sim_check); --no-shift: drop the
# four zero-shift offsets; --gyro-dq / --bam: override 0.35 / 1.25 (sensitivity variants only); --extra: further
# brain_sim_check.py arguments appended last, so they override the cell's (e.g. "--com-x 3", "--imu-pitch 0",
# "--drop 0.05"; sensitivity variants only).
# --models: directory holding walk61.onnx and stand61.onnx (default: brain_sim_check's runtime-overlay/models, the
# deployed set). Output repro_cand_fit/<tag>/{stand,walk}_s<seed>.{out,jsonl}, heartbeat.txt, summary.txt.
# Tag defaults to "deployed", or the basename of --models. At most 4 sims at once (a pool: the next run starts as one ends).
# --kinds "stand walk turnl turnr standmode" (default "stand walk"; gapcheck.py passes all five): turnl / turnr turn in
# place at vtheta +-TURN_VT (--turn-vt, default 0.5 rad/s, the phone app's turn on 2026-11-22) for 10 s from 1 s;
# standmode holds stand mode (the robot's start: open-loop stand pose) for 6 s before stand61. Both run --short-seeds
# (default "0 1 2"). --walk-s: seconds of walking in the walk kind (default 25; gapcheck.py uses 15).
MAC=$HOME/code/robotics/microduck-sim/guide/firmware/mac
PY=$HOME/.venvs/flight-sim/bin/python
W=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122
# Supply: each run draws its servo supply from the 2S pack's working range, a deterministic function of the seed (same
# seed, same volts), uniform over VOLT_RANGE: 8.1 V read at power-on 2026-11-22, 7.5-7.7 V walking that night, sag
# under steps below that (fact power). --volt V fixes every run at V (the cell's old 7.9); --volt-range "LO HI"
# changes the range. The volts of each run go to the heartbeat.
VOLT_RANGE="7.2 8.3"; VOLT_FIX=""
MODELS=""; TAG=""; SEEDS="0 1 2 3 4 5 6 7 8 9"; KINDS="stand walk"; SHORT_SEEDS="0 1 2"; TURN_VT=0.5; WALK_S=25; MANIFEST=current; SHIFT=1; GDQ=0.35; BAM=1.25; EXTRA=""
while (( $# )); do
  case $1 in
    --volt) VOLT_FIX=$2; shift 2;;
    --volt-range) VOLT_RANGE=$2; shift 2;;
    --models) MODELS=$2; shift 2;;
    --tag) TAG=$2; shift 2;;
    --seeds) SEEDS=$2; shift 2;;
    --manifest) MANIFEST=$2; shift 2;;
    --no-shift) SHIFT=0; shift;;
    --gyro-dq) GDQ=$2; shift 2;;
    --bam) BAM=$2; shift 2;;
    --extra) EXTRA=$2; shift 2;;
    --kinds) KINDS=$2; shift 2;;
    --short-seeds) SHORT_SEEDS=$2; shift 2;;
    --turn-vt) TURN_VT=$2; shift 2;;
    --walk-s) WALK_S=$2; shift 2;;
    *) echo "unknown argument $1" >&2; exit 2;;
  esac
done
if [[ -z $TAG ]]; then
  if [[ -n $MODELS ]]; then TAG=${MODELS:t}; else TAG=deployed; fi
fi
O=$W/repro_cand_fit/$TAG
mkdir -p $O; HB=$O/heartbeat.txt
stamp() { echo "$(date +%Y-%m-%dT%H:%M:%S) $*" >> $HB; }
zmodload zsh/parameter
seed_volt() {  # the run's supply: VOLT_FIX, else LO + (HI - LO) * u(seed), u a fixed hash of the seed in [0, 1]
  if [[ -n $VOLT_FIX ]]; then echo $VOLT_FIX; return; fi
  local lo=${${=VOLT_RANGE}[1]} hi=${${=VOLT_RANGE}[2]}
  printf "%.2f" $(( lo + (hi - lo) * ((($1 * 7919 + 13) % 101) / 100.0) ))
}
stamp "START volts=${VOLT_FIX:-range $VOLT_RANGE} tag=$TAG models=${MODELS:-default} kinds=$KINDS seeds=$SEEDS short_seeds=$SHORT_SEEDS turn_vt=$TURN_VT walk_s=$WALK_S manifest=$MANIFEST shift=$SHIFT gyro_dq=$GDQ bam=$BAM extra=$EXTRA"
cd $MAC || { stamp "FAILED no $MAC"; exit 2; }
M=()
if [[ -n $MODELS ]]; then
  for f in walk61.onnx stand61.onnx; do
    [[ -f $MODELS/$f ]] || { stamp "FAILED missing $MODELS/$f"; exit 2; }
  done
  M=(--models $MODELS)
  MD=$MODELS
else
  MD=$MAC/../../../hardware-design-20260912/whole-robot-20260912/runtime-overlay/models
fi
stamp "models sha256 $(shasum -a 256 $MD/walk61.onnx $MD/stand61.onnx | awk '{printf "%s=%s ", $2, substr($1,1,16)}')"
R=(--model asbuilt --manifest $MANIFEST)
[[ $MANIFEST != current ]] && R+=(--historical-model "battery-walk yardstick check on manifest ${MANIFEST:t}")
(( SHIFT )) && R+=(--zero left_hip_roll 5.5 --zero right_hip_roll -3.5 --zero head_roll -3.5 --zero head_yaw -5)
R+=(--drop 0.036 --stand-s 0 --floor-mu 0.4 --imu-pitch -2 --imu-roll -1 --bam-friction-scale $BAM)
[[ -n $EXTRA ]] && R+=(${=EXTRA})
J=(--gyro-noise-dq $GDQ)
for kind in ${=KINDS}; do
  SS=$SEEDS
  case $kind in
    stand) CMD=(jitter-20261018/jitter_sim.py $J --cmd-s 15 --tail 3); X=(--vx 0 --walk-s 15);;
    walk) CMD=(jitter-20261018/jitter_sim.py $J --cmd-s $WALK_S --tail 3); X=(--vx 0.25 --walk-s $WALK_S --walk-at 1);;
    turnl|turnr)
      VT=$TURN_VT; [[ $kind == turnr ]] && VT=-$TURN_VT
      CMD=(jitter-20261018/jitter_sim.py $J --cmd-s 10 --tail 3); X=(--vx 0 --vtheta $VT --walk-s 10 --walk-at 1); SS=$SHORT_SEEDS;;
    standmode) CMD=(jitter-20261018/jitter_sim.py $J --cmd-s 1 --tail 3); X=(--vx 0 --stand-s 6 --walk-at 6 --walk-s 1); SS=$SHORT_SEEDS;;
    *) stamp "FAILED unknown kind $kind"; exit 2;;
  esac
  VS=""
  for s in ${=SS}; do
    V=$(seed_volt $s); VS="$VS s$s=$V"
    while (( ${#jobstates} >= 4 )); do sleep 0.2; done
    $PY $CMD --volt $V $R $M $X --seed $s --tick-log $O/${kind}_s$s.jsonl > $O/${kind}_s$s.out 2>&1 &
  done
  stamp "$kind queued, volts$VS"
done
wait
if $PY $W/repro_cand_sum.py $O > $O/summary.txt 2>&1; then
  stamp "DONE"
else
  stamp "FAILED summary reports runs without a result (see summary.txt and the .out files)"
  exit 1
fi
