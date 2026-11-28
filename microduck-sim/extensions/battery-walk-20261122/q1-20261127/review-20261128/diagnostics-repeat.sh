#!/bin/zsh
set -eu
cd "$HOME/code/bw-gate-mirror/q0r"
export Q0_REPO="$HOME/code/bw-gate-mirror/microduck_rl"
export MICRODUCK_IMU_PITCH_TRIM=4.0
export PYTHONUNBUFFERED=1
PY="$HOME/.venvs/flight-sim/bin/python"
for repeat in 1 2; do
  for pair in 0:1019 4:1007 4:1021 4:1025; do
    mount=${pair%%:*}
    seed=${pair##*:}
    "$PY" q1_pick_judge.py --sweep --run "bw-review-repro-m${mount}-s${seed}-r${repeat}" --policy "qleanimut=$PWD/q1_leanimu_s1_639.onnx" --only qleanimut_w918_t0 --episodes 1 --seed-base "$seed" --workers 1 --bam-friction-scale 1.4 --imu-pitch "$mount" --skill-gyro-table "$PWD/skill_gyro_table.json"
  done
done
