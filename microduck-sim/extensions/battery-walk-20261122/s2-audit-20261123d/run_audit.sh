#!/bin/zsh
# Reading 3 rerun with the mirror's .venv python (the flight-sim venv has no torch; first try in run_anchors.sh exit 1).
M=~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl
A=~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122/s2-audit-20261123d
LOCK=~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110/train/mini_lock.sh
PY=$M/.venv/bin/python
S2ONNX=$M/cmu/finetune/kaggle/out/bw-s1-cur-s1/runs/bw-s1-cur-s2/model_3999.onnx
cd $M || exit 1
echo "$(date +%FT%T) START audit venv" >> $A/status.txt
zsh $LOCK run timeout 720 $PY cmu/finetune/kaggle/scratch_audit.py --conditions robot --device cpu --envs 16 --steps 500 --walker $S2ONNX --out $A/bw-s2-audit-robot.json > $A/audit.log 2>&1
echo "robot16 EXIT $?" >> $A/status.txt
echo "$(date +%FT%T) DONE" >> $A/status.txt
