#!/bin/zsh
# Stage C1 attempt 1 scoring: the final saves of both seeds (bw-c1-s1.onnx, bw-c1-s2.onnx) in the walk61 slot with
# stand61 unchanged (candidate dirs microduck_rl/cmu/finetune/kaggle/out/bw-c1-s1/candidates/c1s{1,2}), in
# (a) the fitted cell (repro_cand_fit.sh) and (b) the old cell (repro_seeds.sh condition "both" and repro_walk.sh with
# 25 s walks), plus walk61 itself on 25 s walks in the old cell for comparison. Each stage runs at most 4 sims at once,
# stages one after another. Mac mini, detached:
#   nohup zsh repro_cand_c1.sh < /dev/null > /dev/null 2>&1 &
# Heartbeat: repro_cand_c1.heartbeat.txt (one line per stage, DONE at the end).
W=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122
C=$HOME/code/robotics/microduck-sim/microduck_rl/cmu/finetune/kaggle/out/bw-c1-s1/candidates
HB=$W/repro_cand_c1.heartbeat.txt
stamp() { echo "$(date +%Y-%m-%dT%H:%M:%S) $*" >> $HB; }
stamp START
cd $W || exit 2
for s in 1 2; do
  zsh $W/repro_cand_fit.sh --models $C/c1s$s --tag c1s$s; stamp "fit c1s$s rc=$?"
done
for s in 1 2; do
  zsh $W/repro_seeds.sh --models $C/c1s$s --tag c1s$s --conds both; stamp "seeds c1s$s rc=$?"
  zsh $W/repro_walk.sh --models $C/c1s$s --tag c1s${s}_25s --walk-s 25; stamp "walk c1s$s rc=$?"
done
zsh $W/repro_walk.sh --tag walk61_25s --walk-s 25; stamp "walk walk61 rc=$?"
stamp DONE
