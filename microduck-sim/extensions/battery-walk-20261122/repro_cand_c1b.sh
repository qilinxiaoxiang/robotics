#!/bin/zsh
# Stage C1 attempt 1 scoring, both-slot layout: the contract deploys the fine-tune in the walk61 AND stand61 slots
# (walk_brain runs stand61 for a zero command before the first step, so a walk61-only set leaves balance stand on the
# unchanged stand61). Candidate dirs candidates/c1s{1,2}b = c1s{1,2} with stand61.onnx replaced by the same final save.
# Waits for repro_cand_c1.sh to finish (at most 4 sims at once), then runs the fitted cell and the old cell
# (repro_seeds.sh condition "both", repro_walk.sh 25 s). Mac mini, detached:
#   nohup zsh repro_cand_c1b.sh < /dev/null > /dev/null 2>&1 &
W=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122
C=$HOME/code/robotics/microduck-sim/microduck_rl/cmu/finetune/kaggle/out/bw-c1-s1/candidates
HB=$W/repro_cand_c1b.heartbeat.txt
stamp() { echo "$(date +%Y-%m-%dT%H:%M:%S) $*" >> $HB; }
stamp START
while pgrep -f "zsh repro_cand_c1.sh" > /dev/null; do sleep 5; done
cd $W || exit 2
for s in 1 2; do
  [[ -f $C/c1s${s}b/walk61.onnx && -f $C/c1s${s}b/stand61.onnx ]] || { stamp "FAILED missing $C/c1s${s}b"; exit 2; }
  zsh $W/repro_cand_fit.sh --models $C/c1s${s}b --tag c1s${s}b; stamp "fit c1s${s}b rc=$?"
  zsh $W/repro_seeds.sh --models $C/c1s${s}b --tag c1s${s}b --conds both; stamp "seeds c1s${s}b rc=$?"
  zsh $W/repro_walk.sh --models $C/c1s${s}b --tag c1s${s}b_25s --walk-s 25; stamp "walk c1s${s}b rc=$?"
done
stamp DONE
