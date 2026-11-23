#!/bin/zsh
# Yardstick check for the fitted cell (repro_cand_fit.sh): does it leave walk61/stand61 upright on the old 650 mAh
# backpack (manifest battery-20261104), where the robot stood and walked 11-04 to 11-20? Cells run one after another
# (repro_cand_fit.sh keeps at most 4 sims at once). Usage on the Mac mini, detached:
#   nohup zsh repro_cand_fit_oldpack.sh [CELL ...] < /dev/null > /dev/null 2>&1 &
# CELL: old_noshift, old_shift, old_noshift_g030, old_noshift_g030_bam1 (default: the first two).
W=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122
MF=$HOME/code/robotics/microduck-sim/microduck_rl/cmu/model/manifests/battery-20261104.json
CELLS=(${@:-old_noshift old_shift})
for c in $CELLS; do
  case $c in
    old_noshift) A=(--no-shift);;
    old_shift) A=();;
    old_noshift_g030) A=(--no-shift --gyro-dq 0.30);;
    old_shift_g030) A=(--gyro-dq 0.30);;
    old_noshift_bam1) A=(--no-shift --bam 1.0);;
    *) echo "unknown cell $c" >&2; continue;;
  esac
  zsh $W/repro_cand_fit.sh --manifest $MF --tag $c $A
done
