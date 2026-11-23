#!/bin/zsh
# Runs traj_fit5.sh with the given cells (SEEDS honoured) once no other sweep or queued runner (waves 4-6) is left (at most 4 sims at once).
cd $HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122 || exit 2
while pgrep -f "traj_fit[2345].sh|traj_fit_after[456]" > /dev/null; do sleep 3; done
exec ./traj_fit5.sh $@
