#!/bin/zsh
# Runs traj_fit4.sh with the given cells (SEEDS honoured) once no other sweep or queued wave-4 or wave-5 runner is left (at most 4 sims at once).
cd $HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122 || exit 2
while pgrep -f "traj_fit[234].sh|traj_fit_after[45]" > /dev/null; do sleep 3; done
exec ./traj_fit4.sh $@
