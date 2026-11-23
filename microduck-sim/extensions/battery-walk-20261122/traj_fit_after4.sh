#!/bin/zsh
# Runs traj_fit3.sh with the given cells once no traj_fit2.sh / traj_fit3.sh sweep is running (keeps at most 4 sims at once).
cd $HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122 || exit 2
while pgrep -f "traj_fit[234].sh" > /dev/null; do sleep 3; done
exec ./traj_fit4.sh $@
