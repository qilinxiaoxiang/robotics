#!/bin/zsh
# Which single sim knob makes the bw-c1-s1b set lean forward like the robot (stand pitch mean +5 deg on the robot,
# -1 deg in the fitted cell; walk lean +5.2 deg with bw-c1-s1). Fitted cell plus one knob, 3 seeds, stand and walk.
# Run on the Mac mini, detached:  nohup zsh knob_c1s1b.sh < /dev/null > /dev/null 2>&1 &
W=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122
M=$HOME/code/robotics/microduck-sim/microduck_rl/cmu/finetune/kaggle/out/bw-c1-s1/candidates/c1s1b
HB=$W/knob_c1s1b.heartbeat.txt
echo "$(date +%H:%M:%S) START" >> $HB
for v in "comxp3:--com-x 3" "comxm3:--com-x -3" "comxp6:--com-x 6" "imup0:--imu-pitch 0" "imupm4:--imu-pitch -4" "drop05:--drop 0.05"; do
  tag=c1s1b_${v%%:*}; ex=${v#*:}
  zsh $W/repro_cand_fit.sh --models $M --tag $tag --seeds "0 1 2" --extra "$ex"
  echo "$(date +%H:%M:%S) $tag exit $?" >> $HB
done
echo "$(date +%H:%M:%S) DONE" >> $HB
