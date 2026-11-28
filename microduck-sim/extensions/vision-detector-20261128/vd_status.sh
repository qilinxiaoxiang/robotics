#!/bin/zsh
# Mac mini, read only: heartbeat and process of the vision-detector jobs.
cd ~/code/vision-detector-20261128 || exit 1
cat out/*.status.json 2>/dev/null; echo; pgrep -fl 'vd_teachers|vd_train' || echo "no vd job running"; tail -3 out/*.log 2>/dev/null
