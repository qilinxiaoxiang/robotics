#!/bin/zsh
# Poll `aws_bw.py status --run bf-b4-audit4` every 3 minutes until it reports done/DONE/FAILED or terminated; 40 min cap.
cd /Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122 || exit 1
for i in {1..14}; do
  out=$(python3 aws_bw.py status --run bf-b4-audit4 2>&1)
  print -r -- "$(date -u +%H:%M:%SZ) ${out}" | tail -3
  if print -r -- "$out" | grep -qiE 'heartbeat (DONE|FAILED)|phase.?done|terminated|shutting-down'; then
    exit 0
  fi
  sleep 180
done
exit 2
