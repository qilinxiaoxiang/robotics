#!/bin/bash
# one_sweep.sh SWEEP DIR STEP POSE : retry the start check every 2 s (reason printed when it changes), then run one sweep.
cd "$(dirname "$0")" || exit 1
last=""
for i in $(seq 1 90); do
  out=$(python3 tip_sweep.py --sweep "$1" --dir "$2" --step "$3" --pose "$4" 2>&1)
  if echo "$out" | grep -q "^refused"; then
    why=$(echo "$out" | grep "^refused" | cut -c1-60)
    [ "$why" != "$last" ] && echo "$why"
    last="$why"
    sleep 2
  else
    echo "$out" | grep -v "^d .*joint moved" | tail -n 6
    echo "$out" | grep "joint moved" | tail -n 5
    exit 0
  fi
done
echo "gave up after 3 minutes of refusals"
