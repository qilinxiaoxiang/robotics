#!/bin/bash
# pose_run.sh POSE BASE_JSON "sweep dir step" ... : for each sweep, reset the command to the pose, wait for a steady
# stand (reason printed when it changes), run the sweep, print its last steps.
cd "$(dirname "$0")" || exit 1
pose="$1"; base="$2"; shift 2
for spec in "$@"; do
  set -- $spec
  echo "=== $1 $2"
  last=""
  for i in $(seq 1 60); do
    ssh -o ConnectTimeout=8 a7z "printf '%s' '$base' > /tmp/duck_cmd.json.tip && mv /tmp/duck_cmd.json.tip /tmp/duck_cmd.json" 2>/dev/null
    sleep 2.5
    out=$(python3 tip_sweep.py --sweep "$1" --dir "$2" --step "$3" --pose "$pose" 2>&1)
    if echo "$out" | grep -q "^refused"; then
      why=$(echo "$out" | grep "^refused" | cut -c1-70)
      [ "$why" != "$last" ] && echo "$why"
      last="$why"
    else
      echo "$out" | grep -E "^start|^TIP|^end"
      echo "$out" | grep "joint moved" | tail -n 4
      break
    fi
  done
done
echo "=== all done"
