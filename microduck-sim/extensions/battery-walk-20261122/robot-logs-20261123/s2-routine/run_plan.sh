#!/bin/bash
# run_plan.sh POLICY OUTFILE PLAN [SEQ]   one plan, then a look-around only if the robot is still standing.
# Exit 3 (the brain left walk mode: a fall or a guard stop) sends nothing more to the robot and prints FALL.
cd "$(dirname "$0")"
policy="$1"; out="$2"; shift 2
python3 s2_routine.py "$policy" "$@" > "$out" 2>&1
code=$?
echo "exit $code" >> "$out"
sed -n '/==========/,$p' "$out" | cut -c1-200
if [ "$code" = "3" ]; then
  echo "FALL or guard stop: nothing more sent to the robot"
  exit 3
fi
python3 s2_routine.py "$policy" look 2>&1 | tail -n 3
exit $code
