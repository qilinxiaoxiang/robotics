#!/bin/bash
# Copy the four S2 trial brain logs (full size at copy time) from the A7Z into the mirror. Runs on the Mac mini.
E=$HOME/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122/robot-logs-20261123
cd "$E" || exit 1
for pair in s2-b2:app1123-225839 s2-a1:deploy1123-230623 s2-a2:deploy1123-231414 s2-b1:deploy1123-232253; do
  d=${pair%%:*}; n=${pair#*:}
  N=$(ssh a7z "stat -c %s ~/duck-logs/duck_wired_log_$n.jsonl")
  ssh a7z "head -c $N ~/duck-logs/duck_wired_log_$n.jsonl" > "$d/duck_wired_log_$n.jsonl"
  ssh a7z "cat ~/duck-logs/duck_wired_$n.out" > "$d/duck_wired_$n.out"
  ls -la "$d/duck_wired_log_$n.jsonl"
done
cd s2-b1 && timeout 300 ~/.venvs/flight-sim/bin/python analyse.py duck_wired_log_deploy1123-232253.jsonl b1full | sed -n '/attempts:/,$p'
~/.venvs/flight-sim/bin/python -c "import json;a=json.load(open('b1_result.json'));b=json.load(open('b1full_result.json'));print(len(a['presses_by_command']),len(b['presses_by_command']),a['median_all_ge1s'],b['median_all_ge1s'])"
