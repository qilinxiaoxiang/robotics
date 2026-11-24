#!/bin/bash
# Pass-line measures for one unattended routine run. Runs on the Mac mini.
#   score_routine.sh LOGNAME T_FROM T_TO PREFIX
# LOGNAME: brain log basename on the A7Z without duck_wired_log_ and .jsonl (for example deploy1123-232253)
# T_FROM, T_TO: epoch seconds of the routine (rows outside are dropped, so earlier hand-driven presses do not count)
# Copies the log off the A7Z with a fixed byte count (never parsed there), slices it by time, runs s2-b1/analyse.py.
set -euo pipefail
E=$HOME/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122/robot-logs-20261123
name="$1"; t0="$2"; t1="$3"; pre="$4"
cd "$E/s2-routine"
N=$(ssh a7z "stat -c %s ~/duck-logs/duck_wired_log_$name.jsonl")
ssh a7z "head -c $N ~/duck-logs/duck_wired_log_$name.jsonl" > "full_$name.jsonl"
~/.venvs/flight-sim/bin/python slice_by_time.py "full_$name.jsonl" "$t0" "$t1" "${pre}_slice.jsonl"
timeout 300 ~/.venvs/flight-sim/bin/python ../s2-b1/analyse.py "${pre}_slice.jsonl" "$pre"
