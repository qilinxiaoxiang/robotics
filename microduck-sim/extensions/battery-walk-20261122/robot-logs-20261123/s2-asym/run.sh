#!/bin/zsh
# Runs asym.py on each log in parallel on the Mac mini; one .txt per log.
D="$HOME/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122/robot-logs-20261123"
R="$HOME/duck-walks/raw/duck_wired_log_"
PY="$HOME/.venvs/flight-sim/bin/python"
cd "$D/s2-asym" || exit 1
"$PY" asym.py "w61_1104_650=${R}app1104-105329.jsonl" > out_w61_1104.txt 2>&1 &
"$PY" asym.py "w61_1106_650=${R}app1106-154805.jsonl" > out_w61_1106a.txt 2>&1 &
"$PY" asym.py "w61_1106b_650=${R}app1106-163250.jsonl" > out_w61_1106b.txt 2>&1 &
"$PY" asym.py "1120_ours55b=${R}app1120-ours55b.jsonl" > out_1120.txt 2>&1 &
"$PY" asym.py "1121_190700=${R}app1121-190700.jsonl" > out_1121a.txt 2>&1 &
"$PY" asym.py "1121_1925=${R}app1121-1925.jsonl" > out_1121b.txt 2>&1 &
"$PY" asym.py "1122_noshift=${R}app1122-noshift.jsonl" > out_1122.txt 2>&1 &
"$PY" asym.py "s2_b2=$D/s2-b2/duck_wired_log_app1123-225839.jsonl" > out_b2.txt 2>&1 &
"$PY" asym.py "s2_a1=$D/s2-a1/duck_wired_log_deploy1123-230623.jsonl" > out_a1.txt 2>&1 &
"$PY" asym.py "s2_a2=$D/s2-a2/duck_wired_log_deploy1123-231414.jsonl" > out_a2.txt 2>&1 &
"$PY" asym.py "s2_b1=$D/s2-b1/duck_wired_log_deploy1123-232253.jsonl" > out_b1.txt 2>&1 &
wait
echo DONE
