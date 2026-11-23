#!/bin/sh
# Mac mini: score the seed2-nohip log with copies of the existing scripts, and run nohip_extra.py on it and on the
# morning seed2 log. Read-only on the logs; outputs stay in this folder.
set -u
EM="$HOME/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122"
D="$EM/robot-logs-20261123/seed2-nohip"
PY="$HOME/.venvs/flight-sim/bin/python"
PYD="$HOME/.venvs/microduck-dyn/bin/python"
LOG="$D/duck_wired_log_app1123-nohip-165437.jsonl"
OUTF="$D/duck_wired_app1123-nohip-165437.out"
M="$EM/robot-logs-20261123/seed2"
cd "$D" || exit 1
export PYTHONPATH="$EM/fall-anatomy-20261123:$EM"
echo "start $(date)" > "$D/heartbeat.txt"
"$PY" s1_trial.py "$LOG" "$OUTF" > "$D/run.log" 2>&1; echo "s1_trial $?" >> "$D/heartbeat.txt"
"$PY" stops.py "$LOG" >> "$D/run.log" 2>&1; echo "stops $?" >> "$D/heartbeat.txt"
"$PY" modes.py "$LOG" > "$D/modes.txt" 2>&1; echo "modes $?" >> "$D/heartbeat.txt"
"$PY" nohip_extra.py "$LOG" "$OUTF" "$D/extra_nohip.json" > "$D/extra_nohip.txt" 2>&1; echo "extra_nohip $?" >> "$D/heartbeat.txt"
"$PY" nohip_extra.py "$M/log_trim.jsonl" "$M/duck_wired_ckbw-s1-cur-s2.out" "$D/extra_seed2am.json" > "$D/extra_seed2am.txt" 2>&1; echo "extra_seed2am $?" >> "$D/heartbeat.txt"
cd "$HOME/code/robotics/microduck-sim/guide/firmware/mac/play-locate-20261112" || exit 1
"$PYD" stance_profile.py --out "$D/stance_nohip.json" "$LOG" > "$D/stance_nohip.txt" 2>&1; echo "stance $? DONE" >> "$D/heartbeat.txt"
