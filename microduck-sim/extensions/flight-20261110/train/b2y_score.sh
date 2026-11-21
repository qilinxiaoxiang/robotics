#!/bin/zsh
# Stage B2Y of ../TRAIN-CONTRACT.json: the scoring job ON the Mac mini, detached, under the mirror's lock per chunk.
# Started by `python3 train/b2y_score.py chain` on the MacBook (push, then):
#   cd ~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110
#   nohup zsh train/b2y_score.sh chain [wait=<hours>] > /dev/null 2>&1 < /dev/null &
# Waits, without taking anything, while another job holds the mirror's lock (wait=<hours>, default 6), then runs
# b2y_score.py _drive: each chunk is one python job under train/mini_lock.sh run, then the verdict. Heartbeat
# train/logs/b2y_score_heartbeat.txt, status train/logs/b2y_score_status.json (state RUNNING / DONE / FAILED), log
# train/logs/b2y_score.log (appended).
FL=$HOME/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110
PY=$HOME/.venvs/flight-sim/bin/python
LOCK=$HOME/.flight-mirror-sim.lock
WAIT_H=6
STEP=""
for a in "$@"; do case $a in wait=*) WAIT_H=${a#wait=};; chain) STEP=$a;; esac; done
cd $FL || exit 2
mkdir -p train/logs
HBF=train/logs/b2y_score_heartbeat.txt
LOGF=train/logs/b2y_score.log
if [ -z "$STEP" ]; then echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED: no step (chain) given; nothing ran" >> $HBF; exit 2; fi
N0=0
[ -f $HBF ] && N0=$(wc -l < $HBF | tr -d ' ')
T0=$(date +%s)
NOTED=0
while h=$(cat $LOCK 2>/dev/null) && [ -n "$h" ] && kill -0 $h 2>/dev/null; do
  if [ $NOTED -eq 0 ]; then
    echo "$(date +%Y-%m-%dT%H:%M:%S) WAITING $STEP pid $$: the mirror's lock is held by pid $h; looking every 60 s for up to $WAIT_H h" >> $HBF
    NOTED=1
  fi
  if [ $(( $(date +%s) - T0 )) -ge $(( WAIT_H * 3600 )) ]; then
    echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED $STEP: the mirror's lock was still held by pid $h after $WAIT_H h; nothing ran" >> $HBF
    exit 3
  fi
  sleep 60
done
echo "$(date +%Y-%m-%dT%H:%M:%S) b2y_score.sh pid $$ step $STEP" >> $LOGF
$PY train/b2y_score.py _drive >> $LOGF 2>&1
RC=$?
# a run that left no DONE or FAILED line of its own (the interpreter died) gets one here
tail -n +$((N0 + 1)) $HBF 2>/dev/null | grep -E "^[0-9T:-]+ (DONE|FAILED) $STEP" > /dev/null || echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED $STEP exit $RC: $(grep -E 'Error|assert|REFUSED' $LOGF | tail -1 | cut -c1-300)" >> $HBF
exit $RC
