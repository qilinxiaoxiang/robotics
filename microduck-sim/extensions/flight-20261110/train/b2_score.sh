#!/bin/zsh
# Stage B2 of ../TRAIN-CONTRACT.json: the scoring job ON the Mac mini, detached, under the mirror's lock per chunk.
# Started by `python3 train/b2_score.py screen|final|chain` on the MacBook (push, then):
#   cd ~/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110
#   nohup zsh train/b2_score.sh <screen|final|chain> attempt=<1|2> [wait=<hours>] > /dev/null 2>&1 < /dev/null &
# Waits, without taking anything, while another job holds the mirror's lock (wait=<hours>, default 12), then runs
# b2_score.py _drive <step> --attempt <n>: each chunk is one python job under train/mini_lock.sh run; after the screen
# chunks the selection, after the final chunks the verdict. Heartbeat train/logs/b2_score_heartbeat<sfx>.txt, status
# train/logs/b2_score_status<sfx>.json (state RUNNING / DONE / FAILED), log train/logs/b2_score<sfx>.log (appended);
# <sfx> is empty for attempt 1 and _a<n> otherwise (b2_score.py ATTEMPTS). attempt= defaults to 2, as the .py.
FL=$HOME/code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110
PY=$HOME/.venvs/flight-sim/bin/python
LOCK=$HOME/.flight-mirror-sim.lock
WAIT_H=12
STEP=""
ATT=2
for a in "$@"; do case $a in wait=*) WAIT_H=${a#wait=};; attempt=*) ATT=${a#attempt=};; screen|final|chain) STEP=$a;; esac; done
SFX=""
[ "$ATT" != "1" ] && SFX="_a$ATT"
cd $FL || exit 2
mkdir -p train/logs
HBF=train/logs/b2_score_heartbeat$SFX.txt
LOGF=train/logs/b2_score$SFX.log
case $ATT in 1|2) ;; *) echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED: attempt=$ATT is not 1 or 2; nothing ran" >> $HBF; exit 2;; esac
if [ -z "$STEP" ]; then echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED: no step (screen, final or chain) given; nothing ran" >> $HBF; exit 2; fi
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
echo "$(date +%Y-%m-%dT%H:%M:%S) b2_score.sh pid $$ step $STEP attempt $ATT" >> $LOGF
$PY train/b2_score.py _drive $STEP --attempt $ATT >> $LOGF 2>&1
RC=$?
# a run that left no DONE or FAILED line of its own (the interpreter died) gets one here
tail -n +$((N0 + 1)) $HBF 2>/dev/null | grep -E "^[0-9T:-]+ (DONE|FAILED) $STEP" > /dev/null || echo "$(date +%Y-%m-%dT%H:%M:%S) FAILED $STEP exit $RC: $(grep -E 'Error|assert|REFUSED' $LOGF | tail -1 | cut -c1-300)" >> $HBF
exit $RC
