#!/bin/bash
# Stage T1 exam on one AWS instance (aws_bw.py launch --cmd 'bash y4/t1_exam.sh full|long'). Same cell runner, seeds
# and flags as Y4 (y4_aws.sh, bw-y4-aws-3): y4_cell.py per cell, 16 seeds, one process per vCPU, the ONNX in
# y4/models-rcn030/walk61.onnx and stand61.onnx (the launch line fills both slots with the policy under exam).
#   full: the five Y4 replay cells (1701_s1, 1718_s1..s4; 1713_s1 is not part of this exam) and the long set
#   long: the long set only (rcn030's five Y4 cells exist in bw-y4-aws-3)
# Long set: y4/long/stretches.json and replays (t1_long_prep.py). Then t1_summary.py writes $OUT/t1_summary.json, the
# compact per-seed file t1_compare.py reads, so no tick log has to come back intact. Heartbeat: $OUT/heartbeat.json.
# Working directory: the unpacked microduck_rl-walkstep repo with y4/ placed by --repo-asset (t1_exam_assets.args).
set -u
MODE=${1:-full}
R=$(pwd)
Y=$R/y4
RUN=${RUN:-bw-t1-exam-x}
PY=$(command -v python)
N=$(nproc)
# brain_sim_check imports walk_wired, which needs pyserial (y4_aws.sh attempts 1 and 2); uv is at /opt/uv/uv.
/opt/uv/uv pip install --python "$PY" "pyserial==3.5"
"$PY" -c "import serial, onnxruntime, mujoco" || { echo "imports failed"; exit 5; }
export Y4_FK_XML=$R/src/mjlab_microduck/robot/microduck/robot_groundcontact.xml
LONG="long_b02_x2 long_f15 long_f12 long_f10 long_b04_10 long_f08 long_b04_08 long_f05 long_b04_05 long_tl05 long_tr05"
case $MODE in
  full) Y4CELLS="1701_s1 1718_s1 1718_s3 1718_s4 1718_s2" ;;   # longest first, as y4_aws.sh
  long) Y4CELLS="" ;;
  *) echo "mode must be full or long"; exit 2 ;;
esac
set -- $Y4CELLS $LONG
TOTAL=$(( $# + 1 ))
START=$(date +%Y-%m-%dT%H:%M:%S%z)
mkdir -p $OUT/logs
IDX=0
LAST=-
FAILED=""
hb() { $PY $Y/y4_hb.py $OUT/heartbeat.json $IDX $TOTAL "$1" $START "$2" "$3" "$4" "${5:-}"; }
echo "$(date +%FT%T) START $RUN mode $MODE, $N vCPUs, python $PY, models $(sha256sum $Y/models-rcn030/walk61.onnx $Y/models-rcn030/stand61.onnx | cut -c1-16 | tr '\n' ' ')"
hb start - RUNNING "started, $N workers, mode $MODE"
for c in "$@"; do
  IDX=$((IDX + 1))
  case $c in long_*) ST=$Y/long/stretches.json ;; *) ST=$Y/out/stretches.json ;; esac
  hb $c $LAST RUNNING "cell $IDX of $TOTAL"
  $PY $Y/y4_cell.py --bsc $R/cmu/mac/brain_sim_check.py --run-name $RUN --cell $c --stretches $ST \
    --models $Y/models-rcn030 --seeds 0-15 --workers $N --out $OUT/cells --python $PY > $OUT/logs/$c.log 2>&1
  LAST=$?
  echo "$(date +%FT%T) cell $IDX $c exit $LAST"
  if [ $LAST -ne 0 ]; then FAILED="$FAILED $c"; hb $c $LAST RUNNING "cell $IDX exit $LAST" "$c exit $LAST"; fi
done
IDX=$TOTAL
hb summary $LAST RUNNING "summary"
$PY $Y/t1_summary.py --cells $OUT/cells/$RUN --stretches $Y/out/stretches.json --stretches $Y/long/stretches.json \
  --out $OUT/t1_summary.json --workers $N > $OUT/logs/summary.log 2>&1
LAST=$?
if [ $LAST -eq 0 ]; then hb summary $LAST DONE "finished; failed cells:${FAILED:- none}"; else hb summary $LAST FAILED "summary failed"; fi
echo "$(date +%FT%T) DONE summary exit $LAST; failed cells:${FAILED:- none}"
exit $LAST
