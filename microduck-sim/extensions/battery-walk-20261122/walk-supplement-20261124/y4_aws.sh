#!/bin/bash
# Stage Y4 on one AWS instance (aws_bw.py launch --cmd 'bash y4/y4_aws.sh'): the Mac mini chain's cells (y4_chain.sh,
# bw-y4-1) with the same seeds and flags, no sim lock, seeds run as parallel processes, one per vCPU. Working directory:
# the unpacked microduck_rl-walkstep repo, with y4/ (scripts, out/stretches.json, out/replays, models-rcn030) placed by
# --repo-asset. Writes $OUT/cells/<run>/<cell>/cell.json, $OUT/heartbeat.json, and the combine's y4_replay.json/.txt.
set -u
R=$(pwd)
Y=$R/y4
RUN=${RUN:-bw-y4-aws-1}
PY=$(command -v python)
N=$(nproc)
# brain_sim_check imports walk_wired, which needs pyserial: the project's `cmu` extra (pyproject.toml, uv.lock 3.5),
# which the instance setup does not sync. Attempt 1 (20:18) failed every seed on `import serial`.
# uv lives at /opt/uv/uv (aws_boot.sh), not on PATH; the venv has no pip (attempt 2, 20:24).
/opt/uv/uv pip install --python "$PY" "pyserial==3.5"
"$PY" -c "import serial, onnxruntime, mujoco" || { echo "imports failed"; exit 5; }
export Y4_FK_XML=$R/src/mjlab_microduck/robot/microduck/robot_groundcontact.xml
CELLS="1701_s1 1713_s1 1718_s1 1718_s3 1718_s4 1718_s2"   # longest first
TOTAL=6
START=$(date +%Y-%m-%dT%H:%M:%S%z)
mkdir -p $OUT/logs
IDX=0
LAST=-
hb() { $PY $Y/y4_hb.py $OUT/heartbeat.json $IDX $TOTAL "$1" $START "$2" "$3" "$4" "${5:-}"; }
echo "$(date +%FT%T) START $RUN, $N vCPUs, python $PY"
hb start - RUNNING "started, $N workers"
for c in $CELLS; do
  IDX=$((IDX + 1))
  hb $c $LAST RUNNING "cell $IDX of $TOTAL"
  $PY $Y/y4_cell.py --bsc $R/cmu/mac/brain_sim_check.py --run-name $RUN --cell $c --stretches $Y/out/stretches.json \
    --models $Y/models-rcn030 --seeds 0-15 --workers $N --out $OUT/cells --python $PY > $OUT/logs/$c.log 2>&1
  LAST=$?
  echo "$(date +%FT%T) cell $IDX $c exit $LAST"
  if [ $LAST -ne 0 ]; then hb $c $LAST RUNNING "cell $IDX exit $LAST" "$c exit $LAST"; fi
done
$PY $Y/y4_combine.py --cells $OUT/cells/$RUN --stretches $Y/out/stretches.json --out-json $OUT/y4_replay.json \
  --out-txt $OUT/y4_replay.txt > $OUT/logs/combine.log 2>&1
LAST=$?
if [ $LAST -eq 0 ]; then hb combine $LAST DONE "finished"; else hb combine $LAST FAILED "combine failed"; fi
echo "$(date +%FT%T) DONE combine exit $LAST"
exit $LAST
