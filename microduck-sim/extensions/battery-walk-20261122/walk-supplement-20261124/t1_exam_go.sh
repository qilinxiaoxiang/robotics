#!/bin/bash
# Launch one exam of the walking supplement on AWS (stage T1 of TRAIN-CONTRACT.json; a real launch, about 0.4 USD).
# usage: bash walk-supplement-20261124/t1_exam_go.sh RUN MODE MARKET ONNX
#   RUN     bw-t1-exam-s1 | bw-t1-exam-s2 | bw-t1-exam-rcn030
#   MODE    full (five logged-command cells + the long set) | long (the long set only)
#   MARKET  on-demand | spot
#   ONNX    absolute path of the policy; it fills the walk and the stand slot
# The 33 shared files come from t1_exam_assets.args (written by t1_exam_lines.py). Read the result with t1_compare.py.
set -eu
RUN=${1:?run name}; MODE=${2:?full or long}; MARKET=${3:?on-demand or spot}; ONNX=${4:?policy onnx}
case "$RUN" in bw-t1-exam-*) ;; *) echo "run name must start with bw-t1-exam-"; exit 2 ;; esac
case "$MODE" in full|long) ;; *) echo "mode: full or long"; exit 2 ;; esac
[ -s "$ONNX" ] || { echo "policy not found: $ONNX"; exit 3; }
HERE=$(cd "$(dirname "$0")" && pwd)
read -r -a ASSETS < "$HERE/t1_exam_assets.args"
cd "$HERE/.."
exec python3 aws_bw.py launch --run "$RUN" --repo /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl-walkstep \
  --market "$MARKET" --types g4dn.2xlarge --dollars 0.8 --hours 1.0 --cmd "bash y4/t1_exam.sh $MODE" \
  "${ASSETS[@]}" --repo-asset "y4/models-rcn030/walk61.onnx=$ONNX" --repo-asset "y4/models-rcn030/stand61.onnx=$ONNX"
