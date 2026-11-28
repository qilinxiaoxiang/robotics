#!/bin/zsh
# V1 on the Mac mini: train arm n, then arm s, detached; each writes out/v1_<arm>/status.json (DONE/FAILED).
# usage (from the MacBook): ssh mac-mini 'zsh ~/code/vision-detector-20261128/vd_v1.sh'
cd ~/code/vision-detector-20261128 || exit 1
UV="uv run -q --with numpy --with opencv-python-headless --with onnx --with onnxslim --with onnxruntime --with ultralytics"
nohup nice -n 10 sh -c "$UV python vd_train.py --arm n --teachers out/teachers.jsonl --run out/v1_n; \
  $UV python vd_train.py --arm s --teachers out/teachers.jsonl --run out/v1_s" > out/v1.log 2>&1 < /dev/null &
echo "started $!"
