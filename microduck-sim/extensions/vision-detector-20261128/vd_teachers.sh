#!/bin/zsh
# Mac mini: run vd_teachers.py detached (nohup, stdin /dev/null); heartbeat in out/teachers.status.json.
cd ~/code/vision-detector-20261128 || exit 1
nohup nice -n 10 /opt/homebrew/bin/uv run -q --with numpy --with opencv-python-headless --with onnxruntime --with ultralytics \
  python vd_teachers.py --frames data/frames.json --out out/teachers.jsonl --mac mac --models models --threads 4 \
  > out/teachers.log 2>&1 < /dev/null &
echo "pid $!"
