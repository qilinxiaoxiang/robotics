"""Cut one brain-log slice per pick-map trial from the evening's full brain log (streamed line by line).
Window: from SLICE_BEFORE_S before the pick start to SLICE_AFTER_S after it (A7Z clock, the same clock as the
pick_map traces). usage: python cut_slices.py   -> slices/<stamp>.jsonl"""
import glob
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = "/Users/xiangzheng/duck-logs/a7z-20261128/brain_app1128-184133.jsonl"
PICK_FILES = "/Users/xiangzheng/duck-logs/a7z-20261128/pick-files"
SLICE_BEFORE_S, SLICE_AFTER_S = 12.0, 7.0

wins = {}
for fn in sorted(glob.glob(os.path.join(PICK_FILES, "pick_map_1128_*.jsonl"))):
    tag = os.path.basename(fn)[len("pick_map_1128_"):-len(".jsonl")]
    for line in open(fn):
        r = json.loads(line)
        if str(r.get("why", "")).startswith("pick map:"):
            wins["1128-" + tag] = (r["t"] - SLICE_BEFORE_S, r["t"] + SLICE_AFTER_S)
            break
os.makedirs(os.path.join(HERE, "slices"), exist_ok=True)
outs = {k: open(os.path.join(HERE, "slices", k + ".jsonl"), "w") for k in wins}
n = {k: 0 for k in wins}
lo, hi = min(a for a, _ in wins.values()), max(b for _, b in wins.values())
with open(LOG) as f:
    for line in f:
        try:
            t = json.loads(line).get("t")
        except Exception:
            continue
        if t is None or t < lo or t > hi:
            continue
        for k, (a, b) in wins.items():
            if a <= t <= b:
                outs[k].write(line)
                n[k] += 1
for k in outs:
    outs[k].close()
    print(k, n[k], "rows")
