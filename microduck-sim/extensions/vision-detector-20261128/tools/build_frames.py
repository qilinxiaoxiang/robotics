#!/usr/bin/env python3
"""Write data/frames.json: every robot head-camera frame under data/robot-frames with its session and day.

Sessions held out for the V0 test set are marked split=test; the rest split=train. Day comes from the frame's
unix-time filename (seepick runs) or from the set's known date.
"""
import json
import os
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LT_DUPS = {f["file"] for f in json.load(open(os.path.join(HERE, "data", "robot-frames", "learned-target-1112",
            "labels.json")))["frames"] if "runner-20261030" in f.get("source", "")}   # copies of mind-1030 frames
TEST_SESSIONS = {"mind1030_tether1", "mind1030_see1", "mind1030_stage1", "seepick_1112f", "seepick_1112h", "seepick_1112i", "seepick_1112j", "learned-target-1112", "fetch1127"}
rows = []
root = os.path.join(HERE, "data", "robot-frames")
for dp, _, fns in os.walk(root):
    for fn in sorted(fns):
        if not fn.lower().endswith((".jpg", ".png")) or fn in ("lines.jpg", "looks.jpg") or "_und" in fn:
            continue   # processed images (line overlays, undistorted copies, montages) are not camera frames
        rel = os.path.relpath(os.path.join(dp, fn), HERE)
        parts = rel.split(os.sep)
        if "frames1112" in parts:
            session = parts[parts.index("frames1112") + 1]
            day = time.strftime("%Y-%m-%d", time.localtime(float(os.path.splitext(fn)[0])))
        elif "learned-target-1112" in parts:
            if fn in LT_DUPS:
                continue
            session, day = "learned-target-1112", "mixed"
        elif "mind-1030" in parts:
            session = "mind1030_" + parts[parts.index("mind-1030") + 1]
            day = time.strftime("%Y-%m-%d", time.localtime(float(os.path.splitext(fn)[0])))
        elif "fetch1127" in parts:
            session, day = "fetch1127", "2026-11-27"
        else:
            continue
        rows.append(dict(file=rel, session=session, day=day, split="test" if session in TEST_SESSIONS else "train"))
# no training frame within 60 s of a test-session frame (sessions of 11-12 follow each other by 38 s)
test_t = [float(os.path.splitext(os.path.basename(r["file"]))[0]) for r in rows
          if r["split"] == "test" and "frames1112" in r["file"]]
def near_test(r):
    if r["split"] != "train" or "frames1112" not in r["file"]:
        return False
    t = float(os.path.splitext(os.path.basename(r["file"]))[0])
    return any(abs(t - u) < 60 for u in test_t)
dropped = sum(near_test(r) for r in rows)
rows = [r for r in rows if not near_test(r)]
print("dropped", dropped, "train frames within 60 s of a test session")
json.dump(rows, open(os.path.join(HERE, "data", "frames.json"), "w"), indent=0)
from collections import Counter
print(len(rows), Counter((r["session"], r["split"], r["day"]) for r in rows))
