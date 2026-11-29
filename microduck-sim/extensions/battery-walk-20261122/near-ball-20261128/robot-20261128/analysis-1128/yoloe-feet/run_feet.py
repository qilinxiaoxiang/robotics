#!/usr/bin/env python3
"""Run learned_target.detect and orange_target.detect (seepick orange range) on every frame, flag frames with a foot pad.

usage: run_feet.py MAC_DIR OUT_DIR IMAGE_OR_DIR...
Writes OUT_DIR/results.json and OUT_DIR/annot/<idx>.jpg (green = learned best box, thin orange = other learned
candidates >= 0.05, magenta = colour blob).
"""
import json
import os
import sys

import cv2
import numpy as np

mac, out = sys.argv[1], sys.argv[2]
sys.path.insert(0, mac)
import learned_target  # noqa: E402
import orange_target  # noqa: E402

LO, HI = (168, 60, 120), (22, 255, 255)   # seepick COLORS["orange"]
MIN_AREA = 60                              # approach.MIN_AREA

files = []
for a in sys.argv[3:]:
    if os.path.isdir(a):
        for root, _, fs in os.walk(a):
            files += [os.path.join(root, f) for f in sorted(fs) if f.lower().endswith((".jpg", ".png"))]
    else:
        files.append(a)
files = sorted(set(files))
os.makedirs(os.path.join(out, "annot"), exist_ok=True)
model = learned_target.load(None, 2)
res = []
for i, f in enumerate(files):
    img = cv2.imread(f)
    if img is None:
        continue
    h, w = img.shape[:2]
    rec = {"i": i, "file": f, "shape": [w, h]}
    if (w, h) != (640, 360):
        rec["skip"] = "not a 640x360 camera frame"
        res.append(rec)
        continue
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    pad = cv2.inRange(hsv, (25, 90, 130), (45, 255, 255))
    pad = cv2.morphologyEx(pad, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    rec["pad_frac"] = float((pad > 0).mean())
    allc = learned_target.candidates(img, model, 0.05, threads=2)
    hit = learned_target.detect(img, model, threads=2, cands=allc)
    rec["learned"] = None if hit is None else {"bbox": list(map(int, hit["bbox"])), "score": round(float(hit["score"]), 3)}
    rec["learned_cands"] = [{"bbox": list(map(int, c["bbox"])), "score": round(float(c["score"]), 3)} for c in allc]
    ot = orange_target.detect(img, LO, HI, MIN_AREA)
    rec["colour"] = None if ot is None else {"bbox": list(map(int, ot["bbox"])), "area": int(ot["area"])}
    a = img.copy()
    for c in allc:
        x, y, bw, bh = c["bbox"]
        cv2.rectangle(a, (x, y), (x + bw, y + bh), (0, 165, 255), 1)
    if ot is not None:
        x, y, bw, bh = ot["bbox"]
        cv2.rectangle(a, (x - 2, y - 2), (x + bw + 2, y + bh + 2), (255, 0, 255), 2)
        cv2.putText(a, "C", (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
    if hit is not None:
        x, y, bw, bh = hit["bbox"]
        cv2.rectangle(a, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
        cv2.putText(a, "L%.2f" % hit["score"], (x, min(h - 4, y + bh + 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
    cv2.putText(a, "#%d pad%.3f" % (i, rec["pad_frac"]), (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
    rec["annot"] = os.path.join(out, "annot", "%04d.jpg" % i)
    cv2.imwrite(rec["annot"], a, [cv2.IMWRITE_JPEG_QUALITY, 85])
    res.append(rec)
    if i % 100 == 0:
        print(i, len(files), flush=True)
json.dump(res, open(os.path.join(out, "results.json"), "w"), indent=1)
print("done", len(res))
