#!/usr/bin/env python3
"""Recompute the foot-pad colour fraction (pad HSV measured on snap0: H 42-46, S 55-59, V 180-220) and build sheets.

usage: pad_and_sheets.py OUT_DIR THRESH
Writes OUT_DIR/results_pad.json, OUT_DIR/sheets/foot_NN.jpg (frames with pad_frac >= THRESH) and
OUT_DIR/sheets/border_NN.jpg (0.0005 <= pad_frac < THRESH, to check the colour test).
"""
import json
import os
import sys

import cv2
import numpy as np

out, th = sys.argv[1], float(sys.argv[2])
r = json.load(open(os.path.join(out, "results.json")))
for x in r:
    if "skip" in x:
        continue
    hsv = cv2.cvtColor(cv2.imread(x["file"]), cv2.COLOR_BGR2HSV)
    pad = cv2.inRange(hsv, (32, 35, 120), (56, 255, 255))
    pad = cv2.morphologyEx(pad, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    x["pad_frac"] = float((pad > 0).mean())
json.dump(r, open(os.path.join(out, "results_pad.json"), "w"), indent=1)
os.makedirs(os.path.join(out, "sheets"), exist_ok=True)


def sheets(sel, name):
    paths = []
    for k in range(0, len(sel), 24):
        tiles = []
        for x in sel[k:k + 24]:
            a = cv2.imread(x["annot"])
            a = cv2.resize(a, (320, 180))
            cv2.putText(a, "#%d %.3f" % (x["i"], x["pad_frac"]), (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
            tiles.append(a)
        while len(tiles) % 4:
            tiles.append(np.zeros((180, 320, 3), np.uint8))
        rows = [np.hstack(tiles[j:j + 4]) for j in range(0, len(tiles), 4)]
        p = os.path.join(out, "sheets", "%s_%02d.jpg" % (name, k // 24))
        cv2.imwrite(p, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 88])
        paths.append(p)
    return paths


ok = [x for x in r if "skip" not in x]
foot = [x for x in ok if x["pad_frac"] >= th]
border = [x for x in ok if 0.0005 <= x["pad_frac"] < th]
print("frames", len(ok), "foot", len(foot), "border", len(border))
print("\n".join(sheets(foot, "foot") + sheets(border, "border")))
