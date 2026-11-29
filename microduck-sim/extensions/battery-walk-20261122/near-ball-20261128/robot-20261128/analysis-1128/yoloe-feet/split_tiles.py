#!/usr/bin/env python3
"""Cut 480x270 tiles out of the frames-local composite sheets and upscale each to 640x360.

usage: split_tiles.py OUT_TILE_DIR SHEET...
"""
import os
import sys

import cv2

out = sys.argv[1]
os.makedirs(out, exist_ok=True)
for f in sys.argv[2:]:
    im = cv2.imread(f)
    h, w = im.shape[:2]
    base = os.path.splitext(os.path.basename(f))[0]
    for r in range(h // 270):
        for c in range(w // 480):
            t = im[r * 270:(r + 1) * 270, c * 480:(c + 1) * 480]
            if t.std() < 3:      # empty filler tile
                continue
            cv2.imwrite(os.path.join(out, "%s_r%dc%d.png" % (base, r, c)), cv2.resize(t, (640, 360), interpolation=cv2.INTER_LINEAR))
print("ok")
