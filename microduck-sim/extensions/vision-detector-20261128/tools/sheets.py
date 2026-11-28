#!/usr/bin/env python3
"""Contact sheets for hand-checking test frames: each tile is a frame with every teacher proposal drawn and numbered.

    python3 tools/sheets.py --boxes out/teachers.jsonl --split test --out out/sheets [--per 24] [--step 1]

Proposals: union of dr >= 0.05, yoloe >= 0.05, coco >= 0.05 and the colour blob, merged when IoU > 0.3. Each tile
shows the frame at 320x180 with proposal numbers; a side crop (x4) of the top proposals helps judge 8 px balls.
Writes out/sheets/proposals.json ({file: [[x,y,w,h], ...]}) so labels can be given as proposal numbers.
"""
import argparse
import json
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
COL = {"dr": (0, 0, 255), "yoloe": (0, 200, 0), "coco": (255, 0, 0), "colour": (0, 200, 255)}


def iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    i = ix * iy
    return i / (aw * ah + bw * bh - i + 1e-9)


def proposals(r, floor=0.05):
    cand = []
    for d in ("dr", "yoloe", "coco"):
        for b in r.get(d) or []:
            if b["score"] >= floor:
                cand.append((b["score"], d, b["bbox"]))
    if r.get("colour"):
        cand.append((0.5, "colour", r["colour"]["bbox"]))
    cand.sort(key=lambda c: -c[0])
    merged = []
    for s, d, b in cand:
        for m in merged:
            if iou(m["bbox"], b) > 0.3:
                m["src"][d] = max(m["src"].get(d, 0), s)
                break
        else:
            merged.append(dict(bbox=b, src={d: s}))
    return merged[:6]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--boxes", required=True)
    ap.add_argument("--split", default="test")
    ap.add_argument("--out", required=True)
    ap.add_argument("--per", type=int, default=24)
    ap.add_argument("--step", type=int, default=1)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rows = [json.loads(l) for l in open(a.boxes)]
    rows = [r for r in rows if r.get("split") == a.split][::a.step]
    props = {}
    tiles = []
    for k, r in enumerate(rows):
        img = cv2.imread(os.path.join(HERE, r["file"]))
        ps = proposals(r)
        props[r["file"]] = [p["bbox"] for p in ps]
        big = img.copy()
        for j, p in enumerate(ps):
            x, y, w, h = p["bbox"]
            c = COL[max(p["src"], key=p["src"].get)]
            cv2.rectangle(big, (x - 2, y - 2), (x + w + 2, y + h + 2), c, 2)
            cv2.putText(big, str(j), (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2)
        tile = cv2.resize(big, (480, 270))
        crops = []
        for j, p in enumerate(ps[:3]):
            x, y, w, h = p["bbox"]
            cx, cy = x + w // 2, y + h // 2
            x0, y0 = max(0, cx - 24), max(0, cy - 24)
            cr = img[y0:y0 + 48, x0:x0 + 48]
            cr = cv2.resize(cr, (90, 90), interpolation=cv2.INTER_NEAREST) if cr.size else np.zeros((90, 90, 3), np.uint8)
            cv2.putText(cr, str(j), (2, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            crops.append(cr)
        while len(crops) < 3:
            crops.append(np.zeros((90, 90, 3), np.uint8))
        side = np.vstack(crops)
        tile = np.hstack([tile, side])
        cv2.putText(tile, f"{k}", (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        tiles.append(tile)
    for s in range(0, len(tiles), a.per):
        grp = tiles[s:s + a.per]
        while len(grp) % 4:
            grp.append(np.zeros_like(tiles[0]))
        sheet = np.vstack([np.hstack(grp[i:i + 4]) for i in range(0, len(grp), 4)])
        cv2.imwrite(os.path.join(a.out, f"sheet_{a.split}_{s // a.per:03d}.jpg"), sheet, [cv2.IMWRITE_JPEG_QUALITY, 85])
    json.dump(dict(order=[r["file"] for r in rows], proposals=props), open(os.path.join(a.out, "proposals.json"), "w"))
    print(len(rows), "frames,", (len(tiles) + a.per - 1) // a.per, "sheets")


if __name__ == "__main__":
    main()
