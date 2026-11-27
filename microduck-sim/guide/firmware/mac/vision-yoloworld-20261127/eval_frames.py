#!/usr/bin/env python3
"""Run the colour filter, YOLOE (learned_target.onnx) and David's YOLO-World DR (dr.onnx) on robot frames and dump
every box above a low floor, so thresholds can be read off afterwards (analyse.py).

    uv run --with numpy --with opencv-python-headless --with onnxruntime python eval_frames.py \
        --frames LIST.json --out raw.json [--threads 4] [--models yoloe,dr]

LIST.json: [{"file": abs path, "set": name, "ball": [x, y, w, h] or null, "expect": found|none|found_or_none|unlabelled}]
Boxes are kept down to score 0.01 and area 1 px; learned_target's MIN_AREA (16 px) and MAX_SIDE are applied in
analyse.py, so their effect is visible.
"""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import cv2  # noqa: E402
import learned_target as L  # noqa: E402
import orange_target  # noqa: E402

MODELS = {
    "yoloe": (L.MODEL, ("small orange ball",)),
    "dr": (os.path.expanduser("~/rt/models/dr.onnx"), ("orange ball",)),
}
HSV_LO, HSV_HI, COLOUR_MIN_AREA = (170, 60, 80), (22, 255, 255), 60   # approach.py defaults, 2026-11-27


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--models", default="yoloe,dr")
    ap.add_argument("--floor", type=float, default=0.01)
    a = ap.parse_args()
    frames = json.load(open(a.frames))
    names = a.models.split(",")
    models = {n: L.load(MODELS[n][0], a.threads) for n in names}
    out, times = [], {n: [] for n in names}
    for i, fr in enumerate(frames):
        img = cv2.imread(fr["file"])
        if img is None:
            print("unreadable", fr["file"], file=sys.stderr)
            continue
        row = dict(fr, shape=list(img.shape[:2]))
        c = orange_target.detect(img, HSV_LO, HSV_HI, COLOUR_MIN_AREA)
        row["colour"] = None if c is None else dict(bbox=list(c["bbox"]), area=c["area"])
        for n in names:
            t0 = time.perf_counter()
            raw = models[n].infer(img)
            times[n].append(time.perf_counter() - t0)
            cands = L.candidates(img, models[n], a.floor, MODELS[n][1], raw=raw)
            row[n] = [dict(bbox=list(k["bbox"]), score=round(k["score"], 4)) for k in cands[:20]]
        out.append(row)
        if i % 200 == 0:
            print(i, len(frames), {n: round(1000 * sum(v) / len(v)) for n, v in times.items() if v}, flush=True)
    timing = {n: dict(n=len(v), mean_ms=round(1000 * sum(v) / len(v), 1),
                      median_ms=round(1000 * sorted(v)[len(v) // 2], 1)) for n, v in times.items() if v}
    json.dump(dict(threads=a.threads, host=os.uname().nodename, timing=timing, frames=out), open(a.out, "w"))
    print(json.dumps(timing))


if __name__ == "__main__":
    main()
