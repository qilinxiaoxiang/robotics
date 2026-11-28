#!/usr/bin/env python3
"""V0/V1 teacher pass: run every reference detector on every robot frame and keep all boxes down to a low floor.

    python vd_teachers.py --frames data/frames.json --out out/teachers.jsonl --mac DIR --models DIR [--threads 4]

frames.json: [{"file": path relative to this folder, "session": name, "day": YYYY-MM-DD}]
Detectors: dr (David's YOLO-World M DR, prompt "orange ball"), yoloe (learned_target.onnx, YOLOE-11s,
"small orange ball"), colour (orange_target.detect with approach.py's 2026-11-27 HSV defaults) and coco
(pretrained yolo11n.pt, class 32 sports ball, no training). One JSON line per frame; resumes after the last
frame already written, so a restarted job does not redo work. Writes out/teachers.status.json after every
200 frames (done, total, last update, per-detector mean ms) and DONE/FAILED at the end.
"""
import argparse
import json
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
HSV_LO, HSV_HI, COLOUR_MIN_AREA = (170, 60, 80), (22, 255, 255), 60
FLOOR = 0.01


def status(path, **kw):
    kw["updated"] = time.strftime("%Y-%m-%d %H:%M:%S")
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(kw, f)
    os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--mac", required=True, help="folder holding learned_target.py and orange_target.py")
    ap.add_argument("--models", required=True, help="folder holding dr.onnx and learned_target.onnx")
    ap.add_argument("--threads", type=int, default=4)
    a = ap.parse_args()
    st_path = os.path.splitext(a.out)[0] + ".status.json"
    sys.path.insert(0, a.mac)
    import cv2
    import learned_target as L
    import orange_target
    from ultralytics import YOLO

    frames = json.load(open(os.path.join(HERE, a.frames)))
    expected = {frame["file"] for frame in frames}
    done = set()
    if os.path.exists(a.out):
        for line in open(a.out):
            row = json.loads(line)
            if row["file"] in expected:
                if row["file"] in done or not all(key in row for key in ("dr", "yoloe", "coco", "colour")):
                    raise ValueError(f"Duplicate or incomplete teacher output: {row['file']}")
                done.add(row["file"])
    models = {"dr": (L.load(os.path.join(a.models, "dr.onnx"), a.threads), ("orange ball",)),
              "yoloe": (L.load(os.path.join(a.models, "learned_target.onnx"), a.threads), ("small orange ball",))}
    coco = YOLO("yolo11n.pt")
    ms = {k: [] for k in ("dr", "yoloe", "coco")}
    t_start = time.time()
    try:
        with open(a.out, "a") as out:
            for i, fr in enumerate(frames):
                if fr["file"] in done:
                    continue
                img = cv2.imread(os.path.join(HERE, fr["file"]))
                if img is None:
                    raise ValueError(f"Unreadable frame: {fr['file']}")
                row = dict(fr, shape=list(img.shape[:2]))
                c = orange_target.detect(img, HSV_LO, HSV_HI, COLOUR_MIN_AREA)
                row["colour"] = None if c is None else dict(bbox=[int(v) for v in c["bbox"]], area=int(c["area"]))
                for n, (m, prompts) in models.items():
                    t0 = time.perf_counter()
                    raw = m.infer(img)
                    ms[n].append(1000 * (time.perf_counter() - t0))
                    cands = L.candidates(img, m, FLOOR, prompts, raw=raw)
                    row[n] = [dict(bbox=[int(v) for v in k["bbox"]], score=round(float(k["score"]), 4)) for k in cands[:20]]
                t0 = time.perf_counter()
                r = coco.predict(img, imgsz=640, conf=FLOOR, classes=[32], verbose=False)[0]
                ms["coco"].append(1000 * (time.perf_counter() - t0))
                row["coco"] = [dict(bbox=[int(round(x1)), int(round(y1)), int(round(x2 - x1)), int(round(y2 - y1))],
                                    score=round(float(s), 4))
                               for (x1, y1, x2, y2), s in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist())][:20]
                out.write(json.dumps(row) + "\n")
                out.flush()
                done.add(fr["file"])
                if len(done) % 200 == 0:
                    status(st_path, state="running", done=len(done), total=len(frames), started=t_start,
                           mean_ms={k: round(sum(v) / len(v), 1) for k, v in ms.items() if v})
        status(st_path, state="DONE", done=len(done), total=len(frames), started=t_start,
               mean_ms={k: round(sum(v) / len(v), 1) for k, v in ms.items() if v})
    except Exception:
        status(st_path, state="FAILED", done=len(done), total=len(frames), error=traceback.format_exc()[-2000:])
        raise


if __name__ == "__main__":
    main()
