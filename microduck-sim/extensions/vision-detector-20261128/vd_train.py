#!/usr/bin/env python3
"""V1: distil the teachers into a small YOLO11 detector on the Mac mini, export ONNX, box every frame.

    python vd_train.py --arm n|s --teachers out/teachers.jsonl --run out/v1_<arm> [--epochs 60] [--device mps]

Pseudo-labels, training-split frames only (frames.json split=train; test sessions are never read):
  ball    dr >= 0.50 and yoloe >= 0.30 on the same ball (IoU > 0.3), box = dr's; or a hand-checked label from
          data/trainfix.json when present
  empty   no dr, yoloe or coco box >= 0.10 and no colour blob
  dropped everything else (one teacher alone, or medium scores): not shown to the student
Validation split: session seepick_1112m (a training-split session) for epoch choice and the deployment threshold;
the V0 test set is scored once afterwards by vd_score.py.
Training: Ultralytics defaults with augmentation on, imgsz 640 (rect batches keep 640x360 frames unpadded),
hsv_v 0.6 and hsv_s 0.8 for lighting (R3), fliplr 0.5, mosaic default. Pretrained COCO weights yolo11<arm>.pt.
Writes <run>/status.json after each epoch (Ultralytics callback) and DONE/FAILED at the end; exports
<run>/student_<arm>.onnx at 384x640 and boxes all frames into <run>/boxes.jsonl (format of vd_teachers.py, key
"student_<arm>").
"""
import argparse
import json
import os
import shutil
import time
import traceback
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
VAL_SESSION = "seepick_1112m"


def iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    i = ix * iy
    return i / (aw * ah + bw * bh - i + 1e-9)


def pseudo_label(r, fix):
    if r["file"] in fix:
        return fix[r["file"]]
    dr = [b for b in r.get("dr") or [] if b["score"] >= 0.50]
    ye = [b for b in r.get("yoloe") or [] if b["score"] >= 0.30]
    balls = [d["bbox"] for d in dr if any(iou(d["bbox"], y["bbox"]) > 0.3 for y in ye)]
    if balls:
        return balls
    anything = any(b["score"] >= 0.10 for d in ("dr", "yoloe", "coco") for b in r.get(d) or []) or r.get("colour")
    return None if anything else []


def status(path, **kw):
    kw["updated"] = time.strftime("%Y-%m-%d %H:%M:%S")
    with open(path + ".tmp", "w") as f:
        json.dump(kw, f)
    os.replace(path + ".tmp", path)


def build_dataset(teachers, root):
    import cv2
    fixp = os.path.join(HERE, "data", "trainfix.json")
    fix = json.load(open(fixp)) if os.path.exists(fixp) else {}
    counts = {"train_ball": 0, "train_empty": 0, "val_ball": 0, "val_empty": 0, "dropped": 0}
    for sub in ("images/train", "images/val", "labels/train", "labels/val"):
        os.makedirs(os.path.join(root, sub), exist_ok=True)
    # split comes from the current frames.json (teacher rows carry the split of the day they were written)
    split = {f["file"]: f["split"] for f in json.load(open(os.path.join(HERE, "data", "frames.json")))}
    seen = set()
    for line in open(teachers):
        r = json.loads(line)
        if split.get(r["file"]) != "train":
            continue
        file = r["file"]
        if file in seen or not all(isinstance(r.get(k), list) for k in ("dr", "yoloe", "coco")) or "colour" not in r:
            raise ValueError(f"Duplicate or incomplete teacher prediction for {file}")
        seen.add(file)
        lab = pseudo_label(r, fix)
        if lab is None:
            counts["dropped"] += 1
            continue
        part = "val" if r["session"] == VAL_SESSION else "train"
        counts[f"{part}_{'ball' if lab else 'empty'}"] += 1
        name = r["session"] + "_" + os.path.splitext(os.path.basename(r["file"]))[0]
        dst = os.path.join(root, "images", part, name + ".jpg")
        if not os.path.exists(dst):
            shutil.copy(os.path.join(HERE, r["file"]), dst)
        h, w = r["shape"]
        with open(os.path.join(root, "labels", part, name + ".txt"), "w") as f:
            for x, y, bw, bh in lab:
                f.write(f"0 {(x + bw / 2) / w:.6f} {(y + bh / 2) / h:.6f} {bw / w:.6f} {bh / h:.6f}\n")
    missing = {file for file, part in split.items() if part == "train"} - seen
    if missing:
        raise ValueError(f"Missing {len(missing)} training-frame teacher predictions, e.g. {min(missing)}")
    with open(os.path.join(root, "data.yaml"), "w") as f:
        f.write(f"path: {root}\ntrain: images/train\nval: images/val\nnames:\n  0: orange ball\n")
    return counts



def score_export(exported, arm, run):
    from ultralytics import YOLO
    detector = YOLO(exported, task="detect")
    import cv2
    key = f"student_{arm}"
    with open(os.path.join(run, "boxes.jsonl.tmp"), "w") as out:
        for fr in json.load(open(os.path.join(HERE, "data", "frames.json"))):
            img = cv2.imread(os.path.join(HERE, fr["file"]))
            if img is None:
                raise ValueError(f"Unreadable frame: {fr['file']}")
            res = detector.predict(img, imgsz=(384, 640), rect=False, conf=0.01, device="cpu", verbose=False)[0]
            boxes = [dict(bbox=[int(round(x1)), int(round(y1)), int(round(x2 - x1)), int(round(y2 - y1))],
                          score=round(float(s), 4))
                     for (x1, y1, x2, y2), s in zip(res.boxes.xyxy.tolist(), res.boxes.conf.tolist())][:20]
            out.write(json.dumps(dict(file=fr["file"], **{key: boxes})) + "\n")
    os.replace(os.path.join(run, "boxes.jsonl.tmp"), os.path.join(run, "boxes.jsonl"))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", choices=("n", "s"), required=True)
    source = ap.add_mutually_exclusive_group(required=True)
    source.add_argument("--teachers")
    source.add_argument("--score-onnx", help="Score an existing exported student without training")
    ap.add_argument("--run", required=True)
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--device", default="mps")
    a = ap.parse_args()
    run = os.path.abspath(os.path.join(HERE, a.run))
    os.makedirs(run, exist_ok=True)
    st = os.path.join(run, "status.json")
    try:
        if a.score_onnx:
            score_export(os.path.abspath(a.score_onnx), a.arm, run)
            status(st, state="DONE", scored_onnx=os.path.abspath(a.score_onnx))
            return
        from ultralytics import YOLO
        dataset = tempfile.mkdtemp(prefix="dataset-", dir=run)
        counts = build_dataset(os.path.join(HERE, a.teachers), dataset)
        status(st, state="dataset", counts=counts)
        model = YOLO(f"yolo11{a.arm}.pt")
        model.add_callback("on_fit_epoch_end", lambda tr: status(
            st, state="training", epoch=tr.epoch + 1, epochs=a.epochs, counts=counts,
            metrics={k: round(float(v), 4) for k, v in (tr.metrics or {}).items()}))
        model.train(data=os.path.join(dataset, "data.yaml"), epochs=a.epochs, imgsz=640, rect=True,
                    batch=16, device=a.device, project=run, name="train", exist_ok=True, seed=0,
                    hsv_v=0.6, hsv_s=0.8, fliplr=0.5, patience=20, workers=4, plots=False)
        best = os.path.join(run, "train", "weights", "best.pt")
        m = YOLO(best)
        onnx = m.export(format="onnx", imgsz=(384, 640), opset=12, simplify=True, dynamic=False)
        exported = shutil.copy(onnx, os.path.join(run, f"student_{a.arm}.onnx"))
        score_export(exported, a.arm, run)
        status(st, state="DONE", counts=counts, best=best)
    except Exception:
        status(st, state="FAILED", error=traceback.format_exc()[-2000:])
        raise


if __name__ == "__main__":
    main()
