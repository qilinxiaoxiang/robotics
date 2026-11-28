#!/usr/bin/env python3
"""The fetch's foot filter (approach.foot_green_share >= FOOT_GREEN_SHARE) on the V0 test set and the training split.

    uv run --with numpy --with opencv-python-headless python tools/foot_filter_check.py

Every YOLOE box >= its deployed threshold (0.10) on a blind-labelled test frame is sorted into: on the labelled ball
(vd_score.hits), or not (a false box). Reports, per class, how many the filter drops, and the recall and false-box
count of YOLOE with and without the filter (one box per frame: the best surviving box, as approach.py takes it).
Training-split frames have no labels: there it reports how many boxes over 60 px (all sampled ones were feet) the
filter drops. Writes out/foot_filter_check.json.
"""
import json
import os
import sys

import cv2

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "guide", "firmware", "mac"))
import approach  # noqa: E402
from vd_score import hits  # noqa: E402

CONF = 0.10


def main():
    teachers = {}
    for line in open(os.path.join(HERE, "out", "mini", "teachers.jsonl")):
        r = json.loads(line)
        teachers[r["file"]] = r
    test = json.load(open(os.path.join(HERE, "data", "testset.json")))
    out = dict(threshold=CONF, share=approach.FOOT_GREEN_SHARE, hsv=approach.FOOT_GREEN_HSV,
               ball_boxes=0, ball_boxes_dropped=0, false_boxes=0, false_boxes_dropped=0,
               recall_before=[0, 0], recall_after=[0, 0], false_frames_before=0, false_frames_after=0, dropped_ball=[])
    for row in test:
        r = teachers.get(row["file"])
        if r is None or row["expect"] == "found_or_none":
            continue
        img = cv2.imread(os.path.join(HERE, row["file"]))
        boxes = sorted([b for b in r.get("yoloe") or [] if b["score"] >= CONF], key=lambda b: -b["score"])
        kept = []
        for b in boxes:
            share = approach.foot_green_share(img, b["bbox"])
            on_ball = row["ball"] is not None and hits(b["bbox"], row["ball"])
            key = "ball_boxes" if on_ball else "false_boxes"
            out[key] += 1
            if share >= approach.FOOT_GREEN_SHARE:
                out[key + "_dropped"] += 1
                if on_ball:
                    out["dropped_ball"].append([row["file"], b["bbox"], round(share, 3)])
            else:
                kept.append(b)
        for name, bs in (("before", boxes), ("after", kept)):
            best = bs[0] if bs else None
            if row["ball"] is not None:
                out[f"recall_{name}"][1] += 1
                out[f"recall_{name}"][0] += bool(best and hits(best["bbox"], row["ball"]))
            elif best:
                out[f"false_frames_{name}"] += 1
    big = dict(boxes=0, dropped=0)
    for r in teachers.values():
        if r["split"] != "train":
            continue
        bs = [b for b in r.get("yoloe") or [] if b["score"] >= CONF and max(b["bbox"][2:]) > 60]
        if not bs:
            continue
        img = cv2.imread(os.path.join(HERE, r["file"]))
        for b in bs:
            big["boxes"] += 1
            big["dropped"] += approach.foot_green_share(img, b["bbox"]) >= approach.FOOT_GREEN_SHARE
    out["train_boxes_over_60px"] = big
    json.dump(out, open(os.path.join(HERE, "out", "foot_filter_check.json"), "w"), indent=1)
    print(json.dumps({k: v for k, v in out.items() if k != "dropped_ball"}, indent=1))
    print("ball boxes dropped:", out["dropped_ball"])


if __name__ == "__main__":
    main()
