#!/usr/bin/env python3
"""Score detectors on the hand-checked test set. Reads only; prints and optionally writes a JSON summary.

    python3 vd_score.py --test data/testset.json --boxes out/teachers.jsonl [--boxes out/student_n.jsonl ...]
                        [--thr dr=0.25,yoloe=0.10,coco=0.25,colour=1] [--out out/score.json]

testset.json: [{"file", "session", "day", "ball": [x,y,w,h] or null, "expect": found|none|found_or_none, "look": low|mid|high|null}]
A box hits when its IoU with the ball is >= 0.1 or its centre lies inside the ball box (balls are 6-40 px, so IoU
alone is harsh at this size). Recall counts expect=found frames; false boxes count every box above the threshold
that misses the ball, on every frame (found_or_none frames add misses to neither side). Paired block bootstrap
(test frames of one session in the same 5 s window form a block; whole blocks are resampled, 2000 times, seed 0, so
near-identical neighbouring frames do not count as independent) gives each recall's 95 % interval, the paired
difference's 95 % interval and its half-width: the smallest difference the set resolves.
"""
import argparse
import json
import os
import random


def frame_time(f):
    try:
        return float(os.path.splitext(os.path.basename(f))[0])
    except ValueError:
        return None


def bursts(test_rows, block=5.0):
    """Indices of test_rows grouped into 5 s blocks of one session (frames without a time are their own block)."""
    groups = {}
    for i, r in enumerate(test_rows):
        t = frame_time(r["file"])
        key = (r["session"], int(t // block)) if t is not None else (r["session"], "f", i)
        groups.setdefault(key, []).append(i)
    return list(groups.values())

def iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    i = ix * iy
    return i / (aw * ah + bw * bh - i + 1e-9)


def hits(box, ball):
    cx, cy = box[0] + box[2] / 2, box[1] + box[3] / 2
    return iou(box, ball) >= 0.1 or (ball[0] <= cx <= ball[0] + ball[2] and ball[1] <= cy <= ball[1] + ball[3])


def boxes_of(row, det, thr):
    v = row.get(det)
    if det == "colour":
        return [] if v is None else [v["bbox"]]
    return [b["bbox"] for b in (v or []) if b["score"] >= thr]


def per_frame(test, rows, det, thr):
    out = []
    for t in test:
        r = rows.get(t["file"])
        if r is None or det not in r or (det != "colour" and not isinstance(r[det], list)):
            raise ValueError(f"Missing or invalid {det} prediction for {t['file']}")
        bs = boxes_of(r, det, thr)
        ball = t["ball"]
        found = ball is not None and any(hits(b, ball) for b in bs)
        fp = sum(1 for b in bs if ball is None or not hits(b, ball))
        out.append(dict(file=t["file"], session=t["session"], day=t["day"], expect=t["expect"], found=found, fp=fp,
                        neg=t["expect"] == "none", look=t.get("look")))
    return out


def summary(pf):
    pos = [p for p in pf if p["expect"] == "found"]
    neg = [p for p in pf if p["neg"]]
    return dict(positives=len(pos), recall=round(sum(p["found"] for p in pos) / max(1, len(pos)), 4),
                negatives=len(neg), fp_per_100_neg=round(100 * sum(p["fp"] for p in neg) / max(1, len(neg)), 2),
                fp_total=sum(p["fp"] for p in pf))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--test", required=True)
    ap.add_argument("--boxes", action="append", required=True)
    ap.add_argument("--thr", default="dr=0.25,yoloe=0.10,coco=0.25,colour=1")
    ap.add_argument("--out")
    a = ap.parse_args()
    test = json.load(open(a.test))
    rows = {}
    for path in a.boxes:
        for line in open(path):
            r = json.loads(line)
            file = r["file"]
            merged = rows.setdefault(file, {})
            for key, value in r.items():
                if key in merged and merged[key] != value:
                    raise ValueError(f"Conflicting predictions or metadata for {file}: {key}")
                merged[key] = value
    thr = {k: float(v) for k, v in (kv.split("=") for kv in a.thr.split(","))}
    dets = list(thr)
    if len({t["file"] for t in test}) != len(test):
        raise ValueError("Duplicate test frame")
    if not any(t["expect"] == "found" for t in test):
        raise ValueError("No required positives in the test set")
    pf = {d: per_frame(test, rows, d, thr[d]) for d in dets}
    res = {"thresholds": thr, "detectors": {}}
    days = sorted({t["day"] for t in test})
    for d in dets:
        s = summary(pf[d])
        s["by_day"] = {day: summary([p for p in pf[d] if p["day"] == day]) for day in days}
        res["detectors"][d] = s
    rng = random.Random(0)
    n = len(pf[dets[0]])
    groups = [g for g in bursts(pf[dets[0]]) if any(pf[dets[0]][i]["expect"] == "found" for i in g)]
    boot = {d: [] for d in dets}
    for _ in range(2000):
        pick = [rng.choice(groups) for _ in groups]
        idx = [i for g in pick for i in g if pf[dets[0]][i]["expect"] == "found"]
        for d in dets:
            boot[d].append(sum(pf[d][i]["found"] for i in idx) / max(1, len(idx)))
    for d in dets:
        v = sorted(boot[d])
        res["detectors"][d]["recall_ci95"] = [round(v[50], 4), round(v[1949], 4)]
    res["bursts_with_ball"] = len(groups)
    res["paired_difference"] = {}
    for i, d1 in enumerate(dets):
        for d2 in dets[i + 1:]:
            diff = sorted(x - y for x, y in zip(boot[d1], boot[d2]))
            res["paired_difference"][f"{d1}-{d2}"] = dict(ci95=[round(diff[50], 4), round(diff[1949], 4)],
                                                          half_width=round((diff[1949] - diff[50]) / 2, 4))
    res["frames_scored"] = n
    print(json.dumps(res, indent=1))
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
