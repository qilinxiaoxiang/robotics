#!/usr/bin/env python3
"""Blind labelling sheets for the V0 test set: no detector boxes, only the colour-filter hint and a grid.

    python3 tools/blind_sheets.py --out out/blind            # writes sheets + out/blind/order.json
    python3 tools/blind_sheets.py --refine labels_raw.json   # writes data/testset.json from eye labels

Test frames (frames.json split=test) are subsampled to at least 0.5 s apart within a session (2 per second).
Each tile is the full 640x360 frame with a 40 px grid (labels every 80 px) and the colour filter's blob as a thin
dashed yellow outline (a hint; it also boxes things that are not the ball). Tiles are numbered; 4 tiles per sheet.
labels_raw.json: {"<tile number>": {"c": [x, y] or null, "expect": found|none|found_or_none, "look": low|mid|high}}
--refine turns each eye centre into a box: orange pixels (loose HSV) connected to the pixel nearest the centre
within 20 px; if none, a 12 px box at the centre. Provenance "eye centre + colour refine" or "eye centre only".
"""
import argparse
import json
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
import sys
sys.path.insert(0, os.path.join(HERE, "..", "..", "guide", "firmware", "mac"))
import orange_target  # noqa: E402

HSV_LO, HSV_HI, MIN_AREA = (170, 60, 80), (22, 255, 255), 60


def frame_time(r):
    try:
        return float(os.path.splitext(os.path.basename(r["file"]))[0])
    except ValueError:
        return None


def pick(rows):
    out, last = [], {}
    for r in rows:
        t = frame_time(r)
        if t is None:
            out.append(r)
            continue
        gap = 1.5 if r["session"].startswith("mind1030") else 0.5
        if r["session"] in last and t - last[r["session"]] < gap:
            continue
        last[r["session"]] = t
        out.append(r)
    return out


def tile(img, k):
    im = img.copy()
    for x in range(0, 640, 40):
        cv2.line(im, (x, 0), (x, 359), (90, 90, 90) if x % 80 else (160, 160, 160), 1)
        if x % 80 == 0:
            cv2.putText(im, str(x), (x + 2, 10), cv2.FONT_HERSHEY_SIMPLEX, 0.3, (255, 255, 255), 1)
    for y in range(0, 360, 40):
        cv2.line(im, (0, y), (639, y), (90, 90, 90) if y % 80 else (160, 160, 160), 1)
        if y % 80 == 0:
            cv2.putText(im, str(y), (2, y + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.3, (255, 255, 255), 1)
    c = orange_target.detect(img, HSV_LO, HSV_HI, MIN_AREA)
    if c is not None:
        x, y, w, h = [int(v) for v in c["bbox"]]
        for i in range(x - 3, x + w + 3, 6):
            cv2.line(im, (i, y - 3), (min(i + 3, x + w + 3), y - 3), (0, 255, 255), 1)
            cv2.line(im, (i, y + h + 3), (min(i + 3, x + w + 3), y + h + 3), (0, 255, 255), 1)
    cv2.rectangle(im, (0, 340), (70, 359), (0, 0, 0), -1)
    cv2.putText(im, f"#{k}", (3, 355), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    return im


def refine(img, c):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = (((hsv[..., 0] >= 165) | (hsv[..., 0] <= 25)) & (hsv[..., 1] >= 50) & (hsv[..., 2] >= 50)).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
    x0, y0 = c
    best, bd = None, 1e9
    ys, xs = np.nonzero(m[max(0, y0 - 20):y0 + 21, max(0, x0 - 20):x0 + 21])
    for yy, xx in zip(ys, xs):
        yy, xx = yy + max(0, y0 - 20), xx + max(0, x0 - 20)
        d = (yy - y0) ** 2 + (xx - x0) ** 2
        if d < bd:
            bd, best = d, lab[yy, xx]
    if best:
        x, y, w, h, area = stats[best]
        if w <= 60 and h <= 60:
            return [int(x), int(y), int(w), int(h)], "eye centre + colour refine"
    # orange wood floor (10-30 room): hue matches the ball, saturation does not (ball ~115, floor ~60).
    # Local test: reddish pixels whose saturation is >= 35 above the 41x41 window's median.
    ya, xa = max(0, y0 - 20), max(0, x0 - 20)
    win = hsv[ya:y0 + 21, xa:x0 + 21]
    s_thr = float(np.median(win[..., 1])) + 35
    lm = (((win[..., 0] >= 165) | (win[..., 0] <= 25)) & (win[..., 1] >= s_thr) & (win[..., 2] >= 50)).astype(np.uint8)
    n2, lab2, st2, _ = cv2.connectedComponentsWithStats(lm, connectivity=8)
    best, bd = None, 1e9
    for yy, xx in zip(*np.nonzero(lm)):
        d = (yy + ya - y0) ** 2 + (xx + xa - x0) ** 2
        if d < bd and d <= 100:
            bd, best = d, lab2[yy, xx]
    if best:
        x, y, w, h, area = st2[best]
        if w <= 40 and h <= 40 and area >= 4:
            return [int(x + xa), int(y + ya), int(w), int(h)], "eye centre + local saturation refine"
    return [x0 - 6, y0 - 6, 12, 12], "eye centre only"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "out", "blind"))
    ap.add_argument("--refine", help="eye labels keyed by file (data/labels_eye.json)")
    ap.add_argument("--sessions", default="", help="comma list of session prefixes to sheet (default all test)")
    ap.add_argument("--train-sample", help="teachers.jsonl: sheet 60 training frames for the label-recall check")
    a = ap.parse_args()
    if a.train_sample:
        # 30 frames drawn at random from the 2/s training frames + 30 drawn from frames where any detector or the
        # colour filter proposes something (dr/yoloe/coco >= 0.05 or a blob), so the check holds enough balls; the
        # sheets show no teacher box, only the usual colour hint. Seed 0.
        import random
        split = {f["file"]: f["split"] for f in json.load(open(os.path.join(HERE, "data", "frames.json")))}
        rows = [json.loads(l) for l in open(a.train_sample)]
        rows = pick(sorted([r for r in rows if split.get(r["file"]) == "train"], key=lambda r: r["file"]))
        hint = [r for r in rows if r.get("colour") or any(b["score"] >= 0.05 for d in ("dr", "yoloe", "coco")
                                                           for b in r.get(d) or [])]
        rng = random.Random(0)
        a_ = rng.sample(rows, 30)
        b_ = rng.sample([r for r in hint if r not in a_], 30)
        chosen = [dict(file=r["file"], session=r["session"], day=r["day"], drawn=w) for w, grp in
                  (("random", a_), ("hint", b_)) for r in grp]
        rng.shuffle(chosen)
        rows = chosen
        a.out = a.out if a.out != os.path.join(HERE, "out", "blind") else os.path.join(HERE, "out", "blind_train")
        os.makedirs(a.out, exist_ok=True)
        tiles = [tile(cv2.imread(os.path.join(HERE, r["file"])), k) for k, r in enumerate(rows)]
        blank = np.zeros_like(tiles[0])
        for s in range(0, len(tiles), 4):
            g = tiles[s:s + 4] + [blank] * (4 - len(tiles[s:s + 4]))
            cv2.imwrite(os.path.join(a.out, f"blind_{s // 4:03d}.jpg"),
                        np.vstack([np.hstack(g[:2]), np.hstack(g[2:])]), [cv2.IMWRITE_JPEG_QUALITY, 90])
        json.dump(rows, open(os.path.join(a.out, "order.json"), "w"), indent=0)
        print(len(rows), "training frames sheeted in", a.out)
        return
    if a.refine:
        raw = json.load(open(a.refine))
        order = [r for r in json.load(open(os.path.join(HERE, "data", "frames.json"))) if r["split"] == "test"]
        test = []
        for r in order:
            lab = raw.get(r["file"])
            if lab is None:
                continue
            row = dict(file=r["file"], session=r["session"], day=r["day"], expect=lab["expect"], look=lab.get("look"))
            if lab.get("c"):
                img = cv2.imread(os.path.join(HERE, r["file"]))
                row["ball"], row["provenance"] = refine(img, [int(v) for v in lab["c"]])
                # size rule: a ball under 10 px on its longer side is too small to require; it counts on neither side
                if row["expect"] == "found" and max(row["ball"][2:]) < 10:
                    row["expect"], row["expect_eye"] = "found_or_none", "found"
            else:
                row["ball"], row["provenance"] = None, "eye: no ball"
            test.append(row)
        json.dump(test, open(os.path.join(HERE, "data", "testset.json"), "w"), indent=0)
        print(len(test), "labelled frames written")
        return
    os.makedirs(a.out, exist_ok=True)
    rows = [r for r in json.load(open(os.path.join(HERE, "data", "frames.json"))) if r["split"] == "test"]
    if a.sessions:
        rows = [r for r in rows if r["session"].startswith(tuple(a.sessions.split(",")))]
    rows = pick(rows)
    tiles = [tile(cv2.imread(os.path.join(HERE, r["file"])), k) for k, r in enumerate(rows)]
    blank = np.zeros_like(tiles[0])
    for s in range(0, len(tiles), 4):
        g = tiles[s:s + 4] + [blank] * (4 - len(tiles[s:s + 4]))
        sheet = np.vstack([np.hstack(g[:2]), np.hstack(g[2:])])
        cv2.imwrite(os.path.join(a.out, f"blind_{s // 4:03d}.jpg"), sheet, [cv2.IMWRITE_JPEG_QUALITY, 90])
    json.dump(rows, open(os.path.join(a.out, "order.json"), "w"), indent=0)
    print(len(rows), "test frames,", (len(rows) + 3) // 4, "sheets in", a.out)


if __name__ == "__main__":
    main()
