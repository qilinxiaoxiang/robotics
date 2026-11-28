#!/usr/bin/env python3
"""Merge tile-keyed blind labels into data/labels_eye.json (keyed by frame file).

    python3 tools/merge_tile_labels.py --order out/blind1112i/order.json --labels data/labels_blind1112i_a.json \
        [--labels data/labels_blind1112i_b.json] --src "helper agent, out/blind1112i"

Tile labels: {"<tile>": [x, y] | null} or {"<tile>": {"c": [x, y] | null, "look": "low" | null}}.
Every tile of the order file must be labelled; a missing tile stops the merge. expect is "found" when a centre is
given and "none" otherwise; blind_sheets.py --refine later turns balls under 10 px into found_or_none.
"""
import argparse
import json
import os

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--order", required=True)
    ap.add_argument("--labels", action="append", required=True)
    ap.add_argument("--src", required=True)
    ap.add_argument("--eye", default=os.path.join(HERE, "data", "labels_eye.json"))
    a = ap.parse_args()
    order = json.load(open(a.order))
    tiles = {}
    for p in a.labels:
        tiles.update({k: v for k, v in json.load(open(p)).items() if not k.startswith("_")})
    missing = [k for k in range(len(order)) if str(k) not in tiles]
    if missing:
        raise SystemExit(f"tiles without a label: {missing}")
    eye = json.load(open(a.eye))
    for k, r in enumerate(order):
        v = tiles[str(k)]
        c, look = (v.get("c"), v.get("look")) if isinstance(v, dict) else (v, None)
        eye[r["file"]] = {"c": c, "expect": "found" if c else "none", "look": look, "src": f"{a.src} tile {k}"}
    json.dump(eye, open(a.eye, "w"), indent=0)
    print(len(order), "tiles merged;", len(eye), "labelled frames")


if __name__ == "__main__":
    main()
