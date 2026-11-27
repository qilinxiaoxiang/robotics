#!/usr/bin/env python3
"""A7Z: time David's YOLO-World DR (dr.onnx) on live head-camera frames and report what it finds. Reads only.

    nice -n 19 ~/.venvs/duck-policy/bin/python vision-yoloworld-20261127/a7z_time.py --threads 1|2 [--n 10]

Refuses to load the model with MemAvailable under --min-avail-mb (600); a watchdog exits at once if MemAvailable
falls under --floor-mb (250) while it runs, so the walking brain keeps its memory. Prints one JSON line per frame and
a summary with the median seconds per frame and peak RSS (ru_maxrss).
"""
import argparse
import json
import os
import resource
import struct
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
SHM = "/dev/shm/a7z_cam.bgr"
HEADER = struct.Struct("<Qd")
W, H = 640, 360


def mem_avail_mb():
    for line in open("/proc/meminfo"):
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) / 1024.0
    return 0.0


def watchdog(floor):
    while True:
        if mem_avail_mb() < floor:
            print(json.dumps(dict(abort=f"MemAvailable under {floor} MB")), flush=True)
            os._exit(3)
        time.sleep(0.2)


def read_frame():
    import numpy as np
    with open(SHM, "rb") as f:
        data = f.read()
    idx, t = HEADER.unpack_from(data)
    img = np.frombuffer(data, np.uint8, W * H * 3, HEADER.size).reshape(H, W, 3).copy()
    return img, idx, t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=os.path.expanduser("~/rt/models/dr.onnx"))
    ap.add_argument("--threads", type=int, default=1)
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--min-avail-mb", type=float, default=600)
    ap.add_argument("--floor-mb", type=float, default=250)
    ap.add_argument("--save", default=None, help="write the first frame here (jpg)")
    a = ap.parse_args()
    avail = mem_avail_mb()
    if avail < a.min_avail_mb:
        sys.exit(f"MemAvailable {avail:.0f} MB < {a.min_avail_mb:.0f} MB: not loading")
    threading.Thread(target=watchdog, args=(a.floor_mb,), daemon=True).start()
    import learned_target as L
    t0 = time.perf_counter()
    m = L.load(a.model, a.threads)
    load_s = time.perf_counter() - t0
    rows, last = [], None
    while len(rows) < a.n:
        img, idx, t_cap = read_frame()
        if idx == last:
            time.sleep(0.02)
            continue
        last = idx
        if a.save and not rows:
            import cv2
            cv2.imwrite(a.save, img)
        t1 = time.perf_counter()
        raw = m.infer(img)
        dt = time.perf_counter() - t1
        c = L.candidates(img, m, 0.01, ("orange ball",), raw=raw)[:3]
        rows.append(dict(frame=idx, s=round(dt, 3), age=round(time.time() - t_cap, 2),
                         top=[dict(bbox=k["bbox"], score=round(k["score"], 3)) for k in c]))
        print(json.dumps(rows[-1]), flush=True)
    ss = sorted(r["s"] for r in rows)
    print(json.dumps(dict(threads=a.threads, n=len(rows), median_s=ss[len(ss) // 2], min_s=ss[0], max_s=ss[-1],
                          load_s=round(load_s, 2), peak_rss_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1),
                          mem_avail_before_mb=round(avail), mem_avail_after_mb=round(mem_avail_mb()))), flush=True)


if __name__ == "__main__":
    main()
