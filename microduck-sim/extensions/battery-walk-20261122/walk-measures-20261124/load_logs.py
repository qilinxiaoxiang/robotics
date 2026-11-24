"""Stream robot jsonl logs into compact npz caches (one per log), low memory. MacBook, read-only on the logs.
Usage: ~/.venvs/microduck-dyn/bin/python load_logs.py CACHE_DIR
Keeps rows with t, 14-joint q, gb; fields t, mode, cmd (vx, vy, vtheta), q (rad, servo-ID order 1..14), gb, gyro_body.
Policy groups and logs:
- walk61:          straight_stability GROUPS w61_good_1117_1121 (13 logs; 2 in ../stability-scorecard-20261122/ref650,
                   11 copied read-only from the Mac mini ~/duck-walks/raw into the session scratchpad, path in W61RAW)
- walk61_650pack:  GROUPS w61_good_650_1104_1106 (6 logs, ~/duck-walks/raw on this MacBook)
- walk61_1122:     ../robot-logs-20261122/duck_wired_log_app1122-184800.jsonl (current battery body)
- b2, a1, a2, b1:  ../robot-logs-20261123/s2-*/ full logs (b2 cut to t0 + 383 s as in walk_compare.py)
- s3_wh2:          ../robot-logs-20261124/duck_wired_log_deploy1124-130450.jsonl cut to t0 + 110 s
"""
import json
import os
import sys

import numpy as np

E = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
W61RAW = os.environ.get("W61RAW", "")
RAW = os.path.expanduser("~/duck-walks/raw")
REF650 = os.path.join(E, "stability-scorecard-20261122", "ref650")
RL3 = os.path.join(E, "robot-logs-20261123")


def w61(s):
    for d in (REF650, W61RAW, RAW):
        p = os.path.join(d, f"duck_wired_log_{s}.jsonl")
        if d and os.path.exists(p):
            return p
    return os.path.join(W61RAW, f"duck_wired_log_{s}.jsonl")


GROUPS = {
    "walk61": [(w61(s), None) for s in (
        "app1117-163111", "app1117-192353", "app1117-204457", "app1117-nooffset", "app1119-174443", "walk61",
        "w61apptest", "w61apptest2", "w61appball", "w61appball2", "w61appball3", "w61appball4", "walk611121-193057")],
    "walk61_650pack": [(os.path.join(RAW, f"duck_wired_log_{s}.jsonl"), None) for s in (
        "app1104-105329", "app1104-111127", "app1106-135049", "app1106-140057", "app1106-140704", "app1106-154805")],
    "walk61_1122": [(os.path.join(E, "robot-logs-20261122", "duck_wired_log_app1122-184800.jsonl"), None)],
    "b2": [(os.path.join(RL3, "s2-b2", "duck_wired_log_app1123-225839.jsonl"), 383.0)],
    "b2_full": [(os.path.join(RL3, "s2-b2", "duck_wired_log_app1123-225839.jsonl"), None)],
    "a1": [(os.path.join(RL3, "s2-a1", "duck_wired_log_deploy1123-230623.jsonl"), None)],
    "a2": [(os.path.join(RL3, "s2-a2", "duck_wired_log_deploy1123-231414.jsonl"), None)],
    "b1": [(os.path.join(RL3, "s2-b1", "duck_wired_log_deploy1123-232253.jsonl"), None)],
    "s3_wh2": [(os.path.join(E, "robot-logs-20261124", "duck_wired_log_deploy1124-130450.jsonl"), 110.0)],
}


def one(path, cut):
    T, M, C, GB, Q, GY = [], [], [], [], [], []
    t0 = None
    with open(path, "rb") as f:
        for raw in f:
            if b'"q"' not in raw[:8]:
                continue
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            t, q, gb = r.get("t"), r.get("q"), r.get("gb")
            if t is None:
                continue
            if t0 is None:
                t0 = t
            if cut is not None and t >= t0 + cut:
                break
            if not q or not gb or len(q) != 14 or any(v is None for v in q):
                continue
            c = r.get("cmd") or {}
            try:
                cv = [float(c.get("vx") or 0), float(c.get("vy") or 0), float(c.get("vtheta") or 0)]
            except (TypeError, ValueError):
                cv = [np.nan] * 3
            T.append(t); M.append(str(r.get("mode"))); C.append(cv); GB.append(gb); Q.append(q)
            GY.append(r.get("gyro_body") or [np.nan] * 3)
    o = np.argsort(T)
    return dict(t=np.array(T)[o], mode=np.array(M)[o], cmd=np.array(C, float)[o], gb=np.array(GB, float)[o],
                q=np.array(Q, float)[o], gyro=np.array(GY, float)[o])


def main():
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    for g, items in GROUPS.items():
        for p, cut in items:
            dst = os.path.join(out, f"{g}__{os.path.basename(p).replace('.jsonl', '')}.npz")
            if os.path.exists(dst):
                continue
            if not os.path.exists(p):
                print("MISSING", g, p, flush=True)
                continue
            d = one(p, cut)
            np.savez(dst, **d)
            print(g, os.path.basename(p), len(d["t"]), flush=True)


if __name__ == "__main__":
    main()
