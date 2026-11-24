"""Parse each robot log once into a compact npz cache (Mac mini). Usage: python extract.py
Groups: walk61 good days (straight_stability GROUPS w61_good_1117_1121) and the four S2 full logs of 2026-11-23 night.
Keeps every row with t, q and gb (all modes, so mode changes still break runs)."""
import json, os, sys
from multiprocessing import Pool
import numpy as np

EM = os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122")
RL = os.path.join(EM, "robot-logs-20261123")
OUT = os.path.join(RL, "s2-extra", "cache")
sys.path.insert(0, os.path.join(EM, "straight-stability-20261123"))
import straight_stability as ss  # noqa: E402

G = {"walk61": ss.GROUPS["w61_good_1117_1121"], "walk61_650pack": ss.GROUPS["w61_good_650_1104_1106"],
     "b2": [os.path.join(RL, "s2-b2", "duck_wired_log_app1123-225839.jsonl")],
     "a1": [os.path.join(RL, "s2-a1", "duck_wired_log_deploy1123-230623.jsonl")],
     "a2": [os.path.join(RL, "s2-a2", "duck_wired_log_deploy1123-231414.jsonl")],
     "b1": [os.path.join(RL, "s2-b1", "duck_wired_log_deploy1123-232253.jsonl")]}
MODES = {}


def one(job):
    g, p = job
    if not os.path.exists(p):
        return g, p, "MISSING"
    T, M, C, GB, Q, GY, P = [], [], [], [], [], [], []
    with open(p, "rb") as f:
        for raw in f:
            if not raw.startswith(b'{"q"'):
                continue
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            t, q, gb = r.get("t"), r.get("q"), r.get("gb")
            if t is None or not q or not gb or len(q) != 14:
                continue
            c = r.get("cmd") or {}
            try:
                cv = [float(c.get("vx") or 0), float(c.get("vy") or 0), float(c.get("vtheta") or 0)]
            except (TypeError, ValueError):
                cv = [np.nan] * 3
            T.append(t); M.append(str(r.get("mode"))); C.append(cv); GB.append(gb); Q.append(q)
            GY.append(r.get("gyro_body") or [0.0, 0.0, 0.0]); P.append(str(r.get("policy")))
    o = np.argsort(T)
    name = os.path.join(OUT, f"{g}__{os.path.basename(p).replace('.jsonl', '')}.npz")
    np.savez(name, t=np.array(T)[o], mode=np.array(M)[o], cmd=np.array(C, float)[o], gb=np.array(GB, float)[o],
             q=np.array(Q, float)[o], gyro=np.array(GY, float)[o], policy=np.array(P)[o])
    return g, p, len(T)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    jobs = [(g, p) for g, ps in G.items() for p in ps]
    with Pool(6) as pool:
        for g, p, n in pool.imap_unordered(one, jobs):
            print(g, os.path.basename(p), n, flush=True)
