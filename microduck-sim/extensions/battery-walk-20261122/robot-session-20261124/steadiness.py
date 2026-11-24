"""S2/S3 straight-press steadiness on the Mac: median action jumps per s over the first 3 s and slow yaw-rate sd.
The same code S2 used (robot-logs-20261123/s2-b2/analyse.py on straight-stability-20261123/straight_stability.py),
pointed at this checkout instead of the Mac mini mirror. Needs numpy: run with ~/.venvs/microduck-dyn/bin/python.

    python steadiness.py OUT.json SLICE.jsonl [...]     one entry per vx 0.25 press held >= 1 s in each slice file
"""
import json
import os
import sys

import numpy as np

E = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
for d in ("straight-stability-20261123", "fall-anatomy-20261123", "gap-c2-20261122"):
    sys.path.append(os.path.join(E, d))
import straight_stability as ss  # noqa: E402


def slow(t, x, half=0.3):
    """s2-b2/analyse.py slow(): yaw rate over 0.6 s windows."""
    t, x = np.asarray(t, float), np.asarray(x, float)
    lo = np.searchsorted(t, t - half)
    hi = np.clip(np.searchsorted(t, t + half, side="right") - 1, 0, len(t) - 1)
    dt = t[hi] - t[lo]
    return np.where(dt > 0.3, (x[hi] - x[lo]) / np.where(dt > 0, dt, 1), np.nan)


def main():
    out = []
    for path in sys.argv[2:]:
        try:
            P, _ = ss.robot_log(path)
        except Exception as e:  # a slice that cannot be read is reported, not fatal
            out.append(dict(slice=path, error=f"{type(e).__name__}: {e}"))
            continue
        for d in P:
            sr = slow(d["_t"], d["_y"])
            d["slow_sd"] = round(float(np.nanstd(sr)), 1) if np.isfinite(sr).any() else None
            r = ss.strip(d)
            out.append(dict(slice=path, t0=r["t0"], dur=r["dur"], j3=r.get("j3"), slow_sd=d["slow_sd"],
                            turn_sd=r.get("turn_sd"), fell=r.get("fell")))
    with open(sys.argv[1], "w") as f:
        json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
