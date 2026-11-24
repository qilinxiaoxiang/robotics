"""Independent check of the walking comparison: hip yaw means and knee-difference step rate per command type."""
import json, math, sys
import numpy as np
def load(path, tmax=None):
    rows, t0 = [], None
    for line in open(path):
        try: r = json.loads(line)
        except ValueError: continue
        if t0 is None: t0 = r["t"]
        if tmax and r["t"] - t0 > tmax: break
        c = r.get("cmd") or {}
        if r.get("mode") == "walk" and c.get("mode") == "walk" and r.get("action") is not None:
            rows.append((r["t"] - t0, c.get("vx", 0) or 0, c.get("vtheta", 0) or 0, r["q"]))
    return rows
def stats(rows, sel, name):
    seg = [r for r in rows if sel(r)]
    if len(seg) < 50: print(f"  {name}: only {len(seg)} rows"); return
    q = np.array([r[3] for r in seg]); t = np.array([r[0] for r in seg])
    kd = q[:, 1] + q[:, 6]  # right knee is negative-signed, left positive: sum = left-right difference signal
    kd = kd - kd.mean()
    # step rate: zero crossings per second / 2 over contiguous samples
    cont = np.diff(t) < 0.1
    zc = np.sum((kd[:-1] * kd[1:] < 0) & cont)
    dur = np.sum(np.diff(t)[cont])
    print(f"  {name}: {dur:5.1f} s | hip yaw R {math.degrees(q[:,4].mean()):+6.1f} L {math.degrees(q[:,9].mean()):+6.1f} deg"
          f" | knee-diff cycles {zc/2/dur:4.2f} Hz, sd {kd.std():.3f} rad")
for label, path, tmax in (("S3 wh-2 today", "robot-logs-20261124/duck_wired_log_deploy1124-130450.jsonl", 110),
                          ("S2 b2 yesterday", "robot-logs-20261123/s2-b2/duck_wired_log_app1123-225839.jsonl", 383)):
    rows = load(path, tmax); print(label, len(rows), "walk rows")
    stats(rows, lambda r: abs(r[1] - 0.25) < 0.01 and r[2] == 0, "forward 0.25")
    stats(rows, lambda r: r[1] < -0.1, "backward")
    stats(rows, lambda r: r[1] == 0 and abs(r[2]) > 0.4, "turn in place")
    stats(rows, lambda r: r[1] == 0 and r[2] == 0, "zero command")
