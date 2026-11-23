"""Cases U V W X (schedule F with --wired-guards): one line per run from fa_out/*.out and fa_ticks/*.jsonl.

Usage (Mac mini): python guard_summary.py            prints the keys of the first result once, then the rows.
"""
import glob
import json
import os
import sys

S = os.path.dirname(os.path.abspath(__file__))
JOINTS = None


def last_json(path):
    out = None
    for line in open(path):
        line = line.strip()
        if line.startswith("{"):
            try:
                out = json.loads(line)
            except ValueError:
                pass
    return out


def tick_stats(path):
    """Largest |action| in the zero-command segment (8-14 s of the schedule, after the 6 s stand) and its index."""
    best, idx, n, first_over = 0.0, None, 0, None
    t0 = None
    for line in open(path):
        try:
            d = json.loads(line)
        except ValueError:
            continue
        a = d.get("action") or d.get("act")
        t = d.get("t")
        if a is None or t is None:
            continue
        if t0 is None:
            t0 = t
        n += 1
        m = max(range(len(a)), key=lambda i: abs(a[i]))
        if abs(a[m]) > 3.0 and first_over is None:
            first_over = round(t - t0, 2)
        if abs(a[m]) > best:
            best, idx = abs(a[m]), m
    return {"ticks": n, "max_abs_action": round(best, 2), "index": idx, "first_tick_over_3_s": first_over}


shown = False
for kind in ("FUschedguard", "FVschedguard", "FWschedguard", "FXschedguard"):
    for out in sorted(glob.glob(f"{S}/fa_out/*_{kind}_s*.out")):
        name = os.path.basename(out)[:-4]
        r = last_json(out)
        if r is None:
            print(name, "NO RESULT")
            continue
        if not shown:
            print("keys:", sorted(r.keys()))
            shown = True
        keep = {k: r[k] for k in r if any(s in k.lower() for s in ("fell", "fall", "stop", "guard", "upright", "survive",
                                                                  "end", "jumps", "reason"))}
        tick = f"{S}/fa_ticks/{name}.jsonl"
        ts = tick_stats(tick) if os.path.exists(tick) else {}
        print(name, json.dumps(keep)[:420], json.dumps(ts))
sys.exit(0)
