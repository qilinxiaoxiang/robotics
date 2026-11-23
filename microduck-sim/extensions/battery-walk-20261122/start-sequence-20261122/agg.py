"""Per policy / start / speed: started (dist_x > 0.1 m, the gate's START_DIST_M; and > 0.3 m), fell, action jumps after
the command, median dist_x, the policy-view pitch/roll at the walk command. Usage: python3 agg.py OUTDIR [OUTDIR ...]"""
import glob, json, math, os, re, statistics, sys

groups = {}
for d in sys.argv[1:]:
    for f in sorted(glob.glob(os.path.join(d, "*.out"))):
        n = os.path.basename(f)[:-4]
        m = re.match(r"(\w+?)_(.+)_vx([\d.]+)_s(\d+)$", n)
        if not m or m.group(3) == "0":
            continue
        try:
            r = json.loads([l for l in open(f) if l.strip()][-1])
        except Exception:
            r = None
        pr = {}
        for l in open(f[:-4] + ".err"):
            if l.startswith("START_PROBE "):
                pr = json.loads(l[12:])
        groups.setdefault((m.group(1), m.group(2), m.group(3)), []).append((int(m.group(4)), r, pr))

for k in sorted(groups):
    runs = sorted(groups[k], key=lambda x: x[0])
    ok = [r for _, r, _ in runs if r]
    dist = [r.get("dist_x") for r in ok]
    fell = [r for r in ok if r.get("fell_at") is not None]
    fell_pre = [r for r in fell if not r.get("action_jumps_cmd") and r.get("max_tilt_cmd") in (0, 0.0, None) and r.get("dist_x") is None]
    s1 = sum(1 for r in ok if r.get("dist_x") is not None and r["dist_x"] > 0.1)
    s3 = sum(1 for r in ok if r.get("dist_x") is not None and r["dist_x"] > 0.3)
    j = [r.get("action_jumps_cmd") for r in ok if r.get("action_jumps_cmd") is not None]
    j0 = sum(1 for r in ok if r.get("action_jumps_cmd") == 0 and r.get("fell_at") is None)
    pw = []
    for _, _, pr in runs:
        g = (pr.get("walk_cmd") or {}).get("gb")
        if g:
            pw.append((math.degrees(math.atan2(g[0], -g[2])), math.degrees(math.atan2(g[1], -g[2]))))
    dd = [x for x in dist if x is not None]
    print(f"{k[0]:5s} {k[1]:13s} vx {k[2]:4s} n {len(ok)}/{len(runs)}  started>0.1 {s1}  >0.3 {s3}  fell {len(fell)} "
          f"(before cmd {len(fell_pre)})  jumps_cmd med {statistics.median(j) if j else None} zero-jump stood {j0}  "
          f"dist med {round(statistics.median(dd), 3) if dd else None} [{', '.join(str(x) for x in dist)}]  "
          f"pitch/roll at cmd med {tuple(round(statistics.median(v), 1) for v in zip(*pw)) if pw else None}")
