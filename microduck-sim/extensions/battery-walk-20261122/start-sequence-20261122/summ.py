"""Summarise start-check outputs: one line per run."""
import glob, json, math, os, sys
d = sys.argv[1]
for f in sorted(glob.glob(os.path.join(d, "*.out"))):
    n = os.path.basename(f)[:-4]
    try:
        r = json.loads([l for l in open(f) if l.strip()][-1])
    except Exception as e:
        print(n, "NO RESULT", e); continue
    pr = {}
    for l in open(f[:-4] + ".err"):
        if l.startswith("START_PROBE "):
            pr = json.loads(l[12:])
    def pitch(k):
        g = (pr.get(k) or {}).get("gb")
        return None if not g else (round(math.degrees(math.atan2(g[0], -g[2])), 1), round(math.degrees(math.atan2(g[1], -g[2])), 1))
    print(f"{n:28s} dist {r.get('dist_x')} fell {r.get('fell_at')} {r.get('fall_dir')} jumps_cmd {r.get('action_jumps_cmd')} "
          f"tilt_cmd {r.get('max_tilt_cmd')} first_pol {r.get('first_policy_tick_s')} pr_first {pitch('first_policy')} pr_walk {pitch('walk_cmd')}")
