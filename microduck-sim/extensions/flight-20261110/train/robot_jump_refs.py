"""Robot jump counts per log, split by what ran.
Classes (each a run of consecutive rows, broken on a time gap > 0.5 s or a class change, kept if >= 1.5 s):
  walk     policy walk, commanded vx > 0.05 (cmd field) or inside a --win window when the log has no cmd
  walk0    policy walk at zero command (all |cmd| <= 0.05)
  stand61  policy stand (walk mode, zero command, stand61 slot)
Jump: tick-to-tick max over 14 actions |da| > 0.5 rad (compare_walks.py / brain_sim_check.py rule).
usage: robot_jumps2.py LOG [--win t0:dur,t0:dur] [LOG ...]
"""
import gzip, json, sys


def rows(p):
    op = gzip.open if p.endswith(".gz") else open
    with op(p, "rt") as f:
        for line in f:
            if line.startswith("{"):
                try:
                    yield json.loads(line)
                except Exception:
                    pass


def cls(r, wins):
    a, pol = r.get("action"), r.get("policy")
    if not a or pol not in ("walk", "stand"):
        return None
    cmd = r.get("cmd")
    if pol == "stand":
        if cmd and any(abs(float(cmd.get(k) or 0)) > 0.05 for k in ("vx", "vy", "vtheta")):
            return None
        return "stand61"
    if cmd is not None:
        vx = float(cmd.get("vx") or 0)
        if vx > 0.05:
            return "walk"
        if all(abs(float(cmd.get(k) or 0)) <= 0.05 for k in ("vx", "vy", "vtheta")):
            return "walk0"
        return None  # turns / lateral
    t = r["t"]
    return "walk" if any(t0 <= t <= t0 + d for t0, d in wins) else "walk0"


def analyse(p, wins):
    segs = {"walk": [], "walk0": [], "stand61": []}
    cur, k, last_t = [], None, None
    def flush():
        if cur and cur[-1]["t"] - cur[0]["t"] >= 1.5:
            n = 0
            for x, y in zip(cur, cur[1:]):
                if max(abs(u - v) for u, v in zip(y["action"], x["action"])) > 0.5:
                    n += 1
            segs[k].append((cur[-1]["t"] - cur[0]["t"], n))
    for r in rows(p):
        c = cls(r, wins)
        if c is None:
            continue
        if c != k or (last_t is not None and r["t"] - last_t > 0.5):
            if k:
                flush()
            cur, k = [], c
        if c:
            cur.append(r)
        last_t = r["t"]
    if k:
        flush()
    print(p.split("/firmware/mac/")[-1].split("/train/")[-1])
    for c, lst in segs.items():
        if not lst:
            continue
        s = sum(d for d, _ in lst); j = sum(n for _, n in lst)
        per = sorted(round(10 * n / d, 1) for d, n in lst)
        print(f"  {c:7s} {len(lst):3d} segs {s:7.1f} s {j:5d} jumps = {10*j/s:6.1f}/10s  per-seg min {per[0]} med {per[len(per)//2]} max {per[-1]}")


def main():
    a = sys.argv[1:]
    i = 0
    while i < len(a):
        p, wins = a[i], []
        if i + 2 < len(a) + 1 and i + 1 < len(a) and a[i + 1] == "--win":
            wins = [tuple(float(x) for x in w.split(":")) for w in a[i + 2].split(",")]
            i += 2
        analyse(p, wins)
        i += 1


main()
