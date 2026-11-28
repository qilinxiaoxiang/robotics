#!/usr/bin/env python3
"""Re-score the stored Q0 pick-replay episodes (q0-20261127/out/bw-q0-all/cells/*.json) with the Q1 head rule. No
simulation is run.

Q0 rule: any head geom other than the two beak boxes against the floor over 1 N, more than 30 mm from the mouth tip,
is a head strike. Every such contact in the seepick61 cells is the unnamed collision geom on body jaw_soft (the as-built
head body that carries head_roll), and most are 1-6 N at 1.6-1.8 s, the tick of the bite (first_pinched_t 1.60-1.74 s).
Q1 rule: a contact on body jaw_soft counts only at --jaw-soft-n (default 10 N) or more; any other head geom counts at
any force over 1 N.

Limit of the stored data: Q0's probe stopped looking at the first head contact over 1 N, and stored the force of that
one tick only. An episode whose first contact was a soft bite may have hit hard later; that is not in the files. Such
episodes are counted per cell as "soft first, later contacts not recorded". q1_pick_judge.py records all of them.

  python3 rescore_q0.py [--cells DIR] [--jaw-soft-n 10] [--alt-n 6]
"""
import argparse
import bisect
import collections
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
Q0_CELLS = HERE.parent / "q0-20261127" / "out" / "bw-q0-all" / "cells"
CLASSES = ("fell_before_skill", "fell_back", "fell_forward", "fell_side", "brain_stop", "head_strike", "no_handback",
           "dropped", "unsteady", "completed")
ORDER = [f"{p}_{c}{s}" for s in ("", "_far") for p in ("groundpick61", "seepick61")
         for c in ("w918_t0", "w918_t2", "w918_t6", "w918_t10", "w918_t14", "w918_lean011", "b650_t0")]
REPORT = ("seepick61_b650_t0", "seepick61_w918_lean011", "seepick61_w918_t0", "seepick61_w918_lean011_far",
          "seepick61_b650_t0_far")


def strike_body(e):
    g = e.get("head_strike_geom")
    return g.split("@", 1)[1] if g and "@" in g else g


def is_hard(e, thr):
    if e.get("head_strike_t") is None:
        return False
    return strike_body(e) != "jaw_soft" or float(e["head_strike_n"]) >= thr


def new_class(e, thr):
    """Q0's class chain with the new head rule; falls and guard stops come before the head rule and do not change."""
    if e["cls"] != "head_strike":
        return e["cls"]
    if is_hard(e, thr):
        return "head_strike"
    if e.get("handback_s") is None:
        return "no_handback"
    if not e["held_end"]:
        return "dropped"
    if e.get("stable_after_s") is None:
        return "unsteady"
    return "completed"


def distribution(recs):
    fb, tb = [0, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20, 40, 100], [0, 1.0, 1.5, 1.9, 2.4, 10]
    tl = ["t<1.0", "1.0-1.5", "1.5-1.9", "1.9-2.4", ">=2.4"]
    pts = [(float(e["head_strike_n"]), float(e["head_strike_t"]), strike_body(e), e.get("first_pinched_t"), n)
           for n, r in recs.items() if n.startswith("seepick61") for e in r["episodes"] if e.get("head_strike_t") is not None]
    bodies = collections.Counter(p[2] for p in pts)
    h = collections.Counter((bisect.bisect(fb, p[0]) - 1, bisect.bisect(tb, p[1]) - 1) for p in pts)
    out = [f"seepick61 cells: {len(pts)} episodes with a recorded first head contact over 1 N; bodies {dict(bodies)}",
           "first-contact force (N) by time from the switch (s); each count is one episode's first contact tick",
           f"{'force N':>11s} | " + " ".join(f"{x:>7s}" for x in tl)]
    for i in range(len(fb) - 1):
        out.append(f"{fb[i]:>4g}-{fb[i + 1]:<6g} | " + " ".join(f"{h[(i, j)]:7d}" for j in range(len(tb) - 1)))
    bite = sorted(p[0] for p in pts if 1.5 <= p[1] < 1.9)
    late = sorted(p[0] for p in pts if p[1] >= 1.9)
    early = sorted(p[0] for p in pts if p[1] < 1.5)
    q = lambda v, f: v[min(len(v) - 1, int(f * len(v)))]  # noqa: E731
    out.append(f"bite window 1.5-1.9 s: n {len(bite)}, median {q(bite, .5):.2f} N, 95th {q(bite, .95):.2f} N, top three "
               f"{bite[-3:]}; under 6 N {sum(x < 6 for x in bite)}/{len(bite)}")
    out.append(f"late >= 1.9 s: n {len(late)}, min {late[0]:.2f} N, median {q(late, .5):.2f} N")
    out.append(f"early < 1.5 s (before the jaw closes): n {len(early)}, min {early[0]:.2f} N, median {q(early, .5):.2f} N, "
               f"max {early[-1]:.2f} N; between 6 and 10 N {sum(6 <= x < 10 for x in early)}, at 10 N or more "
               f"{sum(x >= 10 for x in early)}")
    return out, dict(bite=bite, late=late, early=early, bodies=dict(bodies))


def cell_row(name, r, thr, alt):
    eps = r["episodes"]
    cls = [new_class(e, thr) for e in eps]
    c = collections.Counter(cls)
    n = len(eps)
    row = dict(name=name, n=n, completed_old=r["summary"]["completed"], completed_new=c["completed"],
               completed_alt=sum(new_class(e, alt) == "completed" for e in eps),
               held_at_handback=sum(e["held_handback"] for e in eps), held_at_end=sum(e["held_end"] for e in eps),
               fell_back=c["fell_back"], fell_forward=c["fell_forward"], fell_side=c["fell_side"],
               fell_before_skill=c["fell_before_skill"], hard_head_strikes=sum(is_hard(e, thr) for e in eps),
               soft_first_unrecorded_later=sum(e.get("head_strike_t") is not None and not is_hard(e, thr) for e in eps),
               classes={k: c[k] for k in CLASSES if c[k]},
               changed=[dict(seed=e["seed"], old=e["cls"], new=k, n=e["head_strike_n"], t=e["head_strike_t"])
                        for e, k in zip(eps, cls) if k != e["cls"]])
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cells", default=str(Q0_CELLS))
    ap.add_argument("--jaw-soft-n", type=float, default=10.0, help="jaw_soft contact force that counts as a strike")
    ap.add_argument("--alt-n", type=float, default=6.0, help="second threshold reported beside it (sensitivity)")
    ap.add_argument("--out", default=str(HERE / "q0_rescored"))
    a = ap.parse_args()
    recs = {json.loads(p.read_text())["cell"]["name"]: json.loads(p.read_text()) for p in sorted(Path(a.cells).glob("*.json"))}
    lines, dist = distribution(recs)
    lines.insert(0, f"Q0 re-scored with the Q1 head rule (no simulation): {a.cells}; jaw_soft counts at >= {a.jaw_soft_n:g} N, "
                    f"other head geoms over 1 N; completed at {a.alt_n:g} N given beside it")
    lines.append("")
    rows = []
    for name in ORDER:
        r = recs.get(name)
        if r is None:
            lines.append(f"{name:26s} MISSING")
            continue
        w = cell_row(name, r, a.jaw_soft_n, a.alt_n)
        rows.append(w)
        cls = " ".join(f"{k}={v}" for k, v in w["classes"].items())
        lines.append(f"{name:26s} completed {w['completed_new']:2d}/{w['n']} (Q0 {w['completed_old']}, at {a.alt_n:g} N "
                     f"{w['completed_alt']}); held at hand-back {w['held_at_handback']}, at end {w['held_at_end']}; falls "
                     f"back {w['fell_back']} forward {w['fell_forward']} side {w['fell_side']}; hard head strikes "
                     f"{w['hard_head_strikes']}; soft first, later contacts not recorded {w['soft_first_unrecorded_later']}; "
                     f"{cls}")
    lines.append("")
    lines.append("requested rows:")
    by = {w["name"]: w for w in rows}
    for name in REPORT:
        w = by.get(name)
        if w:
            lines.append(f"  {name:26s} old completed {w['completed_old']:2d}, new {w['completed_new']:2d}, held at end "
                         f"{w['held_at_end']:2d}, falls back/forward/side {w['fell_back']}/{w['fell_forward']}/{w['fell_side']}")
    txt = "\n".join(lines) + "\n"
    Path(a.out + ".txt").write_text(txt)
    Path(a.out + ".json").write_text(json.dumps(dict(cells=a.cells, jaw_soft_n=a.jaw_soft_n, alt_n=a.alt_n,
                                                     distribution=dist, rows=rows), indent=1))
    print(txt, end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())
