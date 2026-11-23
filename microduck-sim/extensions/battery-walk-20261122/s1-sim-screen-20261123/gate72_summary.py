"""Per-policy, per-real-case rows of a deploy-gate suite-current.jsonl: falls/seeds, fall times, action jumps.
Usage: python3 gate72_summary.py LABEL suite-current.jsonl [...]   (pairs of label and file)"""
import json
import sys
from collections import OrderedDict

args = sys.argv[1:]
for label, path in zip(args[0::2], args[1::2]):
    rows = [json.loads(l) for l in open(path) if l.strip()]
    real = [r for r in rows if r.get("class") == "real"]
    v = sorted({r.get("volt") for r in real})
    var = sorted({r.get("variant") for r in real})
    print(f"{label}: {path}  (real rows {len(real)}, volt {v}, model variant {var})")
    cases = OrderedDict()
    for r in real:
        cases.setdefault(r["case"], []).append(r)
    for case, rs in cases.items():
        rs.sort(key=lambda r: r.get("seed", 0))
        fell = [r for r in rs if r.get("outcome") == "fell" or r.get("fell_at") is not None]
        ft = ", ".join(f"s{r['seed']} {r['fell_at']} s" for r in fell)
        jumps = [r.get("action_jumps") for r in rs]
        outs = [r.get("outcome") for r in rs]
        extra = ""
        if rs[0].get("kind") == "stand" or case == "stand":
            extra = "  stand_jumps_s " + str([r.get("stand_jumps_s") for r in rs])
        print(f"  {case:18s} falls {len(fell)}/{len(rs)} [{ft or 'none'}]  outcomes {outs}  action_jumps {jumps}{extra}")
    print()
