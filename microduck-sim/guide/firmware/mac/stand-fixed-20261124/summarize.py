"""One line per design and body/foot from standsim.py outputs: falls by case and push, cx range, and the robot-corrected
settled cx (sim cx_end + ROBOT_SHIFT: the robot settles about 7 mm further forward than the sim at KP 400, log0 23:54
stand +3 s cx 17.8 vs sim 11.0; scaled by the leg gain, 400/kp). Usage: python summarize.py r1_*.json"""
import json, sys
from collections import defaultdict

MON = ("set@OLD", "set@T", "set@T+fwd", "eploy1123-235419@23:54:37.54", "eploy1124-003535@00:35:43.86")
for path in sys.argv[1:]:
    D = json.load(open(path))
    print(f"## {path}  emul {D['info'].get('emul_ankle')}  {D['info']['manifest']}  {D['info']['mass_g']} g  goal cx {D['info']['cx_goal']}")
    by = defaultdict(list)
    for r in D["results"]:
        by[r["design"]].append(r)
    for dn, rs in by.items():
        mon = [r for r in rs if r["case"] in MON]
        wk = [r for r in rs if r["case"] not in MON]
        def fl(x):
            return sum(1 for r in x if r["fell"])
        nopush = {r["case"].split("@")[1]: (r["fell"] or ("ok", r["cx_end"], r["max_abs_dpitch"])) for r in mon if r["push"] is None}
        PU = ([4.0, 0.05], [4.0, 0.1], [4.0, -0.05], [4.0, -0.1])
        pf = {str(p): fl([r for r in mon if r["push"] == p]) for p in PU}
        cmax = max((r["cx_max"] for r in mon if r["push"] is None), default=None)
        print(f"  {dn:12s} monitor-entry falls {fl(mon)}/{len(mon)} (no push {nopush}) pushes fwd.05/fwd.1/back.05/back.1 falls "
              f"{'/'.join(str(pf[str(p)]) for p in PU)} of {len({r["case"] for r in mon})} | max cx no push {cmax} | "
              f"walk-entry (not validated) falls {fl(wk)}/{len(wk)}")
