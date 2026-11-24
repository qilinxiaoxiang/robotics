"""Per servo over whole logs: min/max measured tick and min/max goal tick, to spot a servo-side position limit."""
import json, sys
for p in sys.argv[1:]:
    lo=[9999]*14; hi=[-1]*14; glo=[9999]*14; ghi=[-1]*14
    with open(p) as f:
        for l in f:
            try: r=json.loads(l)
            except ValueError: continue
            if not r.get("torque"): continue
            for j,v in enumerate(r["pos_tick"]): lo[j]=min(lo[j],v); hi[j]=max(hi[j],v)
            g=r.get("goal_tick")
            if g:
                for j in range(14):
                    v=g[str(j+1)]; glo[j]=min(glo[j],v); ghi[j]=max(ghi[j],v)
    print(p.split("/")[-1])
    for j in range(14): print(f"  id{j+1:2d} pos {lo[j]:5d}..{hi[j]:5d}  goal {glo[j]:5d}..{ghi[j]:5d}")
