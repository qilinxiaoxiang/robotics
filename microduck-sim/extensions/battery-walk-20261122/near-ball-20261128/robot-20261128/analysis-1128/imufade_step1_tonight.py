import json, os, sys, glob
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import imufade_step1_compare as s
AN = s.AN
hb = {t["stamp"]: t for t in json.load(open(os.path.join(AN, "handback.json")))["trials"]}
out = []
for fn in sorted(glob.glob(os.path.join(AN, "slices", "*.jsonl"))):
    st = os.path.basename(fn)[:-6]
    rows = sorted([json.loads(l) for l in open(fn) if l.strip()], key=lambda r: r["t"])
    rows = [r for r in rows if "q" in r]
    for ta, tb in s.picks_from_rows(rows):
        prof, quiet, last = s.profile(rows, ta, tb)
        h = hb.get(st, {})
        e = dict(stamp=st, seepick_s=round(tb - ta, 2), last_phase=last.get("sp_phase"), quiet=quiet,
                 held=h.get("held"), cls=h.get("cls"), hb_pitch=(h.get("at_handback") or {}).get("pitch"),
                 speed={k: v["leg_speed"] for k, v in prof.items()}, pitch={k: v["pitch"] for k, v in prof.items()})
        out.append(e)
        print(st, e["seepick_s"], e["last_phase"], "quiet", quiet, "held", e["held"], e["cls"], "hb", e["hb_pitch"])
        print("   ", {k: (prof[k]["pitch"], prof[k]["leg_speed"]) for k in prof if float(k) >= 0.45})
json.dump(out, open(os.path.join(AN, "imufade_step1_tonight.json"), "w"), indent=1)
