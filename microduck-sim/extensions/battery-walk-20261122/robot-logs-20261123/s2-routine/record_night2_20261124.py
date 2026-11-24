"""Count tonight's later b1 results from routine_results.jsonl (analysis only; prints, writes nothing)."""
import json
import statistics
from pathlib import Path

D = Path(__file__).resolve().parent
rows = [json.loads(l) for l in (D / "routine_results.jsonl").open()]
for i, r in enumerate(rows):
    r["_i"] = i
print("rows", len(rows), "time range", rows[0].get("time"), rows[-1].get("time"))
print("policies", sorted({r["policy"] for r in rows}))

# straight walks and right turns per policy
for pol in sorted({r["policy"] for r in rows}):
    walks = [r for r in rows if r["policy"] == pol and r["kind"] == "walk"]
    ns = [r for r in walks if not r.get("steps")]
    rt = [r for r in rows if r["policy"] == pol and r["kind"] == "turn"
          and r["command"].get("vtheta") == -0.5 and not r["name"].startswith("fix")]
    rt_ns = [r for r in rt if abs(r.get("degrees", 0)) <= 30]
    print(f"\n{pol}: straight walks {len(walks)}, no start {len(ns)}: "
          + ", ".join(f"{r['plan']}/{r['name']}@{r.get('time')}" for r in ns))
    print(f"  right turns at -0.5 (not fix): {len(rt)}, under 30 deg {len(rt_ns)}")
    for r in rt:
        print(f"    {r['plan']}/{r['name']} {r.get('time')} deg {r.get('degrees')} steps {r.get('steps')} "
              f"spin_max {r['command'].get('spin_max')} settled {r.get('settled')}")

# head A/B: the eight seq files after 00:12 on b1
hab = [r for r in rows if r["policy"] == "bw-s2c-b1" and r["plan"] == "seq" and r["kind"] == "walk"
       and r["name"] in ("seq1_walk", "seq3_walk") and (r.get("time") or "") >= "2026-11-24T00:11"]
print("\nhead A/B walks", len(hab))
for arm in ("default", "up"):
    a = [r for r in hab if ("head" in r["command"]) == (arm == "up")]
    walked = [r for r in a if r.get("steps")]
    falls = [r for r in a if r.get("stop")]
    j = [r["jumps_per_s"] for r in walked]
    t = [r["tilt_max"] for r in walked]
    hp = [r.get("head_pitch_deg") for r in walked]
    npd = [r.get("neck_pitch_deg") for r in walked]
    print(f"{arm}: commanded {len(a)}, no start {len(a)-len(walked)}, walked {len(walked)}, falls {len(falls)}")
    print(f"  jumps/s {j} median {statistics.median(j):.2f}")
    print(f"  tilt {t} median {statistics.median(t):.1f}")
    print(f"  head_pitch_deg {hp} mean {statistics.mean([x for x in hp if x is not None]):.1f}" if any(hp) else "  no head pitch")
    print(f"  neck_pitch_deg {npd}")
    print("  times", [r.get("time") for r in a], "stops", [r.get("stop") for r in falls])
print("\nkeys of a head row:", sorted(hab[0].keys()))
