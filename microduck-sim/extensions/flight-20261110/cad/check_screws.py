"""Every flight-pack screw against the solids it meets, at the final pose (2026-11-21: the print gate and check_parts
audited parts only; screws were never solids anywhere, so a screw in the wrong place, gripping nothing or with its head in
another part could not fail. Shawn: "你到底有没有检查碰撞？").

For each screw in build/screws.json (seat = underside of the head, axis = head to tip; washer below the seat):
  shank  the axis line from seat to tip may enter no printed part's material (the hole must be there) and no robot part's;
         bought-part dummies with no modelled hole are allowed only when they are the screw's throughPart/intoPart
  grip   for a screw that ends in a printed part: a ring at the thread's major radius + 0.5 around the last bite of the
         shank lies mostly in that part's material (the pilot is surrounded by plastic: the screw is not in mid-air)
  head   the head cylinder may enter no part (only the screw's own seat face, 0.1 mm, is excluded)
Standoffs and spacers (male-female metal parts) are checked on the shank and grip only.

    /tmp/microduck-cad-venv/bin/python check_screws.py      (seconds; writes checks/check_screws.json, exits 1 on a failure)
"""
import json
import sys
from pathlib import Path
import numpy as np

H = Path(__file__).resolve().parent
sys.path.insert(0, str(H))
import check_parts as C  # noqa: E402  (loaders, world file list and backpack shift; nothing runs at import)

PRINTED = set(C.PARTS)
HEAD = {"M2": (3.8, 2.0), "M3": (5.5, 3.0)}              # socket head diameter, height (ISO 4762); pan/self-tap heads are smaller
OWNERS = {   # guide part key -> check solid name (guide/build_flight_guide.py screw_owner)
    "wing_plate": "wing_plate", "tray_L": "tray_L", "tray_R": "tray_R", "nacelle_inner_L": "nacelle_inner_L",
    "nacelle_inner_R": "nacelle_inner_R", "fc_bracket": "fc_bracket", "rear_pack": "rear_pack",
    "fan_FL": "dummy:fan_front_L", "fan_RL": "dummy:fan_rear_L", "fan_FR": "dummy:fan_front_R", "fan_RR": "dummy:fan_rear_R",
    "esc": "dummy:fc_esc_stack", "fc": "dummy:fc_esc_stack", "mtf01": "dummy:mtf01",
}


def owners(sid):
    from screw_owners import screw_owner   # noqa: E402  (one owner table for the guide and this check)
    o = screw_owner(sid)
    return {OWNERS[v] for v in o.values()}, OWNERS[o["intoPart"]]


def length_of(spec):
    import re
    m = re.match(r"(M[23]) x (\d+)", spec)
    return m.group(1), float(m.group(2))


def main():
    screws = json.loads((C.B / "screws.json").read_text())
    screws = screws if isinstance(screws, list) else screws["screws"]
    solids = {n: C.load(C.B / f"{n}-world.stl") for n in C.PARTS}
    solids.update({f"dummy:{n}": C.load(C.B / f"dummy_{n}-world.stl") for n in C.DUMMIES})
    for f in C.world_files():
        shift = [C.BACKPACK_SHIFT, 0, 0] if f.name.startswith(C.BACKPACK) else None
        solids[f.stem] = C.load(f, shift)
    pts = np.array([s["seat"] for s in screws], float)
    lo, hi = pts.min(0) - 25, pts.max(0) + 25
    solids = {k: m for k, m in solids.items() if m.is_watertight and not (np.any(m.bounds[1] < lo) or np.any(m.bounds[0] > hi))}
    out, fails = [], []
    for s in screws:
        size, L = length_of(s["spec"])
        standoff = "standoff" in s["spec"] or "spacer" in s["spec"]
        own, into = owners(s["id"])
        c, a = np.array(s["seat"], float), np.array(s["axis"], float)
        a /= np.linalg.norm(a)
        u = np.cross(a, [1, 0, 0] if abs(a[0]) < 0.9 else [0, 1, 0]); u /= np.linalg.norm(u); v = np.cross(a, u)
        r = 1.0 if size == "M2" else 1.5
        t = np.linspace(0.3, L - 0.2, max(8, int(L / 0.25)))
        axis_p = c + np.outer(t, a)
        res = dict(id=s["id"], spec=s["spec"], owners=sorted(own), shank_in={}, grip=None, head_in={})
        for k, m in solids.items():
            if not (np.all(m.bounds[1] >= axis_p.min(0) - 1) and np.all(m.bounds[0] <= axis_p.max(0) + 1)):
                continue
            n = int(m.contains(axis_p).sum())
            if n:
                res["shank_in"][k] = round(n * (t[1] - t[0]), 2)
        bad = {k: mm for k, mm in res["shank_in"].items() if mm > 0.3 and not (k in own and k not in PRINTED)}
        if bad:
            fails.append(f"{s['id']}: shank runs {bad} mm through solid material (no hole there)")
        if into in PRINTED:
            bite = float(s.get("bite") or min(L - float(s.get("through_mm") or 0), 4.0))
            tb = np.linspace(max(0.3, L - bite), L - 0.3, 10)
            ang = np.linspace(0, 2 * np.pi, 16, endpoint=False)
            ring = np.array([c + ti * a + (r + 0.5) * (np.cos(q) * u + np.sin(q) * v) for ti in tb for q in ang])
            frac = float(solids[into].contains(ring).mean())
            res["grip"] = round(frac, 2)
            if frac < 0.6:
                fails.append(f"{s['id']}: only {frac:.0%} of plastic round its last {bite:.1f} mm in {into} (screw grips little or nothing)")
        if not standoff:
            hd, hh = HEAD[size]
            g = np.linspace(-hd / 2, hd / 2, 9)
            disc = [(x, y) for x in g for y in g if x * x + y * y <= (hd / 2) ** 2]
            head_p = np.array([c - h * a + x * u + y * v for h in np.linspace(0.1, hh, 6) for x, y in disc])
            for k, m in solids.items():
                if not (np.all(m.bounds[1] >= head_p.min(0) - 1) and np.all(m.bounds[0] <= head_p.max(0) + 1)):
                    continue
                n = int(m.contains(head_p).sum())
                if n:
                    res["head_in"][k] = round(n / len(head_p), 3)
            hb = {k: f for k, f in res["head_in"].items() if f > 0.02}
            if hb:
                fails.append(f"{s['id']}: head inside {hb} (fraction of the head volume)")
        out.append(res)
    (C.OUT / "check_screws.json").write_text(json.dumps(dict(screws=out, fails=fails), indent=1))
    for r_ in out:
        print(f"  {r_['id']:16s} grip {r_['grip']}  shank_in {r_['shank_in']}  head_in {r_['head_in']}")
    print(f"{len(out)} screws, {len(fails)} fail")
    for f in fails:
        print("FAIL", f)
    raise SystemExit(1 if fails else 0)


if __name__ == "__main__":
    main()
