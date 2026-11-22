"""FlightPack-D2 nominal manifest with the battery backpack V2 (rev M5, Crazepony 2S 3000 mAh) in place of today's.

  ~/.venvs/microduck-cad/bin/python train/make_d2_bv2_manifest.py
    -> train/manifests/flightpack-d2-bv2-nominal.json (new; refuses to overwrite)

Input: train/manifests/flightpack-d2-nominal.json (make_d2_manifest.py). Every add-bp-* part (today's backpack, 103.1 g)
is removed and the rev M5 backpack is added as add-bv2-* parts, item by item as
guide/print/battery-v2-cad-20261120/mass_com.py lists them (its FACTOR and centre() are imported, its item list repeated
here because its main() writes checks/mass_com.json; build_v2.py is imported for its constants only, nothing is built):
printed frame and cap = CAD volume x 1.24 g/cm3 x 0.851 at the mesh centroid, mesh inertia tensor scaled to that mass;
battery 110 g (listing) at its envelope centre; switch, DFR1202, plug 1 and the leads with today's masses at their new
envelope centres; four cap screws with today's screw masses.

backpack-shift parts: sim/manifest.py removes the whole backpack's mass at its COM (backpack-shift-minus) and puts it back
FP.WING x_front - x_centre_back (6.9 mm) further back (backpack-shift-plus): in flight the backpack sits on the wing
plate. Rev M5 sits on the same plate (build_v2.flight_keepout, "6.9 mm back in flight"), so the two parts are rebuilt
with the same ids and the same shift for the new backpack's mass and COM. The shift is read from the input parts.
Positions are trunk_base frame (guide frame = sim trunk frame, build_v2 docstring), m.
"""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import trimesh

sys.dont_write_bytecode = True          # no __pycache__ under guide/print
FL = Path(__file__).resolve().parents[1]
MD = FL.parents[1]                       # microduck-sim
CADD = MD / "guide/print/battery-v2-cad-20261120"
IN = FL / "train/manifests/flightpack-d2-nominal.json"
NEW = FL / "train/manifests/flightpack-d2-bv2-nominal.json"
sys.path.insert(0, str(CADD))
import build_v2 as B                     # noqa: E402  (constants only; main() not called)
import mass_com as MC                    # noqa: E402  (FACTOR, centre; main() not called)

SRC = "guide/print/battery-v2-cad-20261120/mass_com.py method, rev M5 build outputs (build/build.json, 2026-11-21)"


def mm2m(v): return [round(float(x) / 1000.0, 6) for x in v]


def box_part(pid, g, lo, hi, src):
    return dict(id=pid, body="trunk_base", mass_kg=float(g) / 1000.0, position_m=mm2m(MC.centre(lo, hi)),
                dimensions_m=mm2m(np.array(hi) - np.array(lo)), basis="estimate", label="estimate", source=f"{src}; {SRC}")


def mesh_part(pid, stl):
    t = trimesh.load(stl, force="mesh")
    assert t.is_watertight, stl
    g = t.volume / 1000 * MC.FACTOR
    inertia = (t.moment_inertia / t.mass * (g / 1000.0) * 1e-6).tolist()      # mm^2 per unit mass -> kg m^2
    sha = hashlib.sha256(stl.read_bytes()).hexdigest()
    return dict(id=pid, body="trunk_base", mass_kg=g / 1000.0, position_m=mm2m(t.center_mass),
                inertia_about_com_kg_m2=inertia, basis="estimate", label="estimate",
                source=f"{stl.relative_to(MD.parent)}; watertight mesh volume x 1.24 g/cm3 PLA x 0.851 prior effective print "
                       f"fraction, mesh centroid/tensor. SHA256 {sha}. Not a scale measurement. {SRC}"), t.volume / 1000


def main():
    if NEW.exists():
        sys.exit(f"{NEW} exists; not overwriting")
    info = json.loads((B.OUT / "build.json").read_text())
    assert B.REV == "M5" and info["rev"] == "M5", (B.REV, info["rev"])
    assert np.allclose(info["battery"], B.BAT), "build.json battery differs from build_v2.BAT"
    assert [c["yz"] for c in info["cap_screws"]] == [list(c["yz"]) for c in B.CAP_SCREWS], "cap screws differ"
    man = json.loads(IN.read_text())
    parts = man["parts"]
    old_bp = [p for p in parts if p["id"].startswith("add-bp-")]
    g = {p["id"]: p["mass_kg"] * 1000 for p in old_bp}
    sm = next(p for p in parts if p["id"] == "backpack-shift-minus")
    sp = next(p for p in parts if p["id"] == "backpack-shift-plus")
    d = np.array(sp["position_m"]) - np.array(sm["position_m"])
    assert abs(d[1]) < 1e-9 and abs(d[2]) < 1e-9 and d[0] < 0, d
    shift_mm = round(-d[0] * 1000, 3)

    new = []
    for n in ("battery_v2_frame", "battery_v2_cap"):
        p, vol = mesh_part(f"add-bv2-{n.split('_')[-1]}-m5", B.OUT / f"{n}-world.stl")
        assert abs(vol - info["parts"][n]["volume_cm3"]) < 0.01, (n, vol)
        new.append(p)
    new.append(box_part("add-bv2-battery-crazepony-2s-3000", 110.0, *B.BAT,
                        "Crazepony 2S 3000 mAh listing 110 g, at its envelope centre (largest published size 20 x 34 x 74)"))
    new.append(box_part("add-bv2-switch", g["add-bp-switch"],
                        (B.SW_TX - 25.45, B.SW_YC - 13.65, B.SW_ZC - 5.75), (B.SW_TX - 9.0, B.SW_YC + 13.65, B.SW_ZC + 5.75),
                        "Swann 39 switch with leads, today's 14 g (add-bp-switch), at its rev M5 cap-pose envelope centre"))
    new.append(box_part("add-bv2-dfr1202", g["add-bp-dfr1202"], *B.DFR, "DFR1202, today's 6 g (add-bp-dfr1202)"))
    new.append(box_part("add-bv2-plug1", g["add-bp-plug1-top-d037"], *B.PLUG1, "plug 1 (mated XT30) on the roof, today's 3 g"))
    new.append(box_part("add-bv2-leads-plug2", g["add-bp-wires-d037"], *B.PLUG2,
                        "leads and plug 2, today's wires 6 g (add-bp-wires-d037), at the plug 2 envelope centre"))
    s8, s6 = g["add-bp-cap-screw-1"], g["add-bp-bar-screw-1"]
    for s in B.CAP_SCREWS:
        x0 = B.UP[0][0]
        lo = (x0, s["yz"][0] - 1.8, s["yz"][1] - 1.8)
        hi = (x0 + s["L"], s["yz"][0] + 1.8, s["yz"][1] + 1.8)
        new.append(box_part(f"add-bv2-screw-{s['id']}", s8 if s["L"] == 8 else s6, lo, hi,
                            f"M2 x {s['L']} cap screw, today's screw mass ({'add-bp-cap-screw-1' if s['L'] == 8 else 'add-bp-bar-screw-1'})"))

    m_new = sum(p["mass_kg"] for p in new)
    com_new = sum(np.array(p["position_m"]) * p["mass_kg"] for p in new) / m_new
    m_old = sum(p["mass_kg"] for p in old_bp)
    com_old = sum(np.array(p["position_m"]) * p["mass_kg"] for p in old_bp) / m_old
    assert abs(-sm["mass_kg"] - m_old) < 1e-9 and np.allclose(sm["position_m"], com_old, atol=2e-6), "shift parts not today's backpack"
    minus = dict(sm, mass_kg=-m_new, position_m=mm2m(com_new * 1000),
                 source=f"battery backpack V2 rev M5 add-bv2-* parts ({m_new * 1000:.1f} g) removed at their COM ...")
    plus = dict(sp, mass_kg=m_new, position_m=mm2m(com_new * 1000 + np.array([-shift_mm, 0, 0])),
                source=f"... and put back {shift_mm:.1f} mm behind (wing plate centre, cad/flight_params.WING x_front - "
                       f"x_centre_back; same shift as flightpack-d2-nominal.json backpack-shift parts)")
    out_parts = []
    for p in parts:
        if p["id"].startswith("add-bp-"):
            continue
        out_parts.append(minus if p["id"] == "backpack-shift-minus" else plus if p["id"] == "backpack-shift-plus" else p)
    out_parts.extend(new)
    in_sha = hashlib.sha256(IN.read_bytes()).hexdigest()
    out = dict(man, parts=out_parts,
               build=f"flightpack-d2-nominal.json (sha256 {in_sha[:16]}) with the battery backpack V2 rev M5 (Crazepony 2S "
                     f"3000 mAh, {m_new * 1000:.1f} g) in place of today's add-bp-* backpack ({m_old * 1000:.1f} g); "
                     "backpack-shift parts rebuilt for the new backpack; generated by train/make_d2_bv2_manifest.py, do not edit")
    NEW.write_text(json.dumps(out, indent=1))
    print(f"old backpack {m_old * 1000:.1f} g COM {np.round(com_old * 1000, 1).tolist()} mm")
    print(f"new backpack {m_new * 1000:.1f} g COM {np.round(com_new * 1000, 1).tolist()} mm (unshifted); shift {shift_mm} mm back")
    for p in new:
        print(f"  {p['id']}: {p['mass_kg'] * 1000:.2f} g at {np.round(np.array(p['position_m']) * 1000, 1).tolist()}")
    print(f"wrote {NEW}")


if __name__ == "__main__":
    main()
