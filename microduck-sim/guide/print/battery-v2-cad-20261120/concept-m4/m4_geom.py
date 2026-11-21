"""M4 concept geometry (no CAD release): M3 backpack + Pololu 2813 + XIAO SAMD21 + RoboClub pushbutton.
Frame = guide/trunk frame of build_v2.py (mm, x forward, y left, z up). Inputs: inputs/ (M3 build/ copy).
Runs on the Mac mini: ~/.venvs/flight-cad/bin/python m4_geom.py   -> out/geom.json, out/parts/*.stl
"""
import json
from pathlib import Path
import numpy as np, trimesh, manifold3d as mf

HERE = Path(__file__).resolve().parent
INP = HERE / "inputs"; OUT = HERE / "out"; (OUT / "parts").mkdir(parents=True, exist_ok=True)

def box(lo, hi):
    lo, hi = np.array(lo, float), np.array(hi, float)
    return mf.Manifold.cube(tuple(hi - lo)).translate(tuple(lo))
def U(ms): return mf.Manifold.batch_boolean(list(ms), mf.OpType.Add)
def load_mf(p):
    m = trimesh.load(p, force="mesh", process=True); m.merge_vertices()
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
def to_tm(M):
    g = M.to_mesh(); return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=True)
def cyl_x(c_yz, r, x0, x1, n=48):
    return mf.Manifold.cylinder(x1 - x0, r, r, n).rotate((0, 90, 0)).translate((x0, c_yz[0], c_yz[1]))

# ---------------------------------------------------------------- M3 numbers (build_v2.py, unchanged)
SPLIT_X, X_IN, ROOF_IN, WALL = -73.85, -47.0, 41.6, 1.7
Y_IN_L, Y_IN_R = 32.05 - WALL, -32.05 + WALL          # 30.35, -30.35

# ---------------------------------------------------------------- Pololu 2813 (pololu.com/product/2813, dimension
# diagram psw03b 2016-01-12): PCB 20.3 x 25.4 x 1.57 (+-0.3 edge), parts 2.4 tall on top, onboard button 1.9 tall.
# Big holes d 2.18 on one 20.3 edge, 2.29 in, at 2.64 / 7.64 / 12.64 / 17.64 (VIN, GND, GND, VOUT seen from the top);
# 0.1" rows 1.27 in from the long edges, pins 5.08 .. 22.86 from the big-hole edge.
# Placement: under the roof in the Swann 39's old room, component side DOWN, back taped to the roof with two layers
# of 1 mm foam tape (the solder fillets of wires pushed in from below stay inside the 2 mm tape gap).
P_L, P_W, P_T, P_PARTS, TAPE2 = 25.4, 20.3, 1.57, 2.4, 2.0
PY0, PY1 = Y_IN_L - 0.5 - P_L, Y_IN_L - 0.5           # 4.45 .. 29.85 (25.4 along y, big-hole edge at the left end)
PX0 = (SPLIT_X + X_IN) / 2 - P_W / 2; PX1 = PX0 + P_W  # centred in the depth: -70.575 .. -50.275
PZ_TAPE = (ROOF_IN - TAPE2, ROOF_IN)                   # 39.6 .. 41.6
PZ_PCB = (PZ_TAPE[0] - P_T, PZ_TAPE[0])                # 38.03 .. 39.6
PZ_PARTS = (PZ_PCB[0] - P_PARTS, PZ_PCB[0])            # 35.63 .. 38.03
# seen from above (the back side up) the board is the "bottom view": VIN row at the front edge, VOUT row at the rear
BIG_Y = PY1 - 2.29
BIG = {"VIN": PX1 - 2.64, "GND_in": PX1 - 7.64, "GND_out": PX1 - 12.64, "VOUT": PX1 - 17.64}   # x of each big hole
ROW_VIN_X, ROW_VOUT_X = PX1 - 1.27, PX0 + 1.27
def pin_y(k): return PY1 - (5.08 + 2.54 * k)           # k = 0 .. 7 from the big-hole end
PINS = {"OFF": (ROW_VIN_X, pin_y(5)), "GND_pin": (ROW_VIN_X, pin_y(3)), "A": (ROW_VOUT_X, pin_y(5)),
        "B": (ROW_VOUT_X, pin_y(4)), "VOUT_pin": (ROW_VOUT_X, pin_y(0))}

# ---------------------------------------------------------------- XIAO SAMD21 (rev B place, 24c180ae build_v2.py):
# 21 x 17.5 envelope, 4.5 with USB-C, taped by its back to the right wall, USB end at the back (cap side)
XIAO = ((-72.3, -29.35, 18.0), (-51.3, -24.85, 35.5))   # rev B place moved 1.0 forward and 0.5 up: 1.0 mm or more all round
XIAO_TAPE = ((-72.3, Y_IN_R, 18.0), (-51.3, -29.35, 35.5))

# ---------------------------------------------------------------- RoboClub breadboard pushbutton, 6 x 6 tactile
# (body 6 x 6 x 3.5, actuator d 3.5, 1.5 above the body for the common 5 mm switch; legs 6.5 x 4.5, 3.5 long).
# Body front on the cap's inner face in a printed seat on the cap; a printed back shelf takes the press.
BTN_YC, BTN_ZC = 18.0, 30.0
BTN_BODY = ((SPLIT_X, BTN_YC - 3.0, BTN_ZC - 3.0), (SPLIT_X + 3.5, BTN_YC + 3.0, BTN_ZC + 3.0))
BTN_ACT_R, BTN_ACT_H = 1.75, 1.5
BTN_LEGS = ((SPLIT_X + 3.5, BTN_YC - 3.6, BTN_ZC - 2.6), (SPLIT_X + 3.5 + 3.5 + 2.0, BTN_YC + 3.6, BTN_ZC + 2.6))   # + solder/bend room
SEAT_SHELF = ((SPLIT_X + 3.5, BTN_YC - 2.7, BTN_ZC - 4.1), (SPLIT_X + 4.7, BTN_YC + 2.7, BTN_ZC + 4.1))
SEAT_WALLS = [((SPLIT_X, BTN_YC - 3.5, BTN_ZC + 3.5), (SPLIT_X + 3.5, BTN_YC + 4.2, BTN_ZC + 4.7)),   # top
              ((SPLIT_X, BTN_YC - 3.5, BTN_ZC - 4.7), (SPLIT_X + 3.5, BTN_YC + 4.2, BTN_ZC - 3.5)),   # bottom
              ((SPLIT_X, BTN_YC - 4.7, BTN_ZC - 4.7), (SPLIT_X + 3.5, BTN_YC - 3.5, BTN_ZC + 4.7))]  # stop at -y (slides in from +y)
BTN_HOLE_D = 4.5

# ---------------------------------------------------------------- balance tap: the pack's XH-3P plug pushed onto a
# 3-pin 0.1" header pigtail (middle pin only wired, 62 k + 62 k right at the pin), lying on the roof like plug 1
TAP = ((-75.0, 4.0, 43.2), (-61.0, 11.6, 49.0))     # XH-3P housing (9.9 x 5.75 x 7.8) on a 3-pin header strip, lying flat


def parts():
    P = {}
    P["Pololu PCB"] = box((PX0, PY0, PZ_PCB[0]), (PX1, PY1, PZ_PCB[1]))
    P["Pololu tape"] = box((PX0 + 3.5, PY0 + 4.0, PZ_TAPE[0]), (PX1 - 3.5, PY1 - 6.0, PZ_TAPE[1]))
    # parts side (down): two MOSFETs at the big-hole half, small parts and the onboard button at the far half
    mos = []
    for xc in (PX0 + 6.3, PX1 - 6.3):
        mos.append(box((xc - 3.3, BIG_Y - 12.5, PZ_PARTS[0]), (xc + 3.3, BIG_Y - 4.0, PZ_PARTS[1])))
    P["Pololu MOSFETs"] = U(mos)
    P["Pololu small parts"] = box((PX0 + 3.0, PY0 + 0.3, PZ_PARTS[1] - 1.9), (PX1 - 3.0, BIG_Y - 13.0, PZ_PARTS[1]))
    P["XIAO SAMD21"] = box(*XIAO)
    P["XIAO tape"] = box(*XIAO_TAPE)
    P["XIAO USB-C"] = box((-72.3, -28.35, 26.75 - 4.47), (-65.0, -25.15, 26.75 + 4.47))
    P["button body"] = box(*BTN_BODY)
    P["button actuator"] = cyl_x((BTN_YC, BTN_ZC), BTN_ACT_R, SPLIT_X - BTN_ACT_H, SPLIT_X)
    P["button legs+solder"] = box(*BTN_LEGS)
    P["button seat (printed, cap)"] = U([box(*SEAT_SHELF)] + [box(*w) for w in SEAT_WALLS])
    P["balance tap header (on roof)"] = box(*TAP)
    return P


def wires():
    """Centre lines of the new leads (for the picture; leads are flexible, so they are not clearance-checked)."""
    zU = PZ_PARTS[0]
    W = {
        # Pololu lead in: plug 1 (outside on the roof) down through the roof slot, across under the board, up into
        # VIN and the first GND hole (pushed in from below)
        "VIN": [(-70.0, -12.0, 44.0), (-70.0, -12.0, 37.0), (-58.0, 0.0, 33.0), (BIG["VIN"], BIG_Y - 4.0, 32.5), (BIG["VIN"], BIG_Y, 32.5), (BIG["VIN"], BIG_Y, zU)],
        "GND_in": [(-68.0, -10.0, 44.0), (-68.0, -10.0, 36.5), (-60.0, 0.0, 32.0), (BIG["GND_in"], BIG_Y - 4.0, 31.5), (BIG["GND_in"], BIG_Y, 31.5), (BIG["GND_in"], BIG_Y, zU)],
        # Pololu lead out: VOUT and the second GND hole straight down the left wing to plug 2 (DFR1202 feed)
        "VOUT": [(BIG["VOUT"], BIG_Y, zU), (BIG["VOUT"], BIG_Y, 30.0), (-62.0, 27.6, 22.0), (-62.0, 27.6, 16.0)],
        "GND_out": [(BIG["GND_out"], BIG_Y, zU), (BIG["GND_out"], BIG_Y, 30.0), (-59.0, 27.2, 22.0), (-59.0, 27.2, 16.0)],
        # signal leads (28 AWG)
        "A": [(PINS["A"][0], PINS["A"][1], zU), (PINS["A"][0], PINS["A"][1], 33.5), (-69.0, BTN_YC - 2.25, 33.5), (-69.0, BTN_YC - 2.25, BTN_ZC + 2.25)],
        "B": [(PINS["B"][0], PINS["B"][1], zU), (PINS["B"][0], PINS["B"][1], 34.0), (-68.5, BTN_YC + 2.25, 34.0), (-68.5, BTN_YC + 2.25, BTN_ZC - 2.25)],
        "OFF": [(PINS["OFF"][0], PINS["OFF"][1], zU), (PINS["OFF"][0], PINS["OFF"][1], 33.0), (-55.0, -10.0, 33.0), (-55.0, -24.5, 35.5)],
        "A0 sense": [(PINS["VOUT_pin"][0], PINS["VOUT_pin"][1], zU), (-68.0, PINS["VOUT_pin"][1], 34.0), (-62.0, 0.0, 34.5), (-60.0, -24.5, 35.5)],
        "GND_xiao": [(PINS["GND_pin"][0], PINS["GND_pin"][1], zU), (PINS["GND_pin"][0], PINS["GND_pin"][1], 34.5), (-57.0, -10.0, 34.0), (-57.0, -24.5, 17.5)],
        "A1 tap": [(-63.0, 7.5, 44.0), (-64.0, -6.0, 42.0), (-64.0, -6.0, 38.0), (-64.0, -24.5, 35.5)],
        # XIAO 5 V from the DFR1202 VOUT pad (x -51.5..-48.0, z -9.5), up the DFR's free side and over the pack top
        "5V_xiao": [(-49.7, 17.8, -10.5), (-48.5, 23.0, -5.0), (-48.5, 23.0, 24.0), (-50.0, 12.0, 31.5), (-53.0, -10.0, 31.5), (-53.0, -24.5, 17.5)],
    }
    return W


def main():
    P = parts()
    frame = load_mf(INP / "battery_v2_frame-world.stl"); cap = load_mf(INP / "battery_v2_cap-world.stl")
    keep = {}
    for f in sorted((INP / "parts").glob("*-world.stl")):
        n = f.stem.replace("-world", "")
        if n.startswith("Swann"): continue           # the rocker leaves in M4
        keep[n] = load_mf(f)
    out = {"placement": dict(pololu=dict(x=(PX0, PX1), y=(PY0, PY1), z_tape=PZ_TAPE, z_pcb=PZ_PCB, z_parts=PZ_PARTS,
                                         big_holes_x=BIG, big_hole_y=BIG_Y, pins=PINS),
                             xiao=XIAO, button=dict(yc=BTN_YC, zc=BTN_ZC, body=BTN_BODY, hole_d=BTN_HOLE_D), tap=TAP)}
    # the M3 cap minus its switch pads is the M4 cap without the new seat; the seat is checked against everything else
    M3_PADS = U([box((SPLIT_X - 0.02, -2.6, 29.8), (SPLIT_X + 1.32, 0.1, 41.4)), box((SPLIT_X - 0.02, 27.5, 29.8), (SPLIT_X + 1.32, 30.4, 41.4))])
    cap4 = cap - M3_PADS
    obst = {"frame": frame, "cap (M3 less switch pads)": cap4, **keep}
    gaps = {}
    for pn, pm in P.items():
        if pn == "balance tap header (on roof)": continue
        row = {}
        for on, om in obst.items():
            if pn.startswith("button seat") and on.startswith("cap"): continue   # the seat is part of the cap
            if pn in ("Pololu tape",) and on == "frame": continue                  # taped to the roof by design
            if pn == "XIAO tape" and on == "frame": continue                       # taped to the right wall by design
            if pn.startswith("button") and on.startswith("cap"): continue          # sits on / in the cap by design
            ov = (pm ^ om).volume()
            g = pm.min_gap(om, 6.0)
            if ov > 0.001 or g < 6.0: row[on] = dict(overlap_mm3=round(ov, 3), gap_mm=round(g, 3))
        # new-new pairs
        for qn, qm in P.items():
            if qn <= pn or qn.startswith("balance"): continue
            same = (pn.split()[0] == qn.split()[0])
            if same: continue
            ov = (pm ^ qm).volume(); g = pm.min_gap(qm, 6.0)
            if ov > 0.001 or g < 6.0: row[qn] = dict(overlap_mm3=round(ov, 3), gap_mm=round(g, 3))
        gaps[pn] = row
    out["gaps"] = gaps
    tight = []
    for pn, row in gaps.items():
        for on, v in row.items():
            tight.append((v["gap_mm"] if v["overlap_mm3"] <= 0.001 else -v["overlap_mm3"], pn, on))
    tight.sort()
    out["tightest"] = [dict(gap_or_minus_overlap=t[0], part=t[1], against=t[2]) for t in tight[:12]]
    out["wires"] = wires()
    for n, M in P.items():
        to_tm(M).export(OUT / "parts" / (n.replace(" ", "_").replace("(", "").replace(")", "").replace(",", "").replace("+", "_") + ".stl"))
    to_tm(cap4).export(OUT / "parts" / "cap_m3_less_pads.stl")
    # concept M4 cap for the picture: the Swann cutout (y 0.05..27.55, z 29.45..41.75) closed, the button hole and seat
    fill = box((-75.55, 0.05, 29.45), (SPLIT_X + 0.01, 27.55, 41.75)) ^ cap.hull()
    cap_m4 = (cap4 + fill - cyl_x((BTN_YC, BTN_ZC), BTN_HOLE_D / 2, -76.5, SPLIT_X + 0.5)) + P["button seat (printed, cap)"]
    to_tm(cap_m4).export(OUT / "parts" / "cap_m4_concept.stl")
    out["cap_m4_volume_cm3"] = round(cap_m4.volume() / 1000, 3); out["cap_m3_volume_cm3"] = round(cap.volume() / 1000, 3)
    (OUT / "geom.json").write_text(json.dumps(out, indent=1, default=float))
    (OUT / "geom.json").write_text(json.dumps(out, indent=1, default=float))
    for t in out["tightest"]: print(t)


if __name__ == "__main__":
    main()
