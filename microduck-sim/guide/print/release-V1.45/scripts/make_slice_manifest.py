"""Slice manifest of V1.45: everything MicroDuck still has to print, on one Orange plate, for the H2S only.
V1.45 replaces the unprinted V1.44:
- battery backpack V2 rev M5: frame and cap (battery-v2-cad-20261120/build_v2.py, REV "M5"). Shawn 2026-11-21 chose to
  re-solder the switch ("R 重焊", "那如果代价很大的话，那就还是重新焊呗"): the switch leads leave the lugs sideways, plug 2
  gets its own slot in the frame (F10), and the high-left cap boss moves out of plug 2's insertion path;
- A7Z roof saddle V5 body (a7z-saddle/build_saddle.py): the USB shelf carries the USB adapter only ("延长板只应该照顾转接头，
  而不应该照顾那根USB线"), 2.6 mm thick, bottom on the floor underside so it prints on the bed, top 1.0 mm under the adapter;
- the roof plate and the PRINT-FIT pilot coupon, unchanged from V1.44.
Rows of the changed parts are built fresh from the current STLs; the unchanged rows are taken from V1.44 and re-bound.
Two rows on the plate: backpack frame, cap and saddle body, then the roof plate and the coupon, centred on the bed.

    ~/.venvs/microduck-cad/bin/python scripts/make_slice_manifest.py      (writes ../manifest-V1.45.json)
"""
import hashlib, json
from pathlib import Path
import numpy as np, trimesh

REL = Path(__file__).resolve().parents[1]
PRINT = REL.parent
VER = "V1.45"
V144 = PRINT / "release-V1.44/manifest-V1.44.json"
BAT = PRINT / "battery-v2-cad-20261120"
SAD = PRINT / "a7z-saddle"
GAP, BED, MAXW = 8.0, 256.0, 220.0
ROWS = (("battery_v2_frame", "battery_v2_cap", "saddle_body"), ("roof_plate", "pilot_coupon"))   # V5 shelf widens the saddle: four in a row is 229.7 mm
NOT_PRINTED = "(V1.42 to V1.44 were not printed)"


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def ref(p): return {"path": str(Path(p).resolve()), "sha256": sha(p)}


def bottom_mm2(mesh):
    return float(mesh.area_faces[np.max(np.abs(mesh.triangles[:, :, 2] - mesh.bounds[0, 2]), axis=1) <= .01].sum())


def rebind(r):
    """Same part bytes; evidence files re-bound to their current content."""
    r = json.loads(json.dumps(r))
    assert sha(r["path"]) == r["sha256"], f"{r['key']}: {r['path']} changed since V1.44"
    for ev in [r["incrementalEvidence"]] + r.get("evidenceAlso", []) + [r["poseCheck"]["printStl"]]:
        ev["sha256"] = sha(ev["path"])
    return r


def battery_row(r44, build):
    """Battery V2 M5 part: world STL and print STL as build_v2.py wrote them; pose from build.json."""
    r = json.loads(json.dumps(r44)); key = r["key"]; part = build["parts"][key]
    assert build["rev"] == "M5", build["rev"]
    w, ps = BAT / "build" / f"{key}-world.stl", BAT / "build" / f"{key}-print.stl"
    T = np.array(part["source_to_print"], dtype=float)
    mesh = trimesh.load(w, force="mesh"); mesh.apply_transform(T); mesh.apply_translation([0, 0, -mesh.bounds[0, 2]])
    pm = trimesh.load(ps, force="mesh")
    assert np.allclose(mesh.bounds, pm.bounds, atol=0.02), (key, mesh.bounds, pm.bounds)   # print STL is this pose
    contact = bottom_mm2(mesh)
    r.update(path=str(w), sha256=sha(w), sourceToPrint=T.tolist(),
             flatContact={"minimumAreaMm2": int(0.9 * contact), "reason": "90 % of the measured contact in this pose."},
             poseOrigin=r["poseOrigin"].rsplit(";", 1)[0] + f"; {contact:.1f} mm2 bed contact, {mesh.extents[2]:.1f} mm tall",
             poseCheck={"bedContactMm2": round(contact, 2), "printSizeMm": [round(float(v), 1) for v in mesh.extents],
                        "printStl": ref(ps)},
             changeReason=("Battery backpack V2 rev M5 (Shawn 2026-11-21 '那如果代价很大的话，那就还是重新焊呗'): the Swann 39 "
                           "switch joints are re-soldered so the leads leave the lugs sideways; plug 2 passes through its own frame "
                           "slot (F10, x -60.2..-49.2, y 22.6..29.5) and the high-left cap boss moved to z 26.5, out of its "
                           f"insertion path. {key.replace('_', ' ')} {part['volume_cm3']} cm3. Replaces the unprinted M3 of V1.44."),
             supersedes=("battery_v2_frame/battery_v2_cap rev M3 of V1.44 (never printed); battery_backpack_frame of V1.40 and "
                         "battery_backpack_cap/battery_hatch of V1.41 on the robot"),
             incrementalEvidence=ref(BAT / "build/build.json"))
    r["evidenceAlso"] = [ref(e["path"]) for e in r.get("evidenceAlso", [])]
    return r


def saddle_row(r44, build):
    """Saddle V5 body: guide-world STL, upright (identity), print STL exported fresh."""
    r = json.loads(json.dumps(r44)); key = r["key"]
    w = PRINT / "world" / f"{key}.stl"
    assert sha(w) == sha(SAD / "build" / f"{key}-world.stl"), f"{w} is not the current build (run to_guide_world.py)"
    T = np.array(r["sourceToPrint"], dtype=float)
    mesh = trimesh.load(w, force="mesh"); mesh.apply_transform(T); mesh.apply_translation([0, 0, -mesh.bounds[0, 2]])
    ps = SAD / "build" / f"{key}-print.stl"; mesh.export(ps)
    contact = bottom_mm2(mesh)
    vol = build["parts"].get(key, {}).get("volume_cm3", round(float(mesh.volume) / 1000, 2))
    r.update(path=str(w.resolve()), sha256=sha(w),
             flatContact={"minimumAreaMm2": int(0.9 * contact), "reason": "90 % of the measured contact in this pose."},
             poseOrigin=("the flat floor underside (z 44.1) on the bed, with the USB shelf bottom flush with it, so the taped face "
                         "and the shelf underside are bed faces; walls, the four board bosses, the rear port window, the +y bulge "
                         "channel, exhaust slots and the side lid-screw holes print vertical; the board-screw pockets and the two "
                         "roof-screw pockets open on the bed; tree support only under the port window top and the front wall slot; "
                         f"{contact:.1f} mm2 bed contact, {mesh.extents[2]:.1f} mm tall"),
             poseCheck={"bedContactMm2": round(contact, 2), "printSizeMm": [round(float(v), 1) for v in mesh.extents],
                        "printStl": ref(ps)},
             changeReason=("A7Z roof saddle V5 (concept A, Shawn 2026-11-21 '按 A 做'): the V4 body plus a rear shelf under the USB "
                           "adapter, x -61.5..-45, y -16..12.1, z 44.1..46.7, 2.6 mm thick, top 1.0 mm under the adapter for two "
                           "layers of 0.5 mm foam tape; it carries the adapter only ('延长板只应该照顾转接头，而不应该照顾那根USB线'), "
                           f"the USB-A plug hangs from the adapter. Volume {vol} cm3. Replaces the unprinted V4 body of V1.44."),
             supersedes="saddle_body V4 of V1.44 (never printed); saddle_body of V1.35 on the robot",
             incrementalEvidence=ref(SAD / "build/build.json"))
    r["evidenceAlso"] = [ref(e["path"]) for e in r.get("evidenceAlso", [])]
    return r


def main():
    m44 = json.loads(V144.read_text())
    old = {r["key"]: r for r in m44["parts"]}
    bat, sad = json.loads((BAT / "build/build.json").read_text()), json.loads((SAD / "build/build.json").read_text())
    src = {"battery_v2_frame": battery_row(old["battery_v2_frame"], bat),
           "battery_v2_cap": battery_row(old["battery_v2_cap"], bat),
           "saddle_body": saddle_row(old["saddle_body"], sad),
           "roof_plate": rebind(old["roof_plate"]),
           "pilot_coupon": rebind(old["pilot_coupon"])}
    src["roof_plate"]["changeReason"] = (src["roof_plate"]["changeReason"].split(" Carried into ")[0]
                                         + f" Carried into {VER} unchanged {NOT_PRINTED}, pose as there.")
    rows, placed = [], {}
    for key in [k for row in ROWS for k in row]:
        r = src[key]
        mesh = trimesh.load(r["path"], force="mesh"); mesh.apply_transform(np.array(r["sourceToPrint"]))
        mesh.apply_translation([0, 0, -mesh.bounds[0, 2]]); placed[key] = mesh
        assert [round(float(v), 1) for v in mesh.extents] == r["poseCheck"]["printSizeMm"], (key, mesh.extents)
        rows.append(r)
    band = [max(placed[k].extents[1] for k in row) for row in ROWS]
    total_h = sum(band) + GAP * (len(ROWS) - 1); assert total_h <= MAXW, total_h
    y0, pl = BED / 2 + total_h / 2, []
    for row, h in zip(ROWS, band):
        total_w = sum(placed[k].extents[0] for k in row) + GAP * (len(row) - 1); assert total_w <= MAXW, (row, total_w)
        x, yc = BED / 2 - total_w / 2, y0 - h / 2
        for k in row:
            lo, ext = placed[k].bounds[0], placed[k].extents
            pl.append(dict(key=k, copy=1, translation=[round(x - float(lo[0]), 4), round(yc - ext[1] / 2 - float(lo[1]), 4), 0.0]))
            x += ext[0] + GAP
        y0 -= h + GAP
    m = dict(m44)
    m.update(version=VER, parts=rows, placements={"Orange": pl},
             retiredParts=[
                 {"part": f"battery_v2_frame and battery_v2_cap rev M3 (V1.44; frame sha256 {old['battery_v2_frame']['sha256'][:12]}, "
                          f"cap sha256 {old['battery_v2_cap']['sha256'][:12]}) and saddle_body V4 (V1.44, sha256 "
                          f"{old['saddle_body']['sha256'][:12]})",
                  "printed": "never printed",
                  "reason": "Shawn 2026-11-21 held V1.44 ('V1.44 先别打'); the switch is re-soldered (M5) and the saddle gets the adapter shelf (V5)"}]
             + m44["retiredParts"],
             prototypeScope=(f"{VER}: one Orange plate, H2S only, Bambu PLA Silk+, 100 % infill: battery backpack V2 rev M5 frame and "
                             "cap (Swann 39 switch, re-soldered joints), the A7Z roof saddle V5 body (adapter shelf) and the roof "
                             "plate, and the PRINT-FIT pilot coupon. Replaces the unprinted V1.44. Gated: the assembly guide is built "
                             "from this geometry and the print gate runs on it."))
    m["deliveryContract"] = dict(m44["deliveryContract"],
                                 baseline="printed releases through V1.41 (V1.35 saddle printed; V1.42 to V1.44, BatteryV2-M3, -M4, -M4F not printed)",
                                 supersedes=["V1.44"] + m44["deliveryContract"]["supersedes"])
    (REL / f"manifest-{VER}.json").write_text(json.dumps(m, indent=1, ensure_ascii=False))
    print(json.dumps({p["key"]: p["translation"][:2] for p in pl}))
    print(json.dumps({r["key"]: r["poseCheck"]["printSizeMm"] + [r["poseCheck"]["bedContactMm2"]] for r in rows}))


if __name__ == "__main__":
    main()
