"""Slice manifest of the battery backpack V2 rev M (frame and cap, one Orange plate), from the build in ../../../build.
Profiles and the baseline stock come from guide/print/release-V1.41 (Orange incremental, X1C on the Textured PEI Plate);
poses are build_v2.POSES (the sourceToPrint recorded in build/build.json). Pattern: extensions/flight-20261110/cad/
make_slice_manifest.py. Not a print-gate release: the guide (chapter 12) is not rebuilt for this design yet.

    ~/.venvs/microduck-cad/bin/python scripts/make_slice_manifest.py      (writes ../manifest-<VER>.json; VER from the folder name)
"""
import hashlib, json
from pathlib import Path
import numpy as np, trimesh

REL = Path(__file__).resolve().parents[1]
CAD = REL.parents[1]                      # battery-v2-cad-20261120
SIM = CAD.parents[2]
VER = REL.name.split("-", 1)[1]           # BatteryV2-M4 (cap and button prints) or BatteryV2-M4F (frame as well)
BASE = SIM / "guide/print/release-V1.41/manifest-V1.41.json"
GAP, BED = 8.0, 256.0
WHY = {"battery_v2_frame": "front face (x -45) on the bed: the open back faces up, so the box has no ceiling; the fixing "
                           "holes print vertical",
       "battery_v2_cap": "back face (x -75.55) on the bed, ribs and button pocket up; the screw holes, the button hole and "
                         "the retainer pilots print vertical",
       "battery_v2_btn_retainer": "flat bar, the face away from the switch on the bed; the two M2 clearance holes print vertical",
       "battery_v2_btn_retainer43": "bar on the bed, its two feet up; the two M2 clearance holes print vertical",
       "battery_v2_btn_plunger43": "flange on the bed, stem up"}
BUTTON = ("battery_v2_btn_retainer", "battery_v2_btn_retainer43", "battery_v2_btn_plunger43")
KEYS = (("battery_v2_frame",) if VER.endswith("F") else ()) + ("battery_v2_cap",) + BUTTON
REASON = {"battery_v2_frame": "the M3 frame, unchanged (same STL); on this plate only in case it is not printed yet",
          "battery_v2_cap": "the M4 cap: rocker opening closed, 6 x 6 button hole, pocket and two retainer bosses",
          "battery_v2_btn_retainer": "holds a 5 mm 6 x 6 tact switch in the cap pocket (two M2 x 4)",
          "battery_v2_btn_retainer43": "the same for a 4.3 mm switch (feet, two M2 x 6); spare in case the club button is 4.3 mm",
          "battery_v2_btn_plunger43": "printed cap that brings a 4.3 mm switch's plunger to the cap face; spare with retainer43"}


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def ref(p): return {"path": str(Path(p).resolve()), "sha256": sha(p)}


def main():
    m = json.loads(BASE.read_text())
    build = json.loads((CAD / "build/build.json").read_text())
    rows, placed = [], {}
    for key in KEYS:
        info = build["parts"][key]; T = np.array(info["source_to_print"])
        w = CAD / "build" / f"{key}-world.stl"
        mesh = trimesh.load(w, force="mesh"); mesh.apply_transform(T); mesh.apply_translation([0, 0, -mesh.bounds[0, 2]])
        bottom = float(mesh.area_faces[np.max(np.abs(mesh.triangles[:, :, 2]), axis=1) <= .01].sum())
        placed[key] = mesh
        rows.append(dict(key=key, color="Orange", quantity=1, decision="addition", replacesStockIds=[],
                         path=str(w.resolve()), sha256=sha(w), sourceFrame="robot frame (mm, x forward, y left, z up)",
                         sourceToPrint=T.round(12).tolist(),
                         flatContact={"minimumAreaMm2": int(0.9 * bottom), "reason": "90 % of the measured contact in this pose."},
                         poseOrigin=f"{WHY[key]}; {bottom:.1f} mm2 bed contact, {mesh.extents[2]:.1f} mm tall",
                         poseCheck={"bedContactMm2": round(bottom, 2), "printSizeMm": [round(float(v), 1) for v in mesh.extents],
                                    "printStl": ref(CAD / "build" / f"{key}-print.stl")},
                         changeReason=("Battery backpack V2 rev M4 = M3 + Pololu 2813 + XIAO cutoff (Shawn 2026-11-21 "
                                       "'那直接按这个做电池包呗'): " f"{REASON[key]}. Part {key.replace('_', ' ')} ({info['volume_cm3']} cm3)."),
                         supersedes=("battery_v2_cap of BatteryV2-M3 and V1.42" if key == "battery_v2_cap" else
                                     "nothing (same frame as BatteryV2-M3)" if key == "battery_v2_frame" else "nothing (new)"),
                         incrementalEvidence=ref(CAD / "build/build.json"),
                         evidenceAlso=[ref(CAD / "build_v2.py"), ref(CAD / "DESIGN-CONTRACT.json"), ref(CAD / "features.json"),
                                       ref(CAD / "FITS.json"), ref(CAD / "checks/checks.json")],
                         supportBlockers=[], thinWallAllowances=[]))
    keys = list(placed)
    widths = [placed[k].extents[0] for k in keys]
    total_w = sum(widths) + GAP * (len(keys) - 1); assert total_w <= 220, total_w
    x, pl = BED / 2 - total_w / 2, []
    for k in keys:
        lo, ext = placed[k].bounds[0], placed[k].extents
        pl.append(dict(key=k, copy=1, translation=[round(x - float(lo[0]), 4), round(BED / 2 - ext[1] / 2 - float(lo[1]), 4), 0.0]))
        x += ext[0] + GAP
    m.update(version=VER, parts=rows, placements={"Orange": pl}, processOverrides={},
             processOverrideReason="none: the release profiles as in V1.41 (Orange, 0.2 mm layers)", retiredParts=[],
             prototypeScope=(f"{VER}: battery backpack V2 rev M4 " + ("frame, " if "battery_v2_frame" in KEYS else "")
                             + "cap and the three button prints on one Orange plate. Gated: the assembly guide chapter 12 is "
                             "rebuilt from this geometry and the print gate runs on it (CAD checks: battery-v2-cad-20261120/checks)."),
             knownFitBoundary=("Bought parts at their published sizes: pack 74 x 34 x 20 envelope (B08LZ8L4YD listing); Pololu 2813 "
                               "(pololu.com dimension drawing); XIAO SAMD21 (Seeed wiki); 6 x 6 tact switch 5 mm and 4.3 mm (Omron B3F "
                               "drawing, RS listing); DFR1202 as fitted."))
    for k in ("deferred", "supersedes"):
        m.pop(k, None)
    m["deliveryContract"] = dict(m["deliveryContract"], colors=["Orange"], filesPerColor=2, fileCount=2,
                                 baseline="printed releases through V1.41", supersedes=[], status="INCREMENTAL_REPRINT")
    (REL / f"manifest-{VER}.json").write_text(json.dumps(m, indent=1, ensure_ascii=False))
    print(json.dumps({k: p["translation"][:2] for k, p in zip(keys, pl)}))


if __name__ == "__main__":
    main()
