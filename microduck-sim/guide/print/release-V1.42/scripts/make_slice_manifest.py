"""Slice manifest of V1.42: one Orange plate with the battery backpack V2 rev M3 frame and cap (the unprinted BatteryV2-M3
release, rows taken over unchanged from its manifest) and the A7Z roof saddle V4 body and roof plate (a7z-saddle/build_saddle.py,
Shawn 2026-11-21 "你试一试呢 ... 可以合并在同一个打印文件里面"). The saddle lid is unchanged from V1.35 and is not reprinted.
Profiles and the baseline stock come from the BatteryV2-M3 manifest (release-V1.41 profiles, Orange, X1C on the Textured PEI).

    ~/.venvs/microduck-cad/bin/python scripts/make_slice_manifest.py      (writes ../manifest-V1.42.json)
"""
import hashlib, json
from pathlib import Path
import numpy as np, trimesh

REL = Path(__file__).resolve().parents[1]
PRINT = REL.parent
SIM = PRINT.parents[1]
VER = "V1.42"
M3 = PRINT / "battery-v2-cad-20261120/slices/release-BatteryV2-M3/manifest-BatteryV2-M3.json"
SAD = PRINT / "a7z-saddle"
GAP, BED = 8.0, 256.0
FLIP_X = [[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]]
SADDLE = {
    "saddle_body": dict(T=np.eye(4).tolist(), pose="upright, flat floor on the bed",
                        why="the V4 flat floor underside (z 44.1) on the bed, so the taped face is a smooth bed face; walls, the four "
                            "board bosses, the rear port window, the +y bulge channel, exhaust slots and the side lid-screw holes print "
                            "vertical; the board-screw pockets and the two roof-screw pockets open on the bed; tree support only under "
                            "the port window top and the front wall slot"),
    "roof_plate": dict(T=FLIP_X, pose="upside down, flat top on the bed",
                       why="the flat top (z 43.6, the face the saddle is taped to) on the bed; the underside that follows the shell roof "
                           "is the top surface, no support; the two dia 2.5 screw holes print vertical with their mouth on the bed"),
}


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def ref(p): return {"path": str(Path(p).resolve()), "sha256": sha(p)}


def main():
    m3 = json.loads(M3.read_text())
    m = json.loads(M3.read_text())
    rows = [dict(r) for r in m3["parts"]]
    placed = {}
    for r in rows:
        mesh = trimesh.load(r["path"], force="mesh"); mesh.apply_transform(np.array(r["sourceToPrint"]))
        mesh.apply_translation([0, 0, -mesh.bounds[0, 2]]); placed[r["key"]] = mesh
        r["changeReason"] = r["changeReason"] + " Carried into V1.42 unchanged (BatteryV2-M3 was not printed)."
    build = json.loads((SAD / "build/build.json").read_text())
    for key, spec in SADDLE.items():
        w = PRINT / "world" / f"{key}.stl"
        assert sha(w) == sha(SAD / "build" / f"{key}-world.stl"), f"{w} is not the current build (run to_guide_world.py)"
        T = np.array(spec["T"], dtype=float)
        mesh = trimesh.load(w, force="mesh"); mesh.apply_transform(T); mesh.apply_translation([0, 0, -mesh.bounds[0, 2]])
        bottom = float(mesh.area_faces[np.max(np.abs(mesh.triangles[:, :, 2]), axis=1) <= .01].sum())
        ps = SAD / "build" / f"{key}-print.stl"; mesh.export(ps); placed[key] = mesh
        rows.append(dict(key=key, color="Orange", quantity=1, decision="addition", replacesStockIds=[],
                         path=str(w.resolve()), sha256=sha(w), sourceFrame="robot frame (mm, x forward, y left, z up; guide world at HOME)",
                         sourceToPrint=T.round(12).tolist(), poseName=spec["pose"],
                         flatContact={"minimumAreaMm2": int(0.9 * bottom), "reason": "90 % of the measured contact in this pose."},
                         poseOrigin=f"{spec['why']}; {bottom:.1f} mm2 bed contact, {mesh.extents[2]:.1f} mm tall",
                         poseCheck={"bedContactMm2": round(bottom, 2), "printSizeMm": [round(float(v), 1) for v in mesh.extents],
                                    "printStl": ref(ps)},
                         changeReason=("A7Z roof saddle V4 (Shawn 2026-11-21 '你试一试呢'): the V1.35 saddle, taped on its curved, "
                                       "tree-supported floor, keeps falling off; V4 screws a roof plate down with the two existing roof "
                                       "screws (M2 x 10) and tapes the saddle's flat floor to the plate's flat top. "
                                       f"Volume {build['parts'][key]['volume_cm3'] if 'volume_cm3' in build['parts'].get(key, {}) else round(float(mesh.volume) / 1000, 2)} cm3."),
                         supersedes="saddle_body of V1.35" if key == "saddle_body" else "nothing (new part)",
                         incrementalEvidence=ref(SAD / "build/build.json"),
                         evidenceAlso=[ref(SAD / "build_saddle.py"), ref(SAD / "DESIGN-CONTRACT.json"), ref(SAD / "features.json"),
                                       ref(SAD / "guide-world.json")],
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
             processOverrideReason="none: the release profiles as in V1.41 and BatteryV2-M3 (Orange, 0.2 mm layers, tree support auto)",
             retiredParts=[],
             prototypeScope=(f"{VER}: one Orange plate, battery backpack V2 rev M3 frame and cap (unchanged from the unprinted "
                             "BatteryV2-M3, which V1.42 replaces) plus the A7Z roof saddle V4 body and roof plate. The V1.35 saddle lid "
                             "is reused. Gated: the assembly guide is rebuilt from this geometry and the print gate runs on it."),
             knownFitBoundary=(m3.get("knownFitBoundary", "") + " Saddle V4: the 6530B heatsink envelope is a photo estimate "
                               "(build.json estimatedFromPhotos); the roof screws use the pilot drilled in the earlier build (bottom z 33.51, "
                               "M2 x 10 tip at z 33.6)."))
    for k in ("deferred", "supersedes"):
        m.pop(k, None)
    m["deliveryContract"] = dict(m["deliveryContract"], colors=["Orange"], filesPerColor=2, fileCount=2,
                                 baseline="printed releases through V1.41 (V1.35 saddle printed; BatteryV2-M3 not printed)",
                                 supersedes=["BatteryV2-M3"], status="INCREMENTAL_REPRINT")
    (REL / f"manifest-{VER}.json").write_text(json.dumps(m, indent=1, ensure_ascii=False))
    print(json.dumps({k: p["translation"][:2] for k, p in zip(keys, pl)}))
    print(json.dumps({r["key"]: r["poseCheck"]["printSizeMm"] + [r["poseCheck"]["bedContactMm2"]] for r in rows}))


if __name__ == "__main__":
    main()
