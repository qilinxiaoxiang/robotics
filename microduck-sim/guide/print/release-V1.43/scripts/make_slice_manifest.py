"""Slice manifest of V1.43: everything MicroDuck still has to print, on one Orange plate (Shawn 2026-11-21: "为什么不和之前的打印合成一盘").
V1.43 replaces the unprinted V1.42 and BatteryV2-M4 / -M4F releases:
- battery backpack V2 rev M4: frame (the M3 frame, same STL), M4 cap, 5 mm button retainer, and the 4.3 mm retainer and plunger
  spares; rows taken over unchanged from release-BatteryV2-M4F (poses build_v2.POSES);
- A7Z roof saddle V4 body and roof plate; rows taken over unchanged from release-V1.42 (poses there).
The M3 cap of V1.42 (rocker-switch opening) is retired before printing. Profiles and the baseline stock come from the V1.42
manifest (release-V1.41 profiles, Orange). Two rows: the four large parts, then the three small button prints, centred on the bed.

    ~/.venvs/microduck-cad/bin/python scripts/make_slice_manifest.py      (writes ../manifest-V1.43.json)
"""
import hashlib, json
from pathlib import Path
import numpy as np, trimesh

REL = Path(__file__).resolve().parents[1]
PRINT = REL.parent
VER = "V1.43"
V142 = PRINT / "release-V1.42/manifest-V1.42.json"
M4F = PRINT / "battery-v2-cad-20261120/slices/release-BatteryV2-M4F/manifest-BatteryV2-M4F.json"
GAP, BED, MAXW = 8.0, 256.0, 220.0
ROWS = (("battery_v2_frame", "battery_v2_cap", "saddle_body", "roof_plate"),
        ("battery_v2_btn_retainer", "battery_v2_btn_retainer43", "battery_v2_btn_plunger43"))


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    m42, m4f = json.loads(V142.read_text()), json.loads(M4F.read_text())
    src = {r["key"]: (r, "BatteryV2-M4F") for r in m4f["parts"]}
    src.update({r["key"]: (r, "V1.42") for r in m42["parts"] if r["key"] in ("saddle_body", "roof_plate")})
    rows, placed = [], {}
    for key in [k for row in ROWS for k in row]:
        r, origin = src[key]; r = dict(r)
        assert sha(r["path"]) == r["sha256"], f"{key}: {r['path']} changed since {origin}"
        mesh = trimesh.load(r["path"], force="mesh"); mesh.apply_transform(np.array(r["sourceToPrint"]))
        mesh.apply_translation([0, 0, -mesh.bounds[0, 2]]); placed[key] = mesh
        assert [round(float(v), 1) for v in mesh.extents] == r["poseCheck"]["printSizeMm"], (key, mesh.extents)
        r["changeReason"] = r["changeReason"] + f" Carried into {VER} unchanged from {origin} (not printed), pose as there."
        rows.append(r)
    # rows of the plate: each row centred in x, the row band heights stacked and the whole block centred in y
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
    m = dict(m42)
    m.update(version=VER, parts=rows, placements={"Orange": pl}, processOverrides={},
             processOverrideReason="none: the release profiles as in V1.41, V1.42 and BatteryV2-M4 (Orange, 0.2 mm layers, tree support auto)",
             retiredParts=[
                 {"part": "battery_v2_cap rev M3 (V1.42, BatteryV2-M3; sha256 " + next(r["sha256"] for r in m42["parts"] if r["key"] == "battery_v2_cap")[:12] + ")",
                  "printed": "never printed", "reason": "the rocker-switch cap is replaced by the M4 cap (6 x 6 button, Pololu 2813 + XIAO cutoff) before it was printed"},
                 {"part": "battery_backpack_frame (V1.40), battery_backpack_cap and battery_hatch (V1.41)", "printed": "2026-11-01 (Orange)",
                  "reason": "the battery backpack on the robot is replaced by the battery backpack V2 rev M4 (frame, cap, button retainer) for the 2S 3000 mAh pack"},
                 {"part": "saddle_body (V1.35)", "printed": "V1.35 (Orange)",
                  "reason": "replaced by the A7Z roof saddle V4 body on the screwed roof plate; the V1.35 saddle lid stays"}],
             prototypeScope=(f"{VER}: one Orange plate with everything still unprinted: battery backpack V2 rev M4 frame, cap, 5 mm "
                             "button retainer and the 4.3 mm retainer and plunger spares (BatteryV2-M4F), and the A7Z roof saddle V4 "
                             "body and roof plate (V1.42). Replaces the unprinted V1.42, BatteryV2-M4 and BatteryV2-M4F. Gated: the "
                             "assembly guide is built from this geometry and the print gate runs on it."),
             knownFitBoundary=(m4f.get("knownFitBoundary", "") + " Saddle V4: the 6530B heatsink envelope is a photo estimate "
                               "(build.json estimatedFromPhotos); the roof screws use the pilot drilled in the earlier build (bottom z 33.51, "
                               "M2 x 10 tip at z 33.6)."))
    m["deliveryContract"] = dict(m42["deliveryContract"], colors=["Orange"], filesPerColor=2, fileCount=2,
                                 baseline="printed releases through V1.41 (V1.35 saddle printed; V1.42, BatteryV2-M3, -M4, -M4F not printed)",
                                 supersedes=["V1.42", "BatteryV2-M3", "BatteryV2-M4", "BatteryV2-M4F"], status="INCREMENTAL_REPRINT")
    (REL / f"manifest-{VER}.json").write_text(json.dumps(m, indent=1, ensure_ascii=False))
    print(json.dumps({p["key"]: p["translation"][:2] for p in pl}))
    print(json.dumps({r["key"]: r["poseCheck"]["printSizeMm"] + [r["poseCheck"]["bedContactMm2"]] for r in rows}))


if __name__ == "__main__":
    main()
