"""Slice manifest of V1.46: the battery backpack V2 rev M5 frame and cap and the PRINT-FIT pilot coupon on one Orange plate,
for the H2S only. Shawn 2026-11-21 dropped the A7Z saddle V5 before printing ("那个saddle要不还是别装了吧？别打印了，现在这个
版本也凑合能用 ... 要不还是先把电池包打印出来吧"): taped on, it would carry no more load than the V1.35 saddle on the robot; a
saddle that is worth printing is fixed to the torso shells (printed with them or screwed to them). So V1.46 is V1.45 without the
saddle body and the roof plate; the three rows are taken from V1.45 unchanged (same part bytes, evidence re-bound) and placed
in one row centred on the bed. The V1.35 saddle body stays on the robot and is not retired.

    ~/.venvs/microduck-cad/bin/python scripts/make_slice_manifest.py      (writes ../manifest-V1.46.json)
"""
import hashlib, json
from pathlib import Path
import numpy as np, trimesh

REL = Path(__file__).resolve().parents[1]
PRINT = REL.parent
VER = "V1.46"
V145 = PRINT / "release-V1.45/manifest-V1.45.json"
GAP, BED, MAXW = 8.0, 256.0, 220.0
ROWS = (("battery_v2_frame", "battery_v2_cap", "pilot_coupon"),)


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def rebind(r):
    r = json.loads(json.dumps(r))
    assert sha(r["path"]) == r["sha256"], f"{r['key']}: {r['path']} changed since V1.45"
    for ev in [r["incrementalEvidence"]] + r.get("evidenceAlso", []) + [r["poseCheck"]["printStl"]]:
        ev["sha256"] = sha(ev["path"])
    return r


def main():
    m45 = json.loads(V145.read_text())
    old = {r["key"]: r for r in m45["parts"]}
    rows, placed = [], {}
    for key in [k for row in ROWS for k in row]:
        r = rebind(old[key])
        if key != "pilot_coupon":
            r["changeReason"] = r["changeReason"].replace("Replaces the unprinted M3 of V1.44.",
                                                          "Replaces the unprinted M3 of V1.44; carried from V1.45 (not printed) unchanged.")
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
    retired = [e for e in m45["retiredParts"] if not e["part"].startswith("saddle_body (V1.35)")]
    m = dict(m45)
    m.update(version=VER, parts=rows, placements={"Orange": pl},
             retiredParts=[{"part": (f"saddle_body V5 (V1.45, sha256 {old['saddle_body']['sha256'][:12]}) and roof_plate (V1.42 to "
                                     f"V1.45, sha256 {old['roof_plate']['sha256'][:12]})"),
                            "printed": "never printed",
                            "reason": ("Shawn 2026-11-21: '那个saddle要不还是别装了吧？别打印了，现在这个版本也凑合能用'; a taped "
                                       "saddle carries no more load than the V1.35 one on the robot")}] + retired,
             prototypeScope=(f"{VER}: one Orange plate, H2S only, Bambu PLA Silk+, 100 % infill: battery backpack V2 rev M5 frame and "
                             "cap (Swann 39 switch, re-soldered joints) and the PRINT-FIT pilot coupon. Replaces the unprinted V1.45 "
                             "without its saddle V5 body and roof plate (dropped); the V1.35 saddle stays on the robot."))
    m["deliveryContract"] = dict(m45["deliveryContract"],
                                 baseline="printed releases through V1.41 (V1.35 saddle printed; V1.42 to V1.45, BatteryV2-M3, -M4, -M4F not printed)",
                                 supersedes=["V1.45"] + m45["deliveryContract"]["supersedes"])
    (REL / f"manifest-{VER}.json").write_text(json.dumps(m, indent=1, ensure_ascii=False))
    print(json.dumps({p["key"]: p["translation"][:2] for p in pl}))
    print(json.dumps({r["key"]: r["poseCheck"]["printSizeMm"] + [r["poseCheck"]["bedContactMm2"]] for r in rows}))


if __name__ == "__main__":
    main()
