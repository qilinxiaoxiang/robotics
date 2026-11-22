"""Slice manifest of V1.47: the battery backpack V2 rev M5 frame and cap with the X1C/Elegoo hole sizes and the PRINT-FIT
pilot coupon, one Orange plate, for the X1C (Textured PEI and Cool Plate) and the Elegoo Centauri Carbon.
Shawn 2026-11-21: "为什么只能用H2S打？如果到时候这台机器没有空出来..." and "你把三种打印机的打印切片都做出来好了。然后X one C的
那个光盘和粗糙盘都做一个，一共四种". V1.46 holds the H2S file (H2S holes: M2 pilot 1.95, clearance 2.5); the X1C and the
Elegoo print holes 0.3 mm smaller than the H2S (PRINT-FIT 2026-11-21: X1C/Elegoo -0.20, H2S +0.10), so V1.47 builds the
same parts with the X1C fits (battery-v2-cad-20261120/build-X1C, MICRODUCK_BV2_PRINTER=X1C: pilot 1.65, clearance 2.2;
geometry otherwise identical, checked by scripts/fit_check_x1c.py). The H2S file of V1.46 is copied into the V1.47
Downloads folder (scripts/add_h2s_and_coolplate.py), so one folder holds all four files. 100 % infill on both machines,
as on the H2S file (solid screw bosses).

    ~/.venvs/microduck-cad/bin/python scripts/make_slice_manifest.py      (writes ../manifest-V1.47.json)
"""
import hashlib, json
from pathlib import Path
import numpy as np, trimesh

REL = Path(__file__).resolve().parents[1]
PRINT = REL.parent
VER = "V1.47"
V146 = PRINT / "release-V1.46/manifest-V1.46.json"
BX = PRINT / "battery-v2-cad-20261120/build-X1C"
GAP, BED, MAXW = 8.0, 256.0, 220.0
ROWS = (("battery_v2_frame", "battery_v2_cap", "pilot_coupon"),)
FULL = {"sparse_infill_density": "100%", "sparse_infill_pattern": "zig-zag"}


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def ref(p): return {"path": str(Path(p).resolve()), "sha256": sha(p)}


def bottom_mm2(mesh):
    return float(mesh.area_faces[np.max(np.abs(mesh.triangles[:, :, 2] - mesh.bounds[0, 2]), axis=1) <= .01].sum())


def x1c_row(r46, build):
    r = json.loads(json.dumps(r46)); key = r["key"]; part = build["parts"][key]
    assert build["rev"] == "M5" and build["printer_fits"] == "X1C", (build["rev"], build["printer_fits"])
    w, ps = BX / f"{key}-world.stl", BX / f"{key}-print.stl"
    T = np.array(part["source_to_print"], dtype=float)
    assert np.allclose(T, np.array(r46["sourceToPrint"]), atol=1e-9), key           # same print pose as the H2S part
    mesh = trimesh.load(w, force="mesh"); mesh.apply_transform(T); mesh.apply_translation([0, 0, -mesh.bounds[0, 2]])
    pm = trimesh.load(ps, force="mesh")
    assert np.allclose(mesh.bounds, pm.bounds, atol=0.02), (key, mesh.bounds, pm.bounds)
    contact = bottom_mm2(mesh)
    r.update(path=str(w), sha256=sha(w),
             flatContact={"minimumAreaMm2": int(0.9 * contact), "reason": "90 % of the measured contact in this pose."},
             poseOrigin=r["poseOrigin"].rsplit(";", 1)[0] + f"; {contact:.1f} mm2 bed contact, {mesh.extents[2]:.1f} mm tall",
             poseCheck={"bedContactMm2": round(contact, 2), "printSizeMm": [round(float(v), 1) for v in mesh.extents],
                        "printStl": ref(ps)},
             changeReason=(f"Battery backpack V2 rev M5 as in V1.46, built with the X1C/Elegoo fits (M2 pilot {build['params']['PILOT_D']}, "
                           f"clearance {build['params']['CLEAR_D']}; V1.46 H2S: 1.95 / 2.5) for the X1C and Elegoo files. "
                           f"{key.replace('_', ' ')} {part['volume_cm3']} cm3."),
             incrementalEvidence=ref(BX / "build.json"),
             evidenceAlso=[ref(REL / "run-fit/fit_check_X1C.json")])
    return r


def main():
    m46 = json.loads(V146.read_text())
    old = {r["key"]: r for r in m46["parts"]}
    build = json.loads((BX / "build.json").read_text())
    src = {"battery_v2_frame": x1c_row(old["battery_v2_frame"], build), "battery_v2_cap": x1c_row(old["battery_v2_cap"], build)}
    c = json.loads(json.dumps(old["pilot_coupon"])); assert sha(c["path"]) == c["sha256"]
    for ev in [c["incrementalEvidence"]] + c.get("evidenceAlso", []) + [c["poseCheck"]["printStl"]]: ev["sha256"] = sha(ev["path"])
    src["pilot_coupon"] = c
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
    m = dict(m46)
    m.update(version=VER, parts=rows, placements={"Orange": pl},
             processOverrides={"Orange_Bambu": dict(FULL), "Orange_Elegoo": dict(FULL)},
             processOverrideReason="100 % sparse infill (zig-zag) as on the H2S file: solid M2 screw bosses.",
             prototypeScope=(f"{VER}: one Orange plate for the X1C (Textured PEI and Cool Plate) and the Elegoo Centauri Carbon, "
                             "100 % infill: battery backpack V2 rev M5 frame and cap with the X1C/Elegoo hole sizes and the PRINT-FIT "
                             "pilot coupon. Same parts as V1.46 (H2S holes); the V1.46 H2S file rides in the V1.47 Downloads folder."))
    m["deliveryContract"] = dict(m46["deliveryContract"], supersedes=m46["deliveryContract"]["supersedes"],
                                 companion="V1.46 (H2S file of the same parts, H2S holes)")
    (REL / f"manifest-{VER}.json").write_text(json.dumps(m, indent=1, ensure_ascii=False))
    print(json.dumps({p["key"]: p["translation"][:2] for p in pl}))
    print(json.dumps({r["key"]: r["poseCheck"]["printSizeMm"] + [r["poseCheck"]["bedContactMm2"]] for r in rows}))


if __name__ == "__main__":
    main()
