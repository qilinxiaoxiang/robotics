"""Slice manifest of V1.44: everything MicroDuck still has to print, on one Orange plate, for the H2S only.
V1.44 replaces the unprinted V1.43 after Shawn dropped the battery backpack M4 (2026-11-21: "改做 M3"):
- battery backpack V2 rev M3: frame (same STL as V1.42 and V1.43) and the M3 cap (Swann 39 rocker switch cutout; the
  battery-v2-cad-20261120 build of 2026-11-21 17:00, byte-identical to the V1.42 cap); rows from release-V1.42 (poses there);
- A7Z roof saddle V4 body and roof plate; rows unchanged from release-V1.42 (as in V1.43);
- the PRINT-FIT pilot coupon (cad-practice/coupons/pilot-coupon.stl, modelled in its print pose) for the H2S acceptance of
  the 2026-11-21 bench note.
The battery pilots are sized for the H2S (build.json printer_fits "H2S"; PRINT-FIT 2026-11-21: X1C/Elegoo M2 pilots 1.65,
H2S 1.95), so only the H2S file is delivered; the pipeline still slices X1C and Elegoo internally for its checks.
Rows whose evidence files were rebuilt since V1.42 are re-bound to the current bytes (the part STLs must be unchanged).
Two rows on the plate: the four parts, then the coupon, centred on the bed.

    ~/.venvs/microduck-cad/bin/python scripts/make_slice_manifest.py      (writes ../manifest-V1.44.json)
"""
import hashlib, json
from pathlib import Path
import numpy as np, trimesh

REL = Path(__file__).resolve().parents[1]
PRINT = REL.parent
ROBOTICS = PRINT.parents[2]
VER = "V1.44"
V142 = PRINT / "release-V1.42/manifest-V1.42.json"
V143 = PRINT / "release-V1.43/manifest-V1.43.json"
COUPON = ROBOTICS / "cad-practice/coupons/pilot-coupon.stl"
GAP, BED, MAXW = 8.0, 256.0, 220.0
ROWS = (("battery_v2_frame", "battery_v2_cap", "saddle_body", "roof_plate"), ("pilot_coupon",))


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def rebind(r):
    """Same part bytes; evidence files re-bound to their current content (build.json etc. rewritten by the 17:00 build)."""
    r = json.loads(json.dumps(r))
    for ev in [r["incrementalEvidence"]] + r.get("evidenceAlso", []) + [r["poseCheck"]["printStl"]]:
        ev["sha256"] = sha(ev["path"])
    return r


def coupon_row():
    m = trimesh.load(COUPON, force="mesh", process=False)
    t = m.triangles; at = np.max(np.abs(t[:, :, 2] - m.bounds[0, 2]), axis=1) <= .01
    contact = float(m.area_faces[at].sum())
    ev = ROBOTICS / "cad-practice/coupons/build_pilot_coupon.py"
    return dict(key="pilot_coupon", color="Orange", quantity=1, decision="addition", replacesStockIds=[],
                path=str(COUPON), sha256=sha(COUPON), sourceFrame="print frame (mm, modelled on the bed, top face up)",
                sourceToPrint=np.eye(4).tolist(),
                flatContact=dict(minimumAreaMm2=int(0.9 * contact), reason="90 % of the measured contact in this pose."),
                poseOrigin=(f"as modelled: the 63 x 7 mm bottom on the bed; vertical pilots 1.5 to 2.2 print vertical, horizontal "
                            f"teardrop pilots 1.7 to 2.3 with the tip up; {contact:.1f} mm2 bed contact, 6.0 mm tall"),
                poseCheck=dict(bedContactMm2=round(contact, 2), printSizeMm=[round(float(v), 1) for v in m.extents],
                               printStl=dict(path=str(COUPON), sha256=sha(COUPON))),
                changeReason=("PRINT-FIT acceptance coupon (cad-practice/PRINT-FIT.md, Acceptance; bench note 2026-11-21: X1C/Elegoo "
                              "M2 pilots 1.65, H2S 1.95, all offsets provisional): printed on the H2S beside the parts, the smallest "
                              "pilot an M2 x 8 machine screw and an M2 x 8 thread-forming screw enter by hand driver gives the H2S "
                              f"offset. Volume {m.volume / 1000:.2f} cm3."),
                supersedes="nothing (test coupon)",
                incrementalEvidence=dict(path=str(ev), sha256=sha(ev)),
                evidenceAlso=[dict(path=str(ROBOTICS / "cad-practice/PRINT-FIT.md"), sha256=sha(ROBOTICS / "cad-practice/PRINT-FIT.md"))],
                supportBlockers=[],
                # the 1.0 to 1.1 mm end wall beyond the 2.3 mm teardrop pilot (end margin 2.1 minus radius 1.15), measured by
                # the pipeline wall check: x 61.94..63.0, z 1.97..3.49 in the print frame
                thinWallAllowances=[dict(bbox=[[61.5, 0.3, 1.5], [63.0, 6.9, 4.0]], minMm=0.95,
                                         reason=("pilot coupon end wall beyond the largest (2.3 mm) teardrop test pilot, as built by "
                                                 "cad-practice/coupons/build_pilot_coupon.py: the coupon is a fit gauge that carries "
                                                 "only a hand-driven M2 test screw, not a robot part; a split wall there still "
                                                 "reads the largest hole size"))])


def main():
    m42 = json.loads(V142.read_text())
    src = {r["key"]: rebind(r) for r in m42["parts"] if r["key"] in ROWS[0]}
    src["pilot_coupon"] = coupon_row()
    rows, placed = [], {}
    for key in [k for row in ROWS for k in row]:
        r = src[key]
        assert sha(r["path"]) == r["sha256"], f"{key}: {r['path']} changed since V1.42"
        mesh = trimesh.load(r["path"], force="mesh"); mesh.apply_transform(np.array(r["sourceToPrint"]))
        mesh.apply_translation([0, 0, -mesh.bounds[0, 2]]); placed[key] = mesh
        assert [round(float(v), 1) for v in mesh.extents] == r["poseCheck"]["printSizeMm"], (key, mesh.extents)
        if key != "pilot_coupon":
            r["changeReason"] = (r["changeReason"].split(" Carried into ")[0]
                                 + f" Carried into {VER} unchanged from V1.42 (V1.42 and V1.43 were not printed), pose as there.")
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
    m43 = json.loads(V143.read_text())
    m4_cap = next(r for r in m43["parts"] if r["key"] == "battery_v2_cap")
    m = dict(m42)
    m.update(version=VER, parts=rows, placements={"Orange": pl}, processOverrides={},
             processOverrideReason=("none in the pipeline slices (release profiles as in V1.41 to V1.43, Orange, 0.2 mm layers, tree "
                                    "support auto); the delivered H2S file is retargeted by make_h2s.py to Bambu PLA Silk+ @BBL H2S "
                                    "with 100 % sparse infill (Silk+ is weaker across layers; solid bosses carry the M2 screws)"),
             retiredParts=[
                 {"part": "battery_v2_cap rev M4, battery_v2_btn_retainer, battery_v2_btn_retainer43, battery_v2_btn_plunger43 "
                          "(V1.43, BatteryV2-M4/-M4F; M4 cap sha256 " + m4_cap["sha256"][:12] + ")",
                  "printed": "never printed", "reason": "Shawn 2026-11-21 dropped the M4 button cap: \"改做 M3\""},
                 {"part": "battery_backpack_frame (V1.40), battery_backpack_cap and battery_hatch (V1.41)", "printed": "2026-11-01 (Orange)",
                  "reason": "the battery backpack on the robot is replaced by the battery backpack V2 rev M3 (frame, cap with the Swann 39 switch) for the 2S 3000 mAh pack"},
                 {"part": "saddle_body (V1.35)", "printed": "V1.35 (Orange)",
                  "reason": "replaced by the A7Z roof saddle V4 body on the screwed roof plate; the V1.35 saddle lid stays"}],
             prototypeScope=(f"{VER}: one Orange plate, H2S only, Bambu PLA Silk+, 100 % infill: battery backpack V2 rev M3 frame and "
                             "cap (Swann 39 switch), the A7Z roof saddle V4 body and roof plate, and the PRINT-FIT pilot coupon. "
                             "Replaces the unprinted V1.43 (M4). Gated: the assembly guide is built from this geometry and the print "
                             "gate runs on it."),
             knownFitBoundary=(m42.get("knownFitBoundary", "") + " Backpack M2 pilots are sized for the H2S (1.95 vertical); "
                               "X1C and Elegoo files of this plate are not delivered (PRINT-FIT 2026-11-21: 1.65 there)."))
    m["deliveryContract"] = dict(m42["deliveryContract"], colors=["Orange"], filesPerColor=2, fileCount=2,
                                 downloadsDelivery="H2S only (Bambu PLA Silk+ @BBL H2S, 100 % sparse infill); X1C and Elegoo sliced for the pipeline checks only",
                                 baseline="printed releases through V1.41 (V1.35 saddle printed; V1.42, V1.43, BatteryV2-M3, -M4, -M4F not printed)",
                                 supersedes=["V1.43", "V1.42", "BatteryV2-M3", "BatteryV2-M4", "BatteryV2-M4F"], status="INCREMENTAL_REPRINT")
    (REL / f"manifest-{VER}.json").write_text(json.dumps(m, indent=1, ensure_ascii=False))
    print(json.dumps({p["key"]: p["translation"][:2] for p in pl}))
    print(json.dumps({r["key"]: r["poseCheck"]["printSizeMm"] + [r["poseCheck"]["bedContactMm2"]] for r in rows}))


if __name__ == "__main__":
    main()
