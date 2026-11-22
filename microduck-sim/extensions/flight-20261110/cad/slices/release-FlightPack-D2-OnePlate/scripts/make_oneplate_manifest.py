"""Write manifest-FlightPack-D2-OnePlate.json: the six FlightPack-D2 parts on one plate (Shawn 2026-11-21: "现在是不是可以放在一盘上打了？
... 能放一盘打就放一盘打吧，现在好像没有太多Filament能用"). D2 dropped the two outer clamp halves, so the four-half Black plate that did
not fit beside the wing is now two halves, and all six parts nest in the 220 x 220 mm window the pipeline allows (18..238 on the
256 mm beds). Geometry, poses and gate are D2's (same STLs, same STATUS.json); only yaw and plate position change.

Layout: scripts/pack-layout.json, a polygon nest of the true bed footprints (gaps: 6 mm, 10 mm next to a nacelle, 14 mm between the
nacelle halves as on the D2 Black plate after Bambu's path-conflict warning at 6 mm). The whole layout is turned 180 degrees so that
only nacelle_inner_R (180) and tray_R (90) change yaw; yaw is folded into sourceToPrint (a rotation about the print z axis, so tip
angle, bed contact and height are unchanged).

Process: one process for the plate, 100 % zig-zag at 0.2 mm (the D2 Orange setting), every part solid.
    /tmp/microduck-cad-venv/bin/python scripts/make_oneplate_manifest.py
"""
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np

REL = Path(__file__).resolve().parents[1]
SLICES = REL.parent
CAD = SLICES.parent
sys.path.insert(0, str(CAD))
import make_slice_manifest as M  # noqa: E402  (pose() = the D2 print pose, mesh dropped to z 0)

VER = "FlightPack-D2-OnePlate"
SRC = SLICES / "release-FlightPack-D2" / "manifest-FlightPack-D2.json"
BED_C = 128.0


# All parts at 100 % (Shawn 2026-11-21, after the per-object estimate of about 18 g saved on about 193 g: "那不用了，就按全实心整吧").
# The nacelle halves print solid instead of D2's 6 walls + 40 % gyroid, which is at least as strong.


def rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    T = np.eye(4); T[:2, :2] = [[c, -s], [s, c]]; return T


def main():
    m = json.loads(SRC.read_text())
    layout = json.loads((REL / "scripts" / "pack-layout.json").read_text())   # [key, yaw, x, y]: rotated footprint min corner
    rows = {r["key"]: r for r in m["parts"]}
    assert sorted(rows) == sorted(k for k, *_ in layout)
    # 1. packed footprint per part (yaw a, min corner at x, y), as in pack.py
    placed = {}
    for key, a, x, y in layout:
        T0, mesh, _ = M.pose(key)
        assert np.allclose(T0, np.array(rows[key]["sourceToPrint"]), atol=1e-9), key
        v = (rz(a)[:3, :3] @ mesh.vertices.T).T
        placed[key] = (a, v[:, :2] - v[:, :2].min(0) + [x, y], T0)
    lo = np.min([p[1].min(0) for p in placed.values()], 0); hi = np.max([p[1].max(0) for p in placed.values()], 0)
    mid = (lo + hi) / 2
    placements, parts = [], []
    for key, a, x, y in layout:
        a0, xy, T0 = placed[key]
        yaw = (a0 + 180) % 360                              # whole layout turned 180 degrees about its centre
        target = -(xy - mid) + BED_C                        # final footprint on the bed
        T = rz(yaw) @ T0 if yaw else T0.copy()
        _, mesh, _ = M.pose(key)
        v = (T[:3, :3] @ (mesh.vertices - [0, 0, 0]).T).T if yaw else mesh.vertices
        # pose() vertices are T0 applied plus a z drop; rotating them about z equals applying rz(yaw) @ T0 plus the same drop
        t = target.min(0) - v[:, :2].min(0)
        assert np.allclose(target.max(0) - target.min(0), v[:, :2].max(0) - v[:, :2].min(0), atol=1e-6), key
        placements.append(dict(key=key, copy=1, translation=[round(float(t[0]), 4), round(float(t[1]), 4), 0.0]))
        r = copy.deepcopy(rows[key]); r["color"] = "Orange"; r["sourceToPrint"] = T.round(12).tolist()
        if yaw:
            r["poseOrigin"] += f"; turned {yaw} degrees about the print z axis to nest on the one plate"
        parts.append(r)
        b = target.min(0), target.max(0)
        assert b[0].min() >= 18 and b[1].max() <= 238, (key, b)
    solid = {"sparse_infill_density": "100%", "sparse_infill_pattern": "zig-zag", "layer_height": "0.2"}
    m.update(version=VER, parts=parts, placements={"Orange": placements},
             processOverrides={"Orange_Bambu": dict(solid), "Orange_Elegoo": dict(solid)},
             processOverrideReason="100 % sparse infill (zig-zag), 0.2 mm layers, every part. The wing plate's root band needs it "
                                   "(lift-by-nacelle SF 1.73 to 1.79 assumes a solid section); the other parts would not, but the saving "
                                   "was about 18 g and Shawn chose solid (2026-11-21). 0.2 mm is the PRINT-FIT.md basis.",
             prototypeScope=f"{VER}: the six FlightPack-D2 parts (wing plate, battery trays L/R, FC bracket, nacelle halves L/R) on one plate in "
                            "any one PLA colour (the profile is the Orange one; colour does not change the print). Geometry and print gate: "
                            "FlightPack-D2 STATUS.json (copied here).")
    m["deliveryContract"] = dict(m["deliveryContract"], colors=["Orange"], filesPerColor=2, fileCount=2,
                                 supersedes=["FlightPack-D2"])
    (REL / f"manifest-{VER}.json").write_text(json.dumps(m, indent=1, ensure_ascii=False))
    print(json.dumps([(p["key"], p["translation"][:2]) for p in placements]))
    print("layout bbox mm", (hi - lo).round(1).tolist())


if __name__ == "__main__":
    main()
