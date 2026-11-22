"""PRINT-FIT check of the X1C/Elegoo backpack geometry (battery-v2-cad-20261120/build-X1C, MICRODUCK_BV2_PRINTER=X1C).
The fit list is the one checks.py declares for the H2S build (frame fixing clearances, cap clearances, frame pilots), taken
from build_v2.py imported with the X1C fits; cad-practice/fit_check.py gates it for the X1C (the Elegoo carries the same
-0.20 offset, PRINT-FIT 2026-11-21). Also asserts that build-X1C differs from build/ only in hole sizes (same bounds,
volume within 60 mm3). Writes ../run-fit/FITS-X1C.json and fit_check_X1C.json.

    ~/.venvs/microduck-cad/bin/python scripts/fit_check_x1c.py
"""
import json, os, subprocess, sys
from pathlib import Path
import numpy as np, trimesh

REL = Path(__file__).resolve().parents[1]
BAT = REL.parent / "battery-v2-cad-20261120"
ROB = REL.parents[3]
os.environ["MICRODUCK_BV2_PRINTER"] = "X1C"
sys.path.insert(0, str(BAT)); import build_v2 as B  # noqa: E402
assert B.PRINTER == "X1C" and B.OUT == BAT / "build-X1C"
built = json.loads((B.OUT / "build.json").read_text())
assert built["printer_fits"] == "X1C" and built["params"]["PILOT_D"] == B.PILOT_D and built["params"]["CLEAR_D"] == B.CLEAR_D, built["params"]

for name in ("battery_v2_frame", "battery_v2_cap"):
    a = trimesh.load(BAT / "build" / f"{name}-world.stl", force="mesh"); b = trimesh.load(B.OUT / f"{name}-world.stl", force="mesh")
    assert np.allclose(a.bounds, b.bounds, atol=0.01) and abs(a.volume - b.volume) < 60, (name, a.volume, b.volume)

rot = {k: B.print_rot(B.POSES[k]) for k in ("battery_v2_frame", "battery_v2_cap")}
fits = [dict(id=f"fix-clear y{y:+.1f} z{z:+.1f}", type="clear", part="battery_v2_frame", screw="M2", d=B.CLEAR_D,
             axis=[1, 0, 0], teardrop=None, at_bed=True, chamfer=B.MOUTH) for y, z in B.SCREWS]
for s in B.CAP_SCREWS:
    length = s["boss"] if s["pilot"] == "through" else s["pilot"]
    fits.append(dict(id=f"{s['id']}-clear", type="clear", part="battery_v2_cap", screw="M2", d=B.CLEAR_D, axis=[1, 0, 0],
                     teardrop=None, at_bed=True, chamfer=B.MOUTH))
    fits.append(dict(id=f"{s['id']}-pilot", type="pilot", part="battery_v2_frame", screw="M2", kind="any", d=B.PILOT_D,
                     axis=[1, 0, 0], teardrop=None, at_bed=False, chamfer=B.MOUTH,
                     engagement=round(min(s["L"] - B.BACK, length), 2), depth=s["pilot"], clamped=B.BACK))
out = REL / "run-fit"; out.mkdir(exist_ok=True)
spec = out / "FITS-X1C.json"; spec.write_text(json.dumps(dict(printer="X1C", poses=rot, fits=fits), indent=1))
r = subprocess.run([sys.executable, str(ROB / "cad-practice/fit_check.py"), str(spec), "--json", str(out / "fit_check_X1C.json")],
                   capture_output=True, text=True)
print(r.stdout.strip()[-600:]); sys.exit(r.returncode)
