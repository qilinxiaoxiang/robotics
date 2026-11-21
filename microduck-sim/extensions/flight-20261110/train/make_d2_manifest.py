"""Generate the FlightPack-D2 nominal manifest and compare its pack with the old flightpack-nominal.json.

  ../../microduck_rl/.venv/bin/python train/make_d2_manifest.py
    -> sim/out/d2-20261121/ (all generator outputs), train/manifests/flightpack-d2-nominal.json (new; refuses to overwrite)
Pack parts = parts whose id is not in flightpack-none.json. The two backpack-shift parts (net 0 g) are reported both
included and excluded: they move the battery backpack, which is part of the duck, so the "pack only" figures exclude them.
"""
import json
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

FL = Path(__file__).resolve().parents[1]
OUTD = FL / "sim/out/d2-20261121"
NEW = FL / "train/manifests/flightpack-d2-nominal.json"
OLD = FL / "train/manifests/flightpack-nominal.json"
NONE = FL / "train/manifests/flightpack-none.json"


def pack_stats(path, base_ids, with_shift):
    parts = [p for p in json.loads(path.read_text())["parts"] if p["id"] not in base_ids]
    if not with_shift:
        parts = [p for p in parts if not p["id"].startswith("backpack-shift")]
    m = sum(p["mass_kg"] for p in parts)
    com = sum(np.array(p["position_m"]) * p["mass_kg"] for p in parts) / m
    return m * 1000, com * 1000, parts


def main():
    if NEW.exists():
        sys.exit(f"{NEW} exists; not overwriting")
    subprocess.run([sys.executable, str(FL / "sim/manifest.py"), "--out-dir", str(OUTD)], check=True)
    shutil.copyfile(OUTD / "manifest_pack_nominal.json", NEW)
    base_ids = {p["id"] for p in json.loads(NONE.read_text())["parts"]}
    for ws in (False, True):
        tag = "with backpack-shift parts" if ws else "pack only (backpack-shift excluded)"
        mo, co, po = pack_stats(OLD, base_ids, ws)
        mn, cn, pn = pack_stats(NEW, base_ids, ws)
        print(f"{tag}: old {mo:.1f} g COM {co.round(1).tolist()} mm | new {mn:.1f} g COM {cn.round(1).tolist()} mm | "
              f"diff {mn - mo:+.1f} g, COM {(cn - co).round(1).tolist()} mm")
    _, _, po = pack_stats(OLD, base_ids, True)
    _, _, pn = pack_stats(NEW, base_ids, True)
    o = {p["id"]: p["mass_kg"] * 1000 for p in po}
    n = {p["id"]: p["mass_kg"] * 1000 for p in pn}
    print("per-part differences (g):")
    for k in sorted(set(o) | set(n)):
        if abs(o.get(k, 0) - n.get(k, 0)) > 0.05:
            print(f"  {k}: old {o.get(k, 0):.2f} new {n.get(k, 0):.2f}")
    outer = [p["id"] for p in pn if "outer" in p["id"].lower() or "outer" in str(p.get("label", "")).lower()]
    print("outer-half parts in new manifest:", outer or "none")
    print("inner halves:", {k: round(v, 2) for k, v in n.items() if "nacelle_inner" in k})


if __name__ == "__main__":
    main()
