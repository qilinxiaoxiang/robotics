"""Write microduck_rl/cmu/model/variants/battery-20261104-w-20261124.json: the 2026-11-04 robot (650 mAh backpack) with
the corrections the weighed 918 g body got (mass-audit-20261123/build_variant.py), applied in the same order by the
same rules. No number here is chosen from a simulation result.

Step 1, sourced corrections, as build_variant.py (all parts carried by both configurations):
  a. rest of the NP-F970 in Pollen's trunk (-33.198 g, audit upper bound)
  b. rest of Pollen's head electronics in jaw_soft (44.66 g CAD residual minus the 25 g already removed)
  c. thigh rigidity plates: Pollen's 6.43 g implied plate -> our 0.87 g PLA plate (slicer), per upper leg
  d. slicer grams for jaw_frame (V1.9), head_bottom (V1.36), jaw ring (V1.37)
  d'. 650 mAh backpack prints with slicer grams of the same release the variant names: frame V1.40 16.500 g,
     cap V1.41 10.870 g, hatch V1.41 1.837 g (mass-audit-20261123/slicer_objects.json, model grams, support excluded)
Step 2, the factor measured on the weighed robot (0.746375, build_result.json), carried over, not re-measured:
  - every part in the w918 estimate pool that this configuration also carries (same id)
  - every part only this configuration carries that is still labelled estimate with no listing, datasheet, slicer or
    audit basis (switch, DFR1202, plugs, leads, hatch tape, bars, screws); the Tattu 2S 650 keeps its 43 g listing, as the
    w918 rule kept the Crazepony 110 g listing.
Run with the microduck_rl venv from anywhere.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

T = Path("/Users/xiangzheng/code/robotics/microduck-sim/microduck_rl")
AUDIT_DIR = Path("/Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122/mass-audit-20261123")
sys.path.insert(0, str(T / "cmu/model"))
import apply_masses  # noqa: E402

NAME = "battery-20261104-w-20261124"
BASE = "battery-20261104"
OUT_DIR = Path(__file__).resolve().parent

w918 = json.loads((AUDIT_DIR / "build_result.json").read_text())
FACTOR = w918["factor"]
W918_POOL = set(w918["pool_ids"])

base_manifest = json.loads((T / f"cmu/model/manifests/{BASE}.json").read_text())
parts = {p["id"]: p for p in base_manifest["parts"]}
audit = json.loads(apply_masses.AUDIT_PATH.read_text())
npf = next(x for x in audit["models"]["official_current"]["parts"] if x["id"] == "np_f970")

remove_ids: list[str] = []
add: list[dict] = []
ledger: list[dict] = []
SUFFIX = "-w1124"


def scaled(p: dict, new_g: float, new_id: str, source: str, basis: str, label: str) -> dict:
    q = {k: v for k, v in p.items() if k not in ("position_note",)}
    f = new_g / (p["mass_kg"] * 1000)
    q["id"] = new_id
    q["mass_kg"] = new_g / 1000
    if "inertia_about_com_kg_m2" in q:
        q["inertia_about_com_kg_m2"] = (np.array(q["inertia_about_com_kg_m2"]) * f).tolist()
    q["basis"] = basis
    q["label"] = label
    q["source"] = source
    return q


def replace(pid: str, new_g: float, source: str, basis: str = "slicer", label: str = "slicer") -> None:
    p = parts[pid]
    remove_ids.append(pid)
    add.append(scaled(p, new_g, pid + SUFFIX, source + f" Replaces {pid} ({p['mass_kg']*1000:.3f} g, {p.get('label')}).",
                      basis, label))
    ledger.append(dict(id=pid, old_g=round(p["mass_kg"] * 1000, 3), new_g=round(new_g, 3), basis=basis, source=source))


# a. rest of the NP-F970 (same arithmetic as build_variant.py)
extra = npf["assumption_dependent_removal_upper_bound_g"] - apply_masses.BATTERY_REMOVE_KG * 1000
src_a = ("Pollen's trunk_base lumps the NP-F970 at about 123.5 g (2026-11-23 mass audit official_residual.py); apply_masses "
         f"removes 90 g; this removes the rest up to the audit's upper bound 123.198 g: {extra:.3f} g at the uniform-mesh COM "
         "and inertia. Same correction as battery-v2m5-w918-20261123. Inference from CAD, not weighed.")
add.append(dict(
    id="remove-np_f970-rest" + SUFFIX, body="trunk_base", mass_kg=-extra / 1000,
    position_m=list(npf["uniform_mesh_com_in_body_m"]),
    inertia_about_com_kg_m2=(-extra / 1000 * np.array(npf["uniform_mesh_inertia_per_kg_m2"])).tolist(),
    basis="audit", label="audit", source=src_a))
ledger.append(dict(id="remove-np_f970-rest" + SUFFIX, old_g=0.0, new_g=round(-extra, 3), basis="audit", source=src_a))

# b. rest of Pollen's head electronics, split like the existing removals
HEAD_RES_G = 44.66
head_ids = ["remove-official-pi-zero-2w", "remove-official-lens", "remove-official-elec_rpi_robot_hat_pcb",
            "remove-official-m12_lens_holder", "remove-official-speaker"]
removed_head = -sum(parts[i]["mass_kg"] for i in head_ids) * 1000
rest = HEAD_RES_G - removed_head
for i in head_ids:
    p = parts[i]
    g = p["mass_kg"] * 1000 / removed_head * rest  # negative
    src = (f"Pollen's jaw_soft CAD holds {HEAD_RES_G} g beyond its printed meshes x 1.0558 g/cm3, 2 x 18 g XL330 and the "
           f"bearing (official_residual.py, 2026-11-23); the base removes {removed_head:.2f} g of head electronics, this "
           f"removes {i}'s share of the other {rest:.2f} g. Same correction as battery-v2m5-w918-20261123. Inference from CAD.")
    q = scaled(p, g, i + "-rest" + SUFFIX, src, "audit", "audit")
    add.append(q)
    ledger.append(dict(id=q["id"], old_g=0.0, new_g=round(g, 3), basis="audit", source=src))

# c. thigh plates
m_off = mujoco.MjSpec.from_file(str(T / "src/mjlab_microduck/robot/microduck/robot_allcollisions.xml")).compile()
PLATE_OFF_G = 5.64 + 0.75 * 1.0558
for body in ("upper_leg_left", "upper_leg_right"):
    b = m_off.body(body).id
    g = next(g for g in range(m_off.ngeom) if m_off.geom_bodyid[g] == b and m_off.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
             and m_off.mesh(m_off.geom_dataid[g]).name == "upper_leg_rigidity_plate" and m_off.geom_contype[g] == 0)
    dg = -(PLATE_OFF_G - 0.87)
    src = (f"Pollen's {body} carries 5.64 g beyond its PLA meshes, 2 x 18 g XL330 and the bearing (official_residual.py); "
           "inferred denser rigidity plate (implied 6.43 g). Ours is PLA: 0.87 g slicer model mass, release-ThighPlate-L "
           f"Black Elegoo, 100 % infill. Net {dg:.3f} g at the plate mesh centre. Same correction as "
           "battery-v2m5-w918-20261123. Inference.")
    add.append(dict(id=f"remove-official-rigidity_plate-{body}" + SUFFIX, body=body, mass_kg=dg / 1000,
                    position_m=[float(x) for x in m_off.geom_pos[g]], dimensions_m=[0.001, 0.045, 0.058],
                    basis="audit", label="audit", source=src))
    ledger.append(dict(id=f"remove-official-rigidity_plate-{body}" + SUFFIX, old_g=0.0, new_g=round(dg, 3), basis="audit",
                       source=src))

# d. printed parts common to both configurations, slicer grams (same figures as build_variant.py)
replace("add-jaw_frame-20261104", 20.763, "V1.9 Elegoo G-code object jaw_frame model 20.763 g (v19-mass-manifest summary "
        "sliced_mass_g; sliced solid volume 27.964 cm3 against this part's CAD 27.952 cm3: same geometry).")
replace("add-head_bottom-20261104", 30.394, "release-V1.36 Yellow Elegoo G-code object head_bottom model 30.394 g "
        "(4 walls, 30 % gyroid; mass-audit-20261123/slicer_objects.json).")
replace("add-mouth_sliding_ring-20261104", 0.718, "release-V1.37 Black Elegoo G-code object jaw_ring_capped model 0.718 g.")
# d'. 650 mAh backpack prints (only this configuration), slicer grams of the release the base part names
replace("add-bp-frame-v140", 16.500, "release-V1.40 Orange Elegoo G-code object battery_backpack_frame model 16.500 g "
        "(4 walls, 30 % gyroid; support 9.841 g not counted; mass-audit-20261123/slicer_objects.json).")
replace("add-bp-cap-v141", 10.870, "release-V1.41 Orange Elegoo G-code object battery_backpack_cap model 10.870 g "
        "(4 walls, 30 % gyroid; support not counted; mass-audit-20261123/slicer_objects.json).")
replace("add-bp-hatch-v141", 1.837, "release-V1.41 Orange Elegoo G-code object battery_hatch model 1.837 g "
        "(4 walls, 30 % gyroid; support not counted; mass-audit-20261123/slicer_objects.json).")
t_sourced = None

# Step 2: the w918 factor, carried over
SOURCED = {"slicer", "datasheet", "listing", "audit"}
# kept like build_variant.py's LISTED: Tattu 2S 650 listing 43 g (as the Crazepony 110 g), speaker 2.3 g and amplifier
# 1.2 g (datasheet values of the base manifest; both bodies carry them, the w918 rule kept them)
LISTED_ONLY_HERE = {"add-bp-battery-tattu-2s-650-d037", "add-speaker-20261104", "add-amplifier-20261104"}
common_pool = [p for i, p in parts.items() if i in W918_POOL and i not in remove_ids]
only_here = [p for i, p in parts.items() if i not in W918_POOL and i not in remove_ids and i not in LISTED_ONLY_HERE
             and p["mass_kg"] > 0 and p.get("label") not in SOURCED and p.get("basis") not in SOURCED]
# every part that is only here and still an estimate must be a 650 mAh backpack part
assert all(p["id"].startswith("add-bp-") for p in only_here), [p["id"] for p in only_here if not p["id"].startswith("add-bp-")]
scaled_rows = []
for p, why in [(p, "common") for p in common_pool] + [(p, "650-only") for p in only_here]:
    remove_ids.append(p["id"])
    g = p["mass_kg"] * 1000 * FACTOR
    tag = ("w918 estimate pool part, same factor as battery-v2m5-w918-20261123" if why == "common" else
           "estimate carried only by the 650 mAh configuration, no listing/datasheet/slicer source found")
    add.append(scaled(p, g, p["id"] + SUFFIX,
                      p.get("source", "") + f" [w1124 2026-11-24: x{FACTOR:.4f}, the factor measured on the weighed 918 g "
                      f"robot (mass-audit-20261123/build_result.json), carried over, not re-measured; {tag}; was "
                      f"{p['mass_kg']*1000:.3f} g]", p.get("basis", "estimate"), "estimate"))
    scaled_rows.append(dict(id=p["id"], old_g=round(p["mass_kg"] * 1000, 4), new_g=round(g, 4), group=why))


def measure(part_list: list[dict]) -> tuple[float, list[float]]:
    spec = mujoco.MjSpec.from_file(str(apply_masses.SCENE_XML))
    apply_masses.apply_parts_to_spec(spec, part_list + [apply_masses.battery_removal_part()])
    m = apply_masses._compile(spec)
    t, com = apply_masses.mass_and_com(m)
    return t, [float(x) for x in com]


kept = [p for i, p in parts.items() if i not in remove_ids]
t2, com2 = measure(kept + add)
t0, com0 = measure(list(parts.values()))

variant = {
    "variant": NAME,
    "describes": ("battery-20261104 (the robot of 2026-11-04 to 11-22: 650 mAh Tattu backpack, V1.40 frame, V1.41 cap and "
                  "hatch, D-037 bars) with the corrections battery-v2m5-w918-20261123 got, in the same order by the same "
                  "rules: Pollen CAD mass our robot does not carry (NP-F970 rest, head electronics rest, denser thigh "
                  "plates), slicer grams for jaw_frame, head_bottom, jaw ring and the 650 mAh frame, cap and hatch, then the "
                  f"factor x{FACTOR:.4f} measured on the weighed 918 g robot, carried over (not re-measured) to "
                  f"{len(common_pool)} shared estimates and {len(only_here)} 650-only estimates; the Tattu keeps its 43 g "
                  "listing. Positions and centres unchanged. Never weighed. Built 2026-11-24 by "
                  "extensions/battery-walk-20261122/ky-20261124/build_body_20261104w.py; not current."),
    "base": f"{BASE}.json",
    "remove_ids": remove_ids,
    "position_frame": json.loads((T / "cmu/model/variants/battery-20261104.json").read_text())["position_frame"],
    "excluded": base_manifest["excluded"][:-1] if base_manifest["excluded"][-1].startswith("NP-F970 battery: removed by apply_masses") else base_manifest["excluded"],
    "estimation": {
        "date": "2026-11-24",
        "weighed": "not weighed in this configuration; the factor comes from the 918 g weighing of 2026-11-23",
        "factor": FACTOR,
        "factor_rule": "carried over from battery-v2m5-w918-20261123 (mass-audit-20261123/build_result.json), not re-measured",
        "uncertainty": "The 52 g residual of the weighed robot is spread over estimates by mass; this body inherits that "
                       "assumption. The 650 mAh backpack switch, DFR1202, plugs, leads, bars, tape and screws have no "
                       "sourced figure and take the factor.",
        "audit": "extensions/battery-walk-20261122/ky-20261124/body_20261104w.txt",
    },
    "add": add,
}
vpath = T / f"cmu/model/variants/{NAME}.json"
vpath.write_text(json.dumps(variant, indent=1) + "\n")
res = dict(before=dict(total_g=t0, com_mm=com0), after=dict(total_g=t2, com_mm=com2), factor=FACTOR,
           ledger=ledger, scaled=scaled_rows, n_common=len(common_pool), n_only_here=len(only_here))
(OUT_DIR / "body_20261104w_build.json").write_text(json.dumps(res, indent=1) + "\n")
print(json.dumps({k: v for k, v in res.items() if k != "scaled"}, indent=1))
for r in scaled_rows:
    if r["group"] == "650-only":
        print("650-only scaled", r)
