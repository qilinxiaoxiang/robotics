"""Centre-of-mass sensitivity to where the unlocated 52.05 g of the w918 mass correction sits (2026-11-23).

Read only on the team repo: loads the current manifest (battery-v2m5-w918-20261123) and the old variant
(battery-v2m5-20261121), rebuilds alternative allocations of the same residual in memory, and measures the whole-robot
centre of mass at the STAND keyframe (the HOME pose apply_masses.mass_and_com uses). Writes com_allocation.json here.
Run with the microduck_rl venv: microduck_rl/.venv/bin/python com_allocation.py
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

T = Path("/Users/xiangzheng/code/robotics/microduck-sim/microduck_rl")
sys.path.insert(0, str(T / "cmu/model"))
import apply_masses  # noqa: E402

OUT = Path(__file__).resolve().parent / "com_allocation.json"
CUR = "battery-v2m5-w918-20261123"
OLD = "battery-v2m5-20261121"
FLOOR = 0.10  # no part below 10 % of its estimate

GROUPS = {
    "trunk": ["trunk_base"],
    "head_neck": ["neck", "neck_pitch", "yaw_roll_motion", "jaw_soft"],
    "left_leg": ["yaw2roll", "hip_l", "upper_leg_left", "leg", "ankle_left"],
    "right_leg": ["bearing_roll", "hip_l_2", "upper_leg_right", "leg_2", "ankle_right"],
}
BODY_GROUP = {b: g for g, bs in GROUPS.items() for b in bs}

man = apply_masses.load_manifest(T / f"cmu/model/manifests/{CUR}.json")
parts = [dict(p) for p in man["parts"]]
br = json.loads((Path(__file__).resolve().parents[1] / "mass-audit-20261123/build_result.json").read_text())
FACTOR = br["factor"]
R_G = br["residual_g"]
is_pool = [("x%.4f" % FACTOR) in p.get("source", "") for p in parts]
assert sum(is_pool) == br["pool_parts"] == 152, sum(is_pool)
orig_g = [p["mass_kg"] * 1000 / FACTOR if q else None for p, q in zip(parts, is_pool)]


def build(part_list):
    spec = mujoco.MjSpec.from_file(str(apply_masses.SCENE_XML))
    apply_masses.apply_parts_to_spec(spec, part_list)
    m = apply_masses._compile(spec)
    d = mujoco.MjData(m)
    apply_masses.home_qpos(m, d)
    return m, d


def sole_centre(m, d, body):
    g = next(g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(body).id and m.geom(g).name.endswith("foot_collision"))
    mid = m.geom_dataid[g]
    v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    w = d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T
    low = w[w[:, 2] < w[:, 2].min() + 1e-3]
    return np.array([(low[:, 0].min() + low[:, 0].max()) / 2, (low[:, 1].min() + low[:, 1].max()) / 2, w[:, 2].min()])


def measure(part_list):
    m, d = build(part_list)
    assert np.allclose(d.xmat[m.body("trunk_base").id].reshape(3, 3), np.eye(3)), "trunk not level at STAND"
    com = d.subtree_com[m.body("trunk_base").id].copy()  # world frame, trunk level: x forward (head side), z up
    ank = (d.xanchor[m.joint("left_ankle").id] + d.xanchor[m.joint("right_ankle").id]) / 2
    sole = (sole_centre(m, d, "ankle_left") + sole_centre(m, d, "ankle_right")) / 2
    groups = {g: round(float(sum(m.body_mass[m.body(b).id] for b in bs)) * 1000, 2) for g, bs in GROUPS.items()}
    return dict(total_g=round(float(m.body_mass.sum()) * 1000, 3),
                com_world_mm=[round(float(x) * 1000, 3) for x in com],
                com_rel_ankle_mm=[round(float(x) * 1000, 3) for x in com - ank],
                com_rel_sole_mm=[round(float(x) * 1000, 3) for x in com - sole],
                ankle_mid_mm=[round(float(x) * 1000, 2) for x in ank], sole_mid_mm=[round(float(x) * 1000, 2) for x in sole],
                group_g=groups), (m, d)


def with_scales(scales):
    """scales[i]: new mass / original estimate for pool part i (ignored for others)."""
    out = []
    for p, q, o, s in zip(parts, is_pool, orig_g, scales):
        if not q:
            out.append(p)
            continue
        f = (o * s) / (p["mass_kg"] * 1000)
        r = dict(p)
        r["mass_kg"] = p["mass_kg"] * f
        if "inertia_about_com_kg_m2" in r:
            r["inertia_about_com_kg_m2"] = (np.array(r["inertia_about_com_kg_m2"]) * f).tolist()
        out.append(r)
    return out + [apply_masses.battery_removal_part()]


def alloc(shares):
    """shares: {group: fraction of R_G}; within a group proportional to estimate, capped at the floor."""
    scales = [1.0] * len(parts)
    placed = {}
    for g, frac in shares.items():
        idx = [i for i, p in enumerate(parts) if is_pool[i] and BODY_GROUP[p["body"]] == g]
        og = sum(orig_g[i] for i in idx)
        want = R_G * frac
        k = min(want / og, 1 - FLOOR) if og > 0 else 0.0
        for i in idx:
            scales[i] = 1 - k
        placed[g] = dict(wanted_g=round(want, 3), placed_g=round(k * og, 3), pool_orig_g=round(og, 3),
                         hits_floor=bool(og == 0 or want / og > 1 - FLOOR))
    return scales, placed


# 1. per-group accounting for the current model
m_cur, d_cur = build(parts + [apply_masses.battery_removal_part()])
acct = {}
for g, bs in GROUPS.items():
    tot = float(sum(m_cur.body_mass[m_cur.body(b).id] for b in bs)) * 1000
    est = sum(p["mass_kg"] * 1000 for p, q in zip(parts, is_pool) if q and BODY_GROUP[p["body"]] == g)
    lost = sum(o - p["mass_kg"] * 1000 for p, q, o in zip(parts, is_pool, orig_g) if q and BODY_GROUP[p["body"]] == g)
    n = sum(1 for p, q in zip(parts, is_pool) if q and BODY_GROUP[p["body"]] == g)
    acct[g] = dict(total_g=round(tot, 2), estimated_g=round(est, 2), sourced_g=round(tot - est, 2), n_estimated=n,
                   lost_of_residual_g=round(lost, 2))

res = dict(about=__doc__, frame=("world at the STAND keyframe (trunk_base level and at the origin of x): +x forward toward "
                                 "the head, z up; COM = subtree COM of trunk_base"),
           residual_g=R_G, factor=FACTOR, floor=FLOOR, accounting=acct)
res["old_" + OLD], _ = measure(apply_masses.variant_parts(OLD))

variants = {
    "A_proportional_all": {g: None for g in GROUPS},
    "B_trunk": {"trunk": 1.0},
    "C_head_neck": {"head_neck": 1.0},
    "D_legs": {"left_leg": 0.5, "right_leg": 0.5},
    "E_80trunk_20head": {"trunk": 0.8, "head_neck": 0.2},
    "F_80head_20trunk": {"head_neck": 0.8, "trunk": 0.2},
}
rows = {}
for name, sh in variants.items():
    if name.startswith("A_"):
        scales, placed = [FACTOR] * len(parts), {"all": dict(placed_g=round(R_G, 3), hits_floor=False)}
    else:
        if name.startswith("D_"):  # legs: proportional over both legs' estimates together
            og = {g: sum(orig_g[i] for i, p in enumerate(parts) if is_pool[i] and BODY_GROUP[p["body"]] == g) for g in sh}
            sh = {g: og[g] / sum(og.values()) for g in og}
        scales, placed = alloc(sh)
    r, _ = measure(with_scales(scales))
    r["placed"] = placed
    rows[name] = r

a = rows["A_proportional_all"]
h = a["com_rel_ankle_mm"][2]
for name, r in rows.items():
    dx = r["com_rel_ankle_mm"][0] - a["com_rel_ankle_mm"][0]
    dz = r["com_rel_ankle_mm"][2] - a["com_rel_ankle_mm"][2]
    r["shift_from_A_mm"] = [round(dx, 3), round(dz, 3)]
    # static balance: to bring the COM back over the same foot point, pitch the body about the ankle by -atan(dx/h)
    # COM moved back (dx<0) -> trunk must lean further forward
    th = math.degrees(math.atan2(-dx, r["com_rel_ankle_mm"][2]))
    r["balance_pitch_change_deg"] = round(th, 3)
    r["balance_direction"] = "none" if abs(th) < 5e-4 else ("leans further forward" if th > 0 else "leans further back")
res["variants"] = rows

# 5. extreme allocations: greedy over pool parts by world x of each part's COM, floor 10 %
pos_x = []
for p, q in zip(parts, is_pool):
    if not q:
        pos_x.append(None)
        continue
    b = m_cur.body(p["body"]).id
    pos_x.append(float((d_cur.xpos[b] + d_cur.xmat[b].reshape(3, 3) @ np.array(p["position_m"]))[0]))
ext = {}
for label, rev in (("most_forward_parts_removed", True), ("most_rearward_parts_removed", False)):
    order = sorted([i for i in range(len(parts)) if is_pool[i]], key=lambda i: pos_x[i], reverse=rev)
    left, scales = R_G, [1.0] * len(parts)
    for i in order:
        take = min(left, (1 - FLOOR) * orig_g[i])
        scales[i] = 1 - take / orig_g[i]
        left -= take
        if left <= 1e-9:
            break
    r, _ = measure(with_scales(scales))
    dx = r["com_rel_ankle_mm"][0] - a["com_rel_ankle_mm"][0]
    r["shift_from_A_mm"] = round(dx, 3)
    r["balance_pitch_change_deg"] = round(math.degrees(math.atan2(-dx, r["com_rel_ankle_mm"][2])), 3)
    r["parts_touched"] = sum(1 for i in order if scales[i] < 1)
    ext[label] = r
res["extremes"] = ext
res["dx_for_2p5deg_mm"] = round(h * math.tan(math.radians(2.5)), 3)
res["dx_for_2p8deg_mm"] = round(h * math.tan(math.radians(2.8)), 3)
res["com_height_above_ankle_A_mm"] = h
OUT.write_text(json.dumps(res, indent=1) + "\n")
print(json.dumps({k: v for k, v in res.items() if k != "about"}, indent=1))
