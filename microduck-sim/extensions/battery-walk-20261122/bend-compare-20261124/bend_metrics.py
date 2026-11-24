"""Measure every groundpick bend in walk_wired brain logs with one code path (Mac only, read-only on the logs).

    ~/.venvs/microduck-dyn/bin/python bend_metrics.py OUT.json LABEL=LOG.jsonl [LABEL=LOG.jsonl ...]

A bend = a run of rows whose brain mode is "groundpick"; t=0 is the first row whose cmd asks for groundpick
before that run. Trunk pitch = atan2(gb_x, -gb_z) (+ nose down); pitch rate = gyro_body[1] (+ nose down, checked
against d(pitch)/dt) or the pitch derivative when gyro_body is missing. Pose model as head_point_check.py:
current as-built variant, trunk attitude from gb, lowered until the lowest foot collision point is on the floor.
Forehead = lowest point of mesh top_head_shell above the floor; beak = site mouth_tip. Joint flexion reported in
the right-side sign: (R - L) / 2 per pair (q in servo-ID order 1..14).
Phases: descent = command to rise command (cmd phase > 0.34 or gp_phase > 0.345); rise = rise command to the end
of the groundpick run. Knees start to straighten = first rise row where knee flexion is 0.05 rad below its hold.
Second dip = largest nose-down pitch rate after that point while in groundpick (flag if > 1 rad/s).
"""
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

SIM = Path("/Users/xiangzheng/code/robotics/microduck-sim")
sys.path.insert(0, str(SIM / "microduck_rl/cmu/model"))
sys.path.insert(0, str(SIM / "extensions/battery-walk-20261122/k1-launch-20261124"))
import apply_masses as am  # noqa: E402
from bend_statics import geom_points  # noqa: E402

Q = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
     "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]


class Pose:
    def __init__(self):
        self.variant = json.loads((SIM / "microduck_rl/cmu/model/current.json").read_text())["variant"]
        spec, _ = am.build_scene(self.variant)
        m = self.m = am._compile(spec)
        self.d = mujoco.MjData(m)
        jn = [m.joint(i).name.split("/")[-1] for i in range(m.njnt)]
        self.qa = m.jnt_qposadr
        self.root = next(i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE)
        self.jadr = [self.qa[jn.index(n)] for n in Q]
        self.mouth = m.site("mouth_tip").id
        self.feet = [g for g in range(m.ngeom) if (m.geom(g).name or "").endswith("foot_collision")]
        self.fore = [g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
                     and m.mesh(m.geom_dataid[g]).name == "top_head_shell"]
        self.trunk_b = m.jnt_bodyid[self.root]
        assert self.fore, "no top_head_shell mesh"

    def heights(self, q, gb):
        m, d = self.m, self.d
        gb = np.asarray(gb, float) / np.linalg.norm(gb)
        axis = np.cross(gb, np.array([0, 0, -1.0]))
        s, c = np.linalg.norm(axis), float(np.dot(gb, np.array([0, 0, -1.0])))
        quat = np.zeros(4)
        mujoco.mju_axisAngle2Quat(quat, axis / s if s > 1e-9 else np.array([0, 1.0, 0]), np.arctan2(s, c))
        d.qpos[:] = m.qpos0
        a = self.qa[self.root]
        d.qpos[a:a + 3] = (0, 0, 0.3)
        d.qpos[a + 3:a + 7] = quat
        for adr, v in zip(self.jadr, q):
            d.qpos[adr] = v
        mujoco.mj_kinematics(m, d)
        floor = min(geom_points(m, d, g)[:, 2].min() for g in self.feet)
        fore = min(geom_points(m, d, g)[:, 2].min() for g in self.fore) - floor
        beak = d.site_xpos[self.mouth, 2] - floor
        trunk = d.xpos[self.trunk_b, 2] - floor
        return fore * 1000, beak * 1000, trunk * 1000


def flex(q, i_r, i_l):
    return (q[i_r] - q[i_l]) / 2


def load(path):
    rows, t0 = [], None
    with open(path) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if t0 is None:
                t0 = r["t"]
            if r.get("q") is None or r.get("gb") is None:
                continue
            r = {k: r.get(k) for k in ("q", "gb", "gyro_body", "mode", "cmd", "gp_phase", "action", "action_raw",
                                        "policy")} | {"_t": r["t"] - t0}
            rows.append(r)
    return rows


def cmd_gp(r):
    c = r.get("cmd") or {}
    return c.get("mode") == "groundpick"


def bends(rows):
    out, i, n = [], 0, len(rows)
    while i < n:
        if rows[i].get("mode") == "groundpick":
            j = i
            while j < n and rows[j].get("mode") == "groundpick":
                j += 1
            k = i
            while k > 0 and cmd_gp(rows[k - 1]) and rows[k - 1].get("mode") != "groundpick" and \
                    rows[i]["_t"] - rows[k - 1]["_t"] < 3:
                k -= 1
            out.append((k, i, j))
            i = j
        else:
            i += 1
    return out


def measure(rows, k, i, j, pose):
    seg = rows[k:j]
    tc = rows[k]["_t"]
    t = np.array([r["_t"] - tc for r in seg])
    gb = np.array([r["gb"] for r in seg], float)
    pitch = np.degrees(np.arctan2(gb[:, 0], -gb[:, 2]))
    if all(r.get("gyro_body") for r in seg):
        prate = np.array([r["gyro_body"][1] for r in seg])
        src = "gyro_body[1]"
    else:
        prate = np.gradient(np.radians(pitch), t)
        src = "d(pitch)/dt"
    dpdt = np.gradient(np.radians(pitch), t)
    sign_corr = float(np.corrcoef(prate, dpdt)[0, 1]) if len(t) > 5 else float("nan")
    q = np.array([r["q"] for r in seg], float)
    knee = flex(q.T, 1, 6)
    hip = flex(q.T, 2, 7)
    ank = flex(q.T, 0, 5)
    neck = q[:, 11]
    headp = q[:, 10]
    gp = np.array([r.get("gp_phase") if r.get("gp_phase") is not None else np.nan for r in seg], float)
    cph = np.array([(r.get("cmd") or {}).get("phase", np.nan) if cmd_gp(r) else np.nan for r in seg], float)
    act = np.array([max((abs(v) for v in (r.get("action_raw") or r.get("action") or [])), default=0.0)
                    for r in seg])
    # rise command
    rise_idx = None
    hc = next((v for v in cph if not np.isnan(v)), 0.33)
    for a in range(len(seg)):
        if (not np.isnan(cph[a]) and cph[a] > hc + 0.05) or (not np.isnan(gp[a]) and gp[a] > hc + 0.015):
            rise_idx = a
            break
    if rise_idx is None:
        rise_idx = len(seg)
    hts = np.array([pose.heights(r["q"], r["gb"]) for r in seg])
    fore, beak, trunk = hts[:, 0], hts[:, 1], hts[:, 2]
    dsc = slice(0, rise_idx)
    tmin = float(trunk[dsc].min())
    desc_i = int(np.argmax(trunk[dsc] <= tmin + 2.0))
    hold = slice(min(desc_i + 15, max(rise_idx - 1, 0)), rise_idx)
    if hold.stop - hold.start < 3:
        hold = slice(max(rise_idx - 10, 0), max(rise_idx, 1))
    knee_hold = float(np.median(knee[hold]))
    straight_i = None
    for a in range(rise_idx, len(seg)):
        if abs(knee[a]) < abs(knee_hold) - 0.05:
            straight_i = a
            break
    dip = None
    if straight_i is not None:
        b = straight_i + int(np.argmax(prate[straight_i:]))
        dip = (float(prate[b]), float(t[b]), float(gp[b]) if not np.isnan(gp[b]) else None)
    ph09 = None
    for a in range(len(seg)):
        if not np.isnan(gp[a]) and gp[a] >= 0.9:
            ph09 = float(neck[a])
            break
    fi = int(np.argmin(fore))
    pd_i = int(np.argmax(prate[dsc])) if rise_idx > 0 else 0
    res = {
        "t_cmd": round(float(tc), 2), "t_mode": round(float(rows[i]["_t"]), 2), "t_end": round(float(seg[-1]["_t"]), 2),
        "policy_field": seg[-1].get("policy"), "prate_source": src, "prate_vs_dpitch_corr": round(sign_corr, 2),
        "hold_phase_cmd": float(np.nanmedian(cph[:rise_idx])) if rise_idx and not np.all(np.isnan(cph[:rise_idx]))
        else None,
        "rise_cmd_s": round(float(t[rise_idx]), 2) if rise_idx < len(seg) else None,
        "descent_s": round(float(t[desc_i]), 2),
        "trunk_min_mm": round(tmin, 1), "trunk_stand_mm": round(float(trunk[0]), 1),
        "peak_pitch_down_deg": round(float(pitch[dsc].max()), 1),
        "peak_prate_down": round(float(prate[dsc].max()), 2), "peak_prate_t": round(float(t[pd_i]), 2),
        "hold_pitch_deg": round(float(np.median(pitch[hold])), 1),
        "hold_knee": round(knee_hold, 3), "hold_hip_pitch": round(float(np.median(hip[hold])), 3),
        "hold_ankle": round(float(np.median(ank[hold])), 3), "hold_neck": round(float(np.median(neck[hold])), 3),
        "hold_head_pitch": round(float(np.median(headp[hold])), 3),
        "stand_knee": round(float(knee[0]), 3), "stand_hip_pitch": round(float(hip[0]), 3),
        "stand_ankle": round(float(ank[0]), 3), "stand_neck": round(float(neck[0]), 3),
        "fore_min_desc_mm": round(float(fore[dsc].min()), 1),
        "fore_min_rise_mm": round(float(fore[rise_idx:].min()), 1) if rise_idx < len(seg) else None,
        "fore_hold_mm": round(float(np.median(fore[hold])), 1),
        "beak_min_desc_mm": round(float(beak[dsc].min()), 1),
        "beak_min_rise_mm": round(float(beak[rise_idx:].min()), 1) if rise_idx < len(seg) else None,
        "beak_hold_mm": round(float(np.median(beak[hold])), 1),
        "fore_min_mm": round(float(fore[fi]), 1), "fore_min_t": round(float(t[fi]), 2),
        "fore_min_gp": None if np.isnan(gp[fi]) else round(float(gp[fi]), 3),
        "fore_min_in": "descent" if fi < rise_idx else "rise",
        "knees_straighten_s": round(float(t[straight_i]), 2) if straight_i is not None else None,
        "second_dip_prate": None if dip is None else round(dip[0], 2),
        "second_dip_t": None if dip is None else round(dip[1], 2),
        "second_dip_gp": None if dip is None else dip[2],
        "second_dip": bool(dip and dip[0] > 1.0),
        "neck_at_gp09": None if ph09 is None else round(ph09, 3),
        "max_action": round(float(act.max()), 2), "max_action_desc": round(float(act[dsc].max()), 2),
        "after_mode": rows[j].get("mode") if j < len(rows) else None,
        "pitch_1s_after_end": None,
    }
    # time each joint (and trunk pitch) first covers half of its stand-to-hold change
    for name, sig in (("knee", knee), ("hip", hip), ("ankle", ank), ("neck", neck), ("pitch", pitch)):
        h = float(np.median(sig[hold]))
        half = sig[0] + 0.5 * (h - sig[0])
        hit = np.nonzero((sig[:rise_idx] - half) * np.sign(h - sig[0]) >= 0)[0]
        res[f"t50_{name}"] = round(float(t[hit[0]]), 2) if len(hit) else None
    for a in range(j, min(j + 100, len(rows))):
        if rows[a]["_t"] - seg[-1]["_t"] >= 1.0:
            g = rows[a]["gb"]
            res["pitch_1s_after_end"] = round(math.degrees(math.atan2(g[0], -g[2])), 1)
            break
    return res


def main():
    out_path = sys.argv[1]
    pose = Pose()
    allres = {"variant": pose.variant, "bends": []}
    for arg in sys.argv[2:]:
        label, path = arg.split("=", 1)
        rows = load(path)
        for (k, i, j) in bends(rows):
            if j - i < 25:
                continue
            r = measure(rows, k, i, j, pose)
            r.update(label=label, log=path)
            allres["bends"].append(r)
            print(json.dumps(r))
            sys.stdout.flush()
    Path(out_path).write_text(json.dumps(allres, indent=1))


main()
