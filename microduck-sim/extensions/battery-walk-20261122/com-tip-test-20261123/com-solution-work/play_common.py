"""Shared loading for the play analysis: fk_play.json (model, both foot frames) + windows3_rows_used.json (logged rows)
+ results.jsonl. Per row: cx, cz (flat-foot model COM, mm from heel / above sole frame), enc (flat-foot trunk pitch),
imu (logged trunk pitch, trim already applied by the brain), r = imu - enc, joint anchors and trunk-side COMs.
All values are the mean of the left and right foot frames (each with its own leg), as in analyse3/4."""
import json, math
from pathlib import Path
W = Path(__file__).resolve().parent
FK = json.load(open(W / "fk_play.json"))
WN = json.load(open(W / "windows3_rows_used.json"))
RES = [json.loads(l) for l in open(W.parent / "results.jsonl") if l.strip()]
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
M = FK["mass_g"]

def flat(s):
    L, R = s["left"], s["right"]
    av = lambda f: (f(L) + f(R)) / 2
    o = {"cx": av(lambda x: x["c"][0]), "cz": av(lambda x: x["c"][1]), "enc": av(lambda x: x["enc"]),
         "foot_x": av(lambda x: x["foot"]["c"][0]), "foot_z": av(lambda x: x["foot"]["c"][1]), "foot_m": av(lambda x: x["foot"]["m"])}
    for j in ("ankle", "knee", "hip_pitch"):
        o[j] = {"ax": av(lambda x: x[j]["a"][0]), "az": av(lambda x: x[j]["a"][1]), "ux": av(lambda x: x[j]["up"][0]),
                "uz": av(lambda x: x[j]["up"][1]), "m": av(lambda x: x[j]["m_up"])}
        o[j]["load"] = o[j]["ux"] - o[j]["ax"]  # + = trunk-side COM ahead of the joint axis (joint loaded forward)
    o["lr_enc"] = L["enc"] - R["enc"]
    return o

def lines():
    out = {}
    for ln, s in enumerate(RES, 1):
        rows = FK["rows"].get(str(ln))
        if not rows: continue
        rr = []
        for r, w in zip(rows, WN[str(ln)]):
            assert abs(r["t"] - w["t"]) < 1e-6
            o = flat(r["s"]); o.update({"t": r["t"], "imu": r["imu"], "q": w["q"], "goal": w.get("goal_tick"), "pos": w.get("pos_tick")})
            o["r"] = o["imu"] - o["enc"]
            rr.append(o)
        out[ln] = rr
    return out

def fall_row(s, rows):
    """analyse3/4 definition: first row with IMU rate beyond 10 deg/s in the sweep's sign over 0.1 s, monotone to onset+0.4, > 5 deg."""
    if not s.get("onset"): return None
    sgn = -1 if s["dir"] == "back" else 1; ton = s["onset"]["row_t"]
    pre = [r for r in rows if r["t"] <= ton + 0.4]
    for i, r in enumerate(pre):
        j = [x for x in pre if r["t"] - 0.1 <= x["t"] <= r["t"]]
        rate = sgn * (r["imu"] - j[0]["imu"]) / max(1e-3, r["t"] - j[0]["t"])
        if rate > 10 and all(sgn * x["imu"] >= sgn * r["imu"] - 0.06 for x in pre[i:]) and sgn * (pre[-1]["imu"] - r["imu"]) > 5:
            return r
    return None

def static(rows, i, dt=0.25):
    r = rows[i]; nxt = [x for x in rows[i + 1:] if x["t"] <= r["t"] + dt]
    return bool(nxt) and max(abs(x["imu"] - r["imu"]) for x in nxt) < 0.2 and max(abs(x["cx"] - r["cx"]) for x in nxt) < 0.15

def held_row(rows, fall):
    before = [i for i, r in enumerate(rows) if r["t"] < fall["t"]]
    for i in reversed(before):
        if static(rows, i): return rows[i]
    return None

def rot(x, z, th_deg):
    """Pitch a vector (x fwd, z up) forward (nose down) by th."""
    t = math.radians(th_deg); return x * math.cos(t) + z * math.sin(t), -x * math.sin(t) + z * math.cos(t)
