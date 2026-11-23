"""Stand posture across battery packs, from the robot's own episode logs (Mac mini ~/duck-walks/episodes).

For every quiet stretch of stand mode (open-loop stand pose, KP 400, fixed joint targets) and of balance (walk mode,
stand policy, zero command) it prints the mean leg joints (servo ID order), leg currents, the policy's gravity pitch
(trimmed, `gb`) and the raw accelerometer pitch (`acc`, untrimmed IMU frame: x up, -y forward), then the median per
pack era. Separates the causes of the forward lean on the 3000 mAh pack:
  - mass/COM: the same fixed stand-mode targets give more ankle/knee current (and more sag) on the heavier pack;
  - IMU mount: raw accelerometer pitch changes with the pack while joints and currents stay the same.
Usage (Mac mini): python3 pack_stand_compare.py [--root ~/duck-walks/episodes] [--kinds stand balance]
"""
import argparse, glob, gzip, json, os
from datetime import datetime
import numpy as np

NAMES = ["R_ank", "R_knee", "R_hp", "R_hr", "R_hy", "L_ank", "L_knee", "L_hp", "L_hr", "L_hy"]
# pack eras (local time EST); fact power / trunk_pitch_charger_pack_20261121 / parts_a7z_extensions
ERAS = [("650mAh", "2026-11-04 00:00", "2026-11-21 13:50"),
        ("charger", "2026-11-21 13:50", "2026-11-22 18:40"),
        ("3000mAh", "2026-11-22 18:40", "2026-12-31 00:00")]


def era(t):
    s = datetime.fromtimestamp(t).strftime("%Y-%m-%d %H:%M")
    for name, a, b in ERAS:
        if a <= s < b:
            return name
    return None


def rows(p):
    op = gzip.open if p.endswith(".gz") else open
    with op(p, "rb") as f:
        for l in f:
            if l.startswith(b"{"):
                try:
                    yield json.loads(l)
                except ValueError:
                    pass


def stretches(p, kinds):
    """Quiet stretches: same mode, torque on, >= 1.5 s after the mode starts, leg speed rms < 0.1 rad/s, >= 2 s."""
    cur, mode0, tstart = [], None, None
    for r in rows(p):
        m = r.get("mode")
        c = r.get("cmd") or {}
        zero = not any(c.get(k) for k in ("vx", "vy", "vtheta"))
        kind = "stand" if m == "stand" else ("balance" if m == "walk" and zero else None)
        ok = (kind in kinds and r.get("torque") and r.get("q") and r.get("acc") and r.get("cur_ma")
              and r.get("gb") and len(r["q"]) >= 10)
        if kind != mode0:
            mode0, tstart = kind, r.get("t")
            if len(cur) >= 100:
                yield mode0_prev, cur
            cur = []
        mode0_prev = kind
        if not ok:
            if len(cur) >= 100:
                yield kind, cur
            cur = []
            continue
        dq = np.array(r.get("dq") or [0] * 10, float)[:10]
        if r["t"] - tstart < 1.5 or np.sqrt(np.mean(dq ** 2)) > 0.1:
            if len(cur) >= 100:
                yield kind, cur
            cur = []
            continue
        cur.append(r)
    if len(cur) >= 100:
        yield mode0_prev, cur


def summarize(S):
    q = np.array([r["q"][:10] for r in S], float).mean(0)
    i = np.array([r["cur_ma"][:10] for r in S], float).mean(0)
    gb = np.array([r["gb"] for r in S], float)
    acc = np.array([r["acc"] for r in S], float)
    pol = np.degrees(np.arctan2(gb[:, 0], -gb[:, 2])).mean()
    u = acc / np.linalg.norm(acc, axis=1, keepdims=True)
    # accelerometer pitch, untrimmed: -atan2(ay, ax) (x up, y back); over the c1s1b stands it tracks the policy's
    # pitch with corr 0.99, slope 0.93
    raw = -np.degrees(np.arctan2(u[:, 1], u[:, 0])).mean()
    sv = [r.get("servo_v") for r in S if isinstance(r.get("servo_v"), list) and r["servo_v"][1]]
    return q, i, float(pol), float(raw), len(S)


def fmt(q, i):
    return (" q " + " ".join(f"{v:+.3f}" for v in q[[0, 1, 2, 5, 6, 7]]) +
            " | mA " + " ".join(f"{v:+5.0f}" for v in i[[0, 1, 2, 5, 6, 7]]))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.path.expanduser("~/duck-walks/episodes"))
    ap.add_argument("--kinds", nargs="*", default=["stand", "balance"])
    ap.add_argument("--files", nargs="*")
    a = ap.parse_args()
    files = a.files or sorted(glob.glob(f"{a.root}/*/*-stand.jsonl.gz") + glob.glob(f"{a.root}/*/*-balance.jsonl.gz"))
    per = {}
    print("columns: q and mA for R_ank R_knee R_hp L_ank L_knee L_hp (rad, mA); pitch = policy gb (trimmed), "
          "raw = accelerometer (untrimmed)")
    for p in files:
        for kind, S in stretches(p, set(a.kinds)):
            e = era(S[0]["t"])
            if e is None:
                continue
            q, i, pol, raw, n = summarize(S)
            per.setdefault((e, kind), []).append((q, i, pol, raw, n))
            print(f"{e:8s} {kind:7s} {datetime.fromtimestamp(S[0]['t']):%m-%d %H:%M:%S} n {n:4d} pitch {pol:+5.1f} "
                  f"raw {raw:+5.1f}" + fmt(q, i))
    print("\nmedian per era (stretches)")
    for (e, kind), L in sorted(per.items(), key=lambda kv: ([x[0] for x in ERAS].index(kv[0][0]), kv[0][1])):
        q = np.median([x[0] for x in L], 0); i = np.median([x[1] for x in L], 0)
        pol = np.median([x[2] for x in L]); raw = np.median([x[3] for x in L])
        print(f"{e:8s} {kind:7s} k {len(L):3d} pitch {pol:+5.1f} raw {raw:+5.1f} raw-pitch {raw - pol:+5.1f}" + fmt(q, i))
