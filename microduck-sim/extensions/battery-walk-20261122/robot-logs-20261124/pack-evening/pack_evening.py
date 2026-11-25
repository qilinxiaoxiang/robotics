"""Per-press read of the 2026-11-24 evening pack walks (bf-b4-full-3-5500, flight pack fitted). Mac only, read-only.
Usage: ~/.venvs/microduck-dyn/bin/python pack_evening.py duck_wired_log_pack1124-191805.jsonl

Reuses straight-stability-20261123/straight_stability.metrics (jumps/s via fall_anatomy, pitch/roll sd, robot yaw from
the BNO quaternion, turn input) unchanged. Its press filter needs >= 1 s of command, and both presses tonight were
shorter, so the window here is one walk attempt: from the first nonzero walk command to the brain leaving walk mode,
cut 0.4 s (fa.LEAD_END) before trunk tilt passes 30 deg; it is also split into the commanded part and the coast after
release (command zero, walk policy still running). Tilt from gb via fa.pr (+ pitch = nose down)."""
import json
import math
import os
import sys

import numpy as np

E = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
for d in ("straight-stability-20261123", "fall-anatomy-20261123", "gap-c2-20261122"):
    sys.path.append(os.path.join(E, d))
import straight_stability as ss  # noqa: E402
import fall_anatomy as fa  # noqa: E402

KEEP = ss.KEEP + ("late", "loop_ms", "imu_age", "missing", "legs_ma", "servo_v", "battery", "kp", "age_used")


def tilt(gb):
    p, r = fa.pr([gb])
    return float(p[0]), float(r[0]), math.hypot(float(p[0]), float(r[0]))


def main():
    rows = []
    for line in open(sys.argv[1]):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        rows.append({k: r.get(k) for k in KEEP})
    t0 = rows[0]["t"]
    nz = lambda c: bool(c) and c.get("mode") == "walk" and any(abs(float(c.get(k) or 0)) > 1e-6 for k in ("vx", "vy", "vtheta"))
    out = []
    i = 0
    while i < len(rows):
        if not nz(rows[i]["cmd"]):
            i += 1
            continue
        a = i
        cmd = rows[a]["cmd"]
        while i < len(rows) and nz(rows[i]["cmd"]):
            i += 1
        rel = i
        while i < len(rows) and rows[i]["mode"] == "walk":
            i += 1
        end = i
        A = rows[a:end + 150]
        t30 = next((r["t"] for r in A if r.get("gb") and tilt(r["gb"])[2] > 30), None)
        peak = max(A, key=lambda r: tilt(r["gb"])[2] if r.get("gb") else 0)
        W = [r for r in rows[a:end] if r.get("gb") and r.get("action") is not None
             and (t30 is None or r["t"] < t30 - fa.LEAD_END)]
        d = dict(t_press=round(rows[a]["t"] - t0, 2), clock=None, cmd={k: cmd.get(k) for k in ("vx", "vy", "vtheta")},
                 press_s=round(rows[rel]["t"] - rows[a]["t"], 2), walk_mode_s=round(rows[end - 1]["t"] - rows[a]["t"], 2),
                 coast_s=round(rows[end - 1]["t"] - rows[rel]["t"], 2),
                 policy_set=sorted({r.get("policy") for r in rows[a:end]} - {None}),
                 left_walk_to=rows[end]["mode"] if end < len(rows) else None,
                 left_walk_cmd=rows[end]["cmd"] if end < len(rows) else None,
                 tilt30_after_press_s=round(t30 - rows[a]["t"], 2) if t30 else None,
                 peak_tilt=round(tilt(peak["gb"])[2], 1), peak_pitch=round(tilt(peak["gb"])[0], 1),
                 peak_at_s=round(peak["t"] - rows[a]["t"], 2))
        import time
        d["clock"] = time.strftime("%H:%M:%S", time.localtime(rows[a]["t"]))
        # tilt inside walk mode only, before fall onset
        tw = [tilt(r["gb"]) for r in W]
        d["walk_pitch_range"] = [round(min(x[0] for x in tw), 1), round(max(x[0] for x in tw), 1)]
        d["walk_roll_range"] = [round(min(x[1] for x in tw), 1), round(max(x[1] for x in tw), 1)]
        d["jumps_per_s"] = fa.jumps_per_s(W)
        m = ss.metrics(W, True)
        for k in ("dur", "pitch_sd", "roll_sd", "pitch_mean", "yaw_deg", "yaw_mean", "yaw_sd", "yaw_peak",
                  "turn_mean", "turn_sd", "turn_peak", "frac_turn_ge1", "step_hz", "gyro_int_deg"):
            d[k] = m.get(k)
        Wc = [r for r in W if nz(r["cmd"])]
        Wz = [r for r in W if not nz(r["cmd"])]
        d["jumps_per_s_cmd"] = fa.jumps_per_s(Wc) if len(Wc) > 5 else None
        d["jumps_per_s_coast"] = fa.jumps_per_s(Wz) if len(Wz) > 5 else None
        pr = np.array([(r.get("gyro_body") or [0, 0, 0])[1] for r in W], float)
        d["pitch_rate_peak_rad_s"] = round(float(np.max(np.abs(pr))), 2)
        acts = np.array([r["action"] for r in W], float)
        d["action_abs_peak"] = round(float(np.max(np.abs(acts))), 2)
        d["legs_ma_peak"] = max(r.get("legs_ma") or 0 for r in rows[a:end])
        d["loop_ms_max"] = round(max(r.get("loop_ms") or 0 for r in rows[a:end]), 1)
        d["imu_age_max"] = round(max(r.get("imu_age") or 0 for r in rows[a:end]), 3)
        d["late_added"] = (rows[end - 1].get("late") or 0) - (rows[a].get("late") or 0)
        d["missing_ticks"] = sum(1 for r in rows[a:end] if r.get("missing"))
        d["servo_v"] = sorted({tuple(r.get("servo_v") or []) for r in rows[a:end] if (r.get("servo_v") or [None, None])[1]})
        d["battery"] = sorted({r.get("battery") for r in rows[a:end]} - {None})
        out.append(d)
    for d in out:
        print(json.dumps(d, default=str))


if __name__ == "__main__":
    main()
