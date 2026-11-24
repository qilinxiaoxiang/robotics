"""Evening hand test of Michael Lin's rcn030_w918 (model sha e77abb228c975be2) on the 918 g robot, 2026-11-24.
Read-only on log copies in logs-evening/. Runs on the Mac mini mirror (MacBook swap was 85 % used). Usage:
  ~/.venvs/microduck-dyn/bin/python evening.py > robot_test_evening_raw.txt
Measures reuse compare.py (FK, leg odometry, jumps rule, presses rule, turn stall rule). Extra here:
- press kinds: fwd (vx > 0, vy 0, vt 0), back (vx < 0, vy 0, vt 0), turnL / turnR (vx 0, vy 0, vt > 0 / < 0),
  combined (any other nonzero), zero (walk mode, all zero). A 'walk bout' joins nonzero presses whose zero gaps are < 0.6 s.
- events: tilt > 30 deg in walk mode (fall), and walk -> other mode while cmd mode is still walk (tilt stop / self stop).
- fall direction from the gravity vector at the first row past 30 deg: pitch = atan2(gb_x, -gb_z) (+ nose down),
  roll = atan2(gb_y, -gb_z) (+ = body +y side toward the ground).
- loop gaps: loop_ms > 100 or row-to-row gap > 0.1 s.
- backward policy response: per-joint action mean and sd in the press against the zero-command walk rows of the same log
  (> 1.5 s after the last nonzero command), plus swings and leg odometry as in compare.py.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import compare as C  # noqa: E402

LOGS = [os.path.join(HERE, "logs-evening", f"duck_wired_log_{s}.jsonl") for s in
        ("steprcn030-1124-170111", "steprcn030-1124-171337", "app1124-171856")]
BF = os.path.join(HERE, "logs-evening", "duck_wired_log_app1124-170742.jsonl")


def load(path):
    T, M, CM, CV, GB, Q, GY, A, QU, LM, BD, SV, FS = ([] for _ in range(13))
    with open(path, "rb") as f:
        for raw in f:
            if b'"q"' not in raw[:8]:
                continue
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            t = r.get("t"); q = r.get("q"); gb = r.get("gb")
            if t is None or not q or not gb or len(q) != 14 or any(v is None for v in q) or r.get("imu_valid") is False:
                continue
            c = r.get("cmd") or {}
            try:
                cv = [float(c.get("vx") or 0), float(c.get("vy") or 0), float(c.get("vtheta") or 0)]
            except (TypeError, ValueError):
                cv = [np.nan] * 3
            a = r.get("action")
            T.append(t); M.append(str(r.get("mode"))); CM.append(str(c.get("mode"))); CV.append(cv); GB.append(gb); Q.append(q)
            GY.append(r.get("gyro_body") or [np.nan] * 3)
            A.append(a[:14] + [np.nan] * (14 - len(a[:14])) if a else [np.nan] * 14)
            QU.append(r.get("quat") or [np.nan] * 4)
            LM.append(r.get("loop_ms") if r.get("loop_ms") is not None else np.nan)
            BD.append(r.get("battery_dv") if r.get("battery_dv") is not None else np.nan)
            sv = r.get("servo_v")
            SV.append(sv[1] if isinstance(sv, list) and len(sv) > 1 and sv[1] is not None else np.nan)
            FS.append(1 if "for_s" in c else 0)
    o = np.argsort(T)
    d = dict(t=np.array(T)[o], mode=np.array(M)[o], cmode=np.array(CM)[o], cmd=np.array(CV, float)[o],
             gb=np.array(GB, float)[o], q=np.array(Q, float)[o], gyro=np.array(GY, float)[o], act=np.array(A, float)[o],
             loop=np.array(LM, float)[o], bat=np.array(BD, float)[o], sv=np.array(SV, float)[o], for_s=np.array(FS)[o])
    d["yaw"] = C.qyaw(np.array(QU, float)[o])
    return d


def kind(c):
    vx, vy, vt = c
    if vx == 0 and vy == 0 and vt == 0: return "zero"
    if vy == 0 and vt == 0: return "fwd" if vx > 0 else "back"
    if vx == 0 and vy == 0: return "turnL" if vt > 0 else "turnR"
    return "combined"


def clock(t):
    import time
    return time.strftime("%H:%M:%S", time.localtime(t))


def at(t, x, tq, half=0.25):
    k = (t >= tq - half) & (t <= tq + half)
    return float(np.nanmean(x[k])) if k.any() else np.nan


def bouts(d, P):
    """Join nonzero presses with zero gaps < 0.6 s."""
    t = d["t"]; out = []
    for c, a, b in P:
        if out and t[a] - out[-1][1] < 0.6:
            out[-1][1] = t[b]; out[-1][2].append((c, t[a], t[b]))
        else:
            out.append([t[a], t[b], [(c, t[a], t[b])]])
    return out


def zero_mask(d):
    t, wm = d["t"], d["mode"] == "walk"
    nz = np.any(np.round(d["cmd"], 3) != 0, axis=1) & wm
    last = -1e9; ok = np.zeros(len(t), bool)
    for i in range(len(t)):
        if not wm[i] or nz[i] or (i > 0 and not wm[i - 1]):
            last = t[i]
        ok[i] = wm[i] and not nz[i] and t[i] - last > 1.5
    return ok


def main():
    fk = C.FK()
    out = {}
    print("bf-b4 log app1124-170742 is a different policy (bf-b4-full-3-5500) and is excluded.")
    for path in LOGS:
        name = os.path.basename(path).replace("duck_wired_log_", "").replace(".jsonl", "")
        d = load(path)
        t, mode, cmd = d["t"], d["mode"], np.round(d["cmd"], 3)
        wm = mode == "walk"; tl = C.tilt(d["gb"]); p, r = C.pr(d["gb"])
        dt = np.diff(t)
        walk_s = float(dt[wm[1:] & (dt < 0.1)].sum())
        P = C.presses(d)
        print(f"\n################ {name}: {clock(t[0])}..{clock(t[-1])}, rows {len(t)}, walk-mode {walk_s:.1f} s, "
              f"rows with steplook for_s {int(d['for_s'].sum())} ({'steplook script' if d['for_s'].mean() > 0.01 else 'phone/app'})")
        # ---- 1 inventory
        K = {}
        for c, a, b in P:
            K.setdefault(kind(c), []).append((c, t[b] - t[a] + 0.021, t[a]))
        zr = C.runs(t, wm & ~np.any(cmd != 0, axis=1), minrun=0.0)
        K["zero"] = [((0, 0, 0), t[b] - t[a] + 0.021, t[a]) for a, b in zr if t[b] - t[a] > 0.1]
        print("1 INVENTORY (kind: n, total s, median s, max s; distinct commands)")
        for k in ("fwd", "back", "turnL", "turnR", "combined", "zero"):
            L = K.get(k, [])
            if not L:
                print(f"  {k}: 0"); continue
            du = np.array([x[1] for x in L])
            cs = sorted(set(x[0] for x in L))
            print(f"  {k}: n {len(L)}, {du.sum():.1f} s, median {np.median(du):.2f}, max {du.max():.2f} | cmds {cs[:8]}{' ...' if len(cs) > 8 else ''}")
        modes = []
        for i in range(len(t)):
            if not modes or modes[-1][0] != mode[i]:
                modes.append([mode[i], t[i], t[i]])
            modes[-1][2] = t[i]
        print("  mode segments: " + "; ".join(f"{m} {clock(a)} {b - a:.1f}s" for m, a, b in modes))
        bl = bouts(d, P)
        print("  walk bouts (nonzero commands joined over < 0.6 s zero gaps): n %d, durations s %s" %
              (len(bl), [round(b - a, 1) for a, b, _ in bl]))
        # ---- 2 events
        ev = []
        for a, b in C.runs(t, (tl > 30) & wm, minrun=0.0):
            ev.append(("fall tilt>30", a))
        for i in range(1, len(t)):
            if mode[i - 1] == "walk" and mode[i] != "walk" and d["cmode"][i] == "walk":
                if not any(abs(t[i] - t[j]) < 2 for _, j in ev):
                    ev.append((f"self stop walk->{mode[i]}", i))
        ev.sort(key=lambda x: x[1])
        print(f"2 EVENTS: {len(ev)}")
        zm = zero_mask(d)
        for lab, i in ev:
            te = t[i]
            pre = [(c, round(t[a] - te, 1), round(t[b] - t[a] + 0.021, 2)) for c, a, b in P if t[b] >= te - 15 and t[a] <= te]
            bo = [x for x in bl if x[0] <= te + 0.05 and x[1] >= te - 0.6]
            bstart = bo[0][0] if bo else np.nan
            # last walk-mode entry
            j = i
            while j > 0 and mode[j - 1] == "walk": j -= 1
            # pitch / roll at the first row over 30 (or the stop row)
            ii = i
            print(f"  {lab} at {clock(te)} (log t {te - t[0]:.1f}) | walking continuously {te - bstart:.1f} s, walk mode for "
                  f"{te - t[j]:.1f} s | gravity pitch {p[ii]:+.1f} roll {r[ii]:+.1f} tilt {tl[ii]:.1f}")
            print(f"     presses in last 15 s (cmd, start rel s, dur): {pre}")
            print("     pitch at -3,-2,-1,-0.5,0 s: " + ", ".join(f"{at(t, p, te + x, 0.1):+.1f}" for x in (-3, -2, -1, -0.5, 0)) +
                  " | roll: " + ", ".join(f"{at(t, r, te + x, 0.1):+.1f}" for x in (-3, -2, -1, -0.5, 0)))
            k3 = np.where((t >= te - 3) & (t < te))[0]
            ke = np.where((t >= bstart) & (t < te - 3))[0] if np.isfinite(bstart) else np.array([], int)
            print(f"     jumps/s last 3 s {C.jumps(d['act'][k3], t[k3]):.2f} vs earlier in bout {C.jumps(d['act'][ke], t[ke]) if len(ke) > 20 else float('nan'):.2f} "
                  f"({(t[ke[-1]] - t[ke[0]]) if len(ke) > 1 else 0:.1f} s)")
            chg = [round(t[a] - te, 2) for c, a, b in P if te - 1 <= t[a] <= te] + \
                  [round(t[b] - te, 2) for c, a, b in P if te - 1 <= t[b] < te - 0.03]
            k6 = np.where((t >= te - 3) & (t <= te + 0.5))[0]
            gap = max(np.nanmax(d["loop"][k6]) if len(k6) else 0, (np.diff(t[k6]).max() * 1000) if len(k6) > 1 else 0)
            print(f"     command change in last 1 s at {chg} | max loop_ms / row gap -3..+0.5 s {gap:.0f} ms | "
                  f"battery_dv {at(t, d['bat'], te - 1, 1):.0f} servo_v {at(t, d['sv'], te - 1, 1):.2f}")
        # ---- pitch over long presses
        print("2b PITCH INTO PRESSES >= 3 s (deg at 1, 3, 5, 10 s; pitch +nose down; zero-cmd mean shown first)")
        print(f"  zero-command walk rows: pitch mean {np.mean(p[zm]):+.1f} sd {np.std(p[zm]):.1f}, roll mean {np.mean(r[zm]):+.1f}" if zm.any() else "  no zero rows")
        for c, a, b in P:
            T_ = t[b] - t[a]
            if T_ < 3: continue
            print(f"  {kind(c)} {c} dur {T_:.1f} at {clock(t[a])}: pitch " + ", ".join(
                f"{x}s {at(t, p, t[a] + x):+.1f}" for x in (1, 3, 5, 10, 15, 20) if x < T_) +
                f" | roll " + ", ".join(f"{at(t, r, t[a] + x):+.1f}" for x in (1, 3, 5, 10) if x < T_))
        # ---- 3 backward
        print("3 BACKWARD PRESSES")
        zk = np.where(zm)[0]
        za = d["act"][zk]; zmean = np.nanmean(za, axis=0) if len(zk) else np.full(14, np.nan)
        zsd = np.nanstd(za, axis=0) if len(zk) else np.full(14, np.nan)
        if len(zk) > 50:
            zz = C.runs(t, zm, minrun=0.0); zz = [x for x in zz if t[x[1]] - t[x[0]] > 2]
            if zz:
                g0 = C.gait(d, fk, t[zz[0][0]], t[zz[0][1]])
                print(f"  zero ref (first zero run {t[zz[0][1]] - t[zz[0][0]]:.1f} s): swings/s/foot {g0['sw_per_s_foot']:.2f} "
                      f"odo {g0['odo_v']:+.3f} m/s; leg action sd mean {np.nanmean(zsd[:10]):.3f}")
        for c, a, b in P:
            if kind(c) != "back": continue
            ta, tb = t[a], t[b]
            k = np.where((t >= ta) & (t <= tb))[0]
            g = C.gait(d, fk, ta, tb)
            st = C.steady(d, k)
            A_ = d["act"][k]
            dm = np.nanmean(A_, axis=0) - zmean
            print(f"  {c} dur {tb - ta:.2f} at {clock(ta)}: odo {g['odo_m'] * 100:+.1f} cm ({g['odo_v']:+.3f} m/s), swings/s/foot "
                  f"{g['sw_per_s_foot']:.2f}, step len mm {np.mean(g['step_len']) if g['step_len'] else float('nan'):+.1f}, pitch mean {st['pitch_mean']:+.1f} "
                  f"sd {st['pitch_sd']:.1f}, peak tilt {st['tilt_peak']:.1f}, jumps/s {st['jumps']:.2f}, yaw {st['yaw_rate_mean']:+.1f} deg/s")
            print(f"     action vs zero: mean shift rad (legs, names R ankle,knee,hip_p,hip_r,hip_y,L ...) "
                  f"{np.round(dm[:10], 3).tolist()}, |shift| max {np.nanmax(np.abs(dm[:10])):.3f}; leg action sd "
                  f"{np.nanmean(np.nanstd(A_, axis=0)[:10]):.3f} vs zero {np.nanmean(zsd[:10]):.3f}")
            if len(k) > 40:
                h = len(k) // 2
                g1 = C.gait(d, fk, ta, t[k[h]]); g2 = C.gait(d, fk, t[k[h]], tb)
                print(f"     halves: odo {g1['odo_v']:+.3f} / {g2['odo_v']:+.3f} m/s, swings/s/foot {g1['sw_per_s_foot']:.2f} / {g2['sw_per_s_foot']:.2f}")
        # ---- 4 long forward
        print("4 FORWARD PRESSES >= 3 s (per 2 s bin: odo m/s, pitch, jumps/s, yaw deg/s)")
        for c, a, b in P:
            if kind(c) != "fwd" or t[b] - t[a] < 3: continue
            ta, tb = t[a], t[b]
            fell = any(ta <= t[i] <= tb + 1.0 for _, i in ev)
            rows = []
            x = ta
            while x + 1.0 <= tb:
                xe = min(x + 2, tb)
                k = np.where((t >= x) & (t <= xe))[0]
                g = C.gait(d, fk, x, xe); st = C.steady(d, k)
                rows.append(f"[{x - ta:.0f}-{xe - ta:.0f}s {g['odo_v']:+.3f} {st['pitch_mean']:+.1f} {st['jumps']:.1f} {st['yaw_rate_mean']:+.1f}]")
                x = xe
            print(f"  {c} dur {tb - ta:.1f} at {clock(ta)} {'ENDS IN EVENT' if fell else 'no event'}: " + " ".join(rows))
        # ---- 5 turns
        print("5 TURN-IN-PLACE PRESSES (whole press)")
        for c, a, b in P:
            if kind(c) not in ("turnL", "turnR"): continue
            vt = c[2]; ta, tb = t[a], t[b]
            if tb - ta < 0.8: continue
            k = np.where((t >= ta) & (t <= tb))[0]; tt = t[k]; sg = np.sign(vt); cm = abs(vt)
            w = C.wz_world(d, k) * sg; ws = C.centre(tt, w, 0.1)
            stl = [(p_, q_) for p_, q_ in C.runs(tt, ws < 0.25 * cm, minrun=0.0) if tt[q_] - tt[p_] + 0.021 >= 0.25]
            ks = k[tt - ta >= 0.5] if (tt - ta >= 0.5).any() else k
            w2 = C.wz_world(d, ks) * sg
            print(f"  vt {vt:+.2f} dur {tb - ta:.1f} at {clock(ta)}: share {w.mean() / cm:.2f} (after 0.5 s {w2.mean() / cm:.2f}), "
                  f"yaw-rate sd {(d['gyro'][k][:, 2] * sg).std():.2f} rad/s, stalls >= 0.25 s {len(stl)} "
                  f"({sum(tt[q_] - tt[p_] + 0.021 for p_, q_ in stl):.2f} s), peak tilt {tl[k].max():.1f}, jumps/s {C.jumps(d['act'][k], tt):.2f}")
        # ---- combined
        print("6 COMBINED PRESSES >= 1 s (cmd, dur, odo m/s, yaw rate share of vt, peak tilt)")
        for c, a, b in P:
            if kind(c) != "combined" or t[b] - t[a] < 1: continue
            k = np.where((t >= t[a]) & (t <= t[b]))[0]
            g = C.gait(d, fk, t[a], t[b]); w = C.wz_world(d, k)
            print(f"  {c} dur {t[b] - t[a]:.1f} at {clock(t[a])}: odo {g['odo_v']:+.3f}, yaw share {w.mean() / c[2] if c[2] else float('nan'):.2f}, peak tilt {tl[k].max():.1f}")
        out[name] = dict(walk_s=walk_s, events=len(ev))
    json.dump(out, open(os.path.join(HERE, "robot_test_evening.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
