"""One step measure and one turn measure, computed the same way on every policy's robot logs. MacBook, read-only.
Usage: ~/.venvs/microduck-dyn/bin/python walk_measures.py CACHE_DIR OUT.json > walk_measures.txt
Caches come from load_logs.py (same folder).

Presses: walk mode, same command (vx, vy, vtheta) on consecutive rows <= 0.1 s apart (feel.py / backing.py rule).
A press ends early 0.5 s before the first row with tilt > 30 deg (fall cut). First 1.0 s of each press dropped;
presses whose kept window is < 1.0 s (press < 2 s) are dropped.
Straight: vx 0.25, vy 0, vtheta 0. Turn in place: vx 0, vy 0, |vtheta| = 0.5 (the only turn press value in these logs).

Foot kinematics: robot_groundcontact.xml (joint axes and link lengths; same leg chain in every model variant; masses
are irrelevant to kinematics). Joint angles q (servo-ID order 1..14) set on the named joints, trunk at identity;
site left_foot / right_foot position minus trunk_base origin in the trunk frame, then rotated by the tilt that takes
the logged gravity gb to (0, 0, -1) (odo2.py rot_from without yaw). x = forward (head side), z = up.

Swing detector (per foot, that leg's own joints only): lift(t) = z(t) - rolling 10th percentile of z over a centred
1.0 s window. A swing is a run of rows with lift > H (H = 4 mm nominal) lasting >= 60 ms; runs separated by < 60 ms are
merged. Lift-off = first row of the run, touchdown = last row. Step length = x(touchdown) - x(lift-off), foot
relative to trunk. Robustness: H x 0.7 and H x 1.3.

Turn: yaw rate about world up = -gyro_body . gb_unit (odo2.py), deg/s, centred 0.2 s moving mean, signed so +
is the commanded direction. Pause = run of rows with rate < 0.25 x press-mean rate lasting >= one gait cycle
(1 / swings-per-second-per-foot of that policy from the straight presses)."""
import json
import os
import sys

import mujoco
import numpy as np

SIM = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
XML = os.path.join(SIM, "microduck_rl", "src", "mjlab_microduck", "robot", "microduck", "robot_groundcontact.xml")
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
POL = ["walk61", "walk61_650pack", "walk61_1122", "b2", "a1", "a2", "b1", "s3_wh2"]
H0 = 0.004
MINRUN = 0.06


def load(cache, g):
    out = []
    for f in sorted(os.listdir(cache)):
        if f.startswith(g + "__") and f.endswith(".npz"):
            out.append((f, dict(np.load(os.path.join(cache, f)))))
    return out


def tilt(gb):
    n = np.linalg.norm(gb, axis=1)
    return np.degrees(np.arccos(np.clip(-gb[:, 2] / n, -1, 1)))


def presses(d):
    t, mode, cmd = d["t"], d["mode"], np.round(d["cmd"], 3)
    tl = tilt(d["gb"])
    out, cur = [], None
    for i in range(len(t)):
        if mode[i] != "walk" or np.any(np.isnan(cmd[i])) or not np.any(cmd[i] != 0):
            if cur: out.append(cur); cur = None
            continue
        if cur and t[i] - t[cur[1]] <= 0.1 and np.array_equal(cmd[i], cmd[cur[0]]):
            cur[1] = i
        else:
            if cur: out.append(cur)
            cur = [i, i]
    if cur: out.append(cur)
    res = []
    for a, b in out:
        bad = np.where(tl[a:b + 1] > 30)[0]
        tend = t[b] if not len(bad) else t[a + bad[0]] - 0.5
        k = np.where((t >= t[a] + 1.0) & (t <= tend))[0]
        k = k[(k >= a) & (k <= b)]
        if len(k) < 2 or t[k[-1]] - t[k[0]] < 1.0:
            continue
        res.append((tuple(cmd[a]), k))
    return res


class FK:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(XML); self.d = mujoco.MjData(self.m)
        self.qa = np.array([self.m.jnt_qposadr[self.m.joint(n).id] for n in NAMES])
        self.tb = self.m.body("trunk_base").id
        self.fs = [self.m.site("left_foot").id, self.m.site("right_foot").id]

    def feet(self, Q, GB):
        m, d = self.m, self.d
        out = np.zeros((len(Q), 2, 3))
        for i, (q, gb) in enumerate(zip(Q, GB)):
            d.qpos[:] = 0; d.qpos[3] = 1.0; d.qpos[self.qa] = q
            mujoco.mj_kinematics(m, d)
            Rt = d.xmat[self.tb].reshape(3, 3)
            g = gb / np.linalg.norm(gb); tz = np.array([0, 0, -1.0])
            ax = np.cross(g, tz); s = np.linalg.norm(ax); c = g @ tz
            if s < 1e-9:
                Rg = np.eye(3)
            else:
                ax /= s; K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                Rg = np.eye(3) + s * K + (1 - c) * K @ K
            for j, sid in enumerate(self.fs):
                out[i, j] = Rg @ (Rt.T @ (d.site_xpos[sid] - d.xpos[self.tb]))
        return out


def roll_pct(t, z, half=0.5, p=10):
    lo = np.searchsorted(t, t - half); hi = np.searchsorted(t, t + half, side="right")
    return np.array([np.percentile(z[a:b], p) for a, b in zip(lo, hi)])


def runs(t, mask, minrun=MINRUN):
    """Contiguous True runs; runs whose gap is < minrun are merged; runs shorter than minrun are dropped."""
    idx = np.where(mask)[0]
    if not len(idx): return []
    seg, s, p = [], idx[0], idx[0]
    for i in idx[1:]:
        if i == p + 1 or (minrun > 0 and t[i] - t[p] < minrun):
            p = i; continue
        seg.append((s, p)); s = p = i
    seg.append((s, p))
    return [(a, b) for a, b in seg if t[b] - t[a] >= minrun]


def swings(t, P, H):
    """P: (n, 3) one foot. Returns list of (i_lift, i_td)."""
    z = P[:, 2]
    lift = z - roll_pct(t, z)
    return runs(t, lift > H)


def straight(pol, fk, H_list):
    res = {H: dict(n=[0, 0], dur=[[], []], L=[[], []], secs=0.0) for H in H_list}
    hip = []
    for f, d in pol:
        for c, k in presses(d):
            if not np.allclose(c, (0.25, 0, 0)):
                continue
            t = d["t"][k]; P = fk.feet(d["q"][k], d["gb"][k]); T = t[-1] - t[0]
            hip.append(np.degrees(d["q"][k][:, [9, 4]]))
            for H in H_list:
                r = res[H]; r["secs"] += T; n0 = sum(r["n"])
                for j in (0, 1):
                    for a, b in swings(t, P[:, j], H):
                        if a == 0 or b == len(t) - 1:   # cut by the window edge: count for rate, skip shape
                            r["n"][j] += 0.5; continue
                        r["n"][j] += 1; r["dur"][j].append(t[b] - t[a]); r["L"][j].append((P[b, j, 0] - P[a, j, 0]) * 1000)
                if T >= 2.0:
                    r.setdefault("pp", []).append((sum(r["n"]) - n0) / 2 / T)
    out = {}
    for H, r in res.items():
        s = r["secs"]
        if s == 0:
            out[H] = None; continue
        rate = [r["n"][j] / s for j in (0, 1)]
        dur = [float(np.mean(r["dur"][j])) if r["dur"][j] else np.nan for j in (0, 1)]
        L = [float(np.mean(r["L"][j])) if r["L"][j] else np.nan for j in (0, 1)]
        out[H] = dict(secs=s, rate_L=rate[0], rate_R=rate[1], dur_L=dur[0], dur_R=dur[1], len_L=L[0], len_R=L[1],
                      len_sd_L=float(np.std(r["L"][0])) if r["L"][0] else np.nan,
                      len_sd_R=float(np.std(r["L"][1])) if r["L"][1] else np.nan,
                      press_rate=[float(x) for x in r.get("pp", [])])
    H = np.vstack(hip) if hip else np.zeros((0, 2))
    return out, (float(H[:, 0].mean()), float(H[:, 1].mean()), len(H)) if len(H) else None


def turns(pol, cycle):
    res = {+1: dict(secs=0.0, rate=[], low=[], pauses=[]), -1: dict(secs=0.0, rate=[], low=[], pauses=[])}
    for f, d in pol:
        for c, k in presses(d):
            if not (c[0] == 0 and c[1] == 0 and abs(abs(c[2]) - 0.5) < 0.01):
                continue
            sg = int(np.sign(c[2])); t = d["t"][k]
            gb = d["gb"][k]; g = gb / np.linalg.norm(gb, axis=1)[:, None]
            w = np.degrees(-np.sum(d["gyro"][k] * g, axis=1)) * sg
            lo = np.searchsorted(t, t - 0.1); hi = np.searchsorted(t, t + 0.1, side="right")
            cs = np.concatenate([[0], np.cumsum(w)]); ws = (cs[hi] - cs[lo]) / (hi - lo)
            T = t[-1] - t[0]; mean = float(np.mean(ws))
            r = res[sg]; r["secs"] += T; r["rate"].append((mean, T))
            low = ws < 0.25 * mean
            r["low"].append((float(np.mean(low)), T))
            for a, b in runs(t, low, minrun=0.0):
                if t[b] - t[a] + 0.021 >= cycle:
                    r["pauses"].append(t[b] - t[a] + 0.021)
    out = {}
    for sg, r in res.items():
        if r["secs"] == 0:
            out[sg] = None; continue
        wsum = sum(T for _, T in r["rate"])
        out[sg] = dict(secs=r["secs"], presses=len(r["rate"]), rate=sum(m * T for m, T in r["rate"]) / wsum,
                       low_share=sum(m * T for m, T in r["low"]) / wsum, n_pause=len(r["pauses"]),
                       pause_per_10s=len(r["pauses"]) / r["secs"] * 10,
                       pause_mean=float(np.mean(r["pauses"])) if r["pauses"] else 0.0)
    return out


def main():
    cache, outp = sys.argv[1], sys.argv[2]
    fk = FK()
    Hs = [round(H0 * f, 5) for f in (0.7, 1.0, 1.3)]
    R = {}
    for g in POL + ["b2_full"]:
        pol = load(cache, g)
        if not pol:
            print("no cache", g); continue
        st, hy = straight(pol, fk, Hs)
        R[g] = dict(files=[f for f, _ in pol], straight={str(k): v for k, v in st.items()}, hipyaw=hy)
        if g == "b2_full":
            continue
        n = st[Hs[1]]
        cyc = 2.0 / (n["rate_L"] + n["rate_R"]) if n and n["rate_L"] + n["rate_R"] > 0 else 0.3
        R[g]["cycle"] = cyc
        R[g]["turn"] = {str(k): v for k, v in turns(pol, cyc).items()}
    json.dump(R, open(outp, "w"), indent=1, default=float)
    f = lambda v, p=2: "nan" if v is None or (isinstance(v, float) and np.isnan(v)) else f"{v:.{p}f}"
    print(f"STEPS straight vx0.25 (H = {Hs}; per foot L/R)")
    for g in POL:
        if g not in R: continue
        for H in Hs:
            s = R[g]["straight"][str(H)]
            if not s: print(f"  {g:15s} H {H*1000:.1f}mm no data"); continue
            print(f"  {g:15s} H {H*1000:.1f}mm secs {s['secs']:6.1f} swings/s L {f(s['rate_L'])} R {f(s['rate_R'])} "
                  f"dur ms L {f(s['dur_L']*1000,0)} R {f(s['dur_R']*1000,0)} len mm L {f(s['len_L'],1)} R {f(s['len_R'],1)} "
                  f"(sd {f(s['len_sd_L'],1)}/{f(s['len_sd_R'],1)}) | per-press swings/s/foot (windows >= 2 s) n "
                  f"{len(s['press_rate'])} range {f(min(s['press_rate']) if s['press_rate'] else None)}.."
                  f"{f(max(s['press_rate']) if s['press_rate'] else None)}")
    print("TURNS in place |vtheta| 0.5 (+ = left)")
    for g in POL:
        if g not in R: continue
        for sg in ("1", "-1"):
            s = R[g]["turn"][sg]
            if not s: print(f"  {g:15s} dir {sg:>2s} no data"); continue
            print(f"  {g:15s} dir {sg:>2s} secs {s['secs']:6.1f} n {s['presses']:2d} rate {f(s['rate'],1)} deg/s low-share "
                  f"{f(s['low_share'])} pauses>=cycle({f(R[g]['cycle'],3)}s) n {s['n_pause']} per10s {f(s['pause_per_10s'],1)} "
                  f"mean {f(s['pause_mean'],2)}s")
    print("HIP YAW straight (deg, L = q[9], R = q[4], rows):")
    for g in POL + ["b2_full"]:
        if g in R and R[g]["hipyaw"]:
            L, Rr, n = R[g]["hipyaw"]; print(f"  {g:15s} L {L:+.1f} R {Rr:+.1f} n {n}")


if __name__ == "__main__":
    main()
