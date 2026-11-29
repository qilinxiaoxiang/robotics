"""F16 check: the approach search's floor coverage and its decision on near-the-feet balls, committed code (git HEAD)
against the working tree, plus what the recorded e2ec frames allow to replay.

    ../../../../../microduck_rl/.venv/bin/python search_cover_check.py   (from this folder; writes search_cover_check.json
    and search_cover_robot.json next to it)

Coverage models: (1) test_approach's STAND legs with the head joints as read on 2026-11-28 (test_approach.read_1128),
(2) the same legs with the commands taken literally, (3) the robot's own stretches per commanded look, from
e2ec-diag/a1.jsonl and a2.jsonl (picture centre column bottom/top on the floor, rows 1.2 s or more into a look).
"""
import importlib.util
import json
import math
import os
import statistics
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = subprocess.run(["git", "rev-parse", "--show-toplevel"], cwd=HERE, capture_output=True, text=True).stdout.strip()
MAC = os.path.join(REPO, "microduck-sim/guide/firmware/mac")
sys.path.insert(0, MAC)
import approach as new  # noqa: E402
import duck_kin  # noqa: E402
import test_approach as T  # noqa: E402

TMP = tempfile.mkdtemp(prefix="search_cover_head_")   # the committed approach.py, outside the repository
head_src = subprocess.run(["git", "show", "HEAD:microduck-sim/guide/firmware/mac/approach.py"], cwd=REPO,
                          capture_output=True, text=True, check=True).stdout
head_path = os.path.join(TMP, "approach_head.py")
with open(head_path, "w") as f:
    f.write(head_src)
spec = importlib.util.spec_from_file_location("approach_head", head_path)
old = importlib.util.module_from_spec(spec)
spec.loader.exec_module(old)

KIN, W, H = T.KIN, T.W, T.H


def stretch(head, literal=False):
    if literal:
        q = dict(T.STAND, neck_pitch=head.get("neck_pitch", T.STAND["neck_pitch"]), head_pitch=head["head_pitch"])
    else:
        nk, hp = T.read_1128(head)
        q = dict(T.STAND, neck_pitch=nk, head_pitch=hp)
    xs = [p[0] for v in range(H - 1, -1, -1)
          for p in [KIN.pixel_to_ground(W / 2.0, v, q, duck_kin.UPRIGHT, W, H)] if p is not None and p[0] < 3.0]
    return [round(min(xs), 3), round(max(xs), 3)]


def coverage(scan, literal=False):
    looks = [dict(pose=p, stretch=stretch(p, literal)) for p in scan]
    gap, at = T.worst_gap([lk["stretch"] for lk in looks], T.TOE_LINE_X, 0.25)
    return dict(looks=looks, worst_gap_m=round(gap, 3), gap_from_m=None if at is None else round(at, 3))


def robot_stretches():
    out = {}
    for fn in ("a1.jsonl", "a2.jsonl"):
        rows = [json.loads(x) for x in open(os.path.join(HERE, "..", "e2ec-diag", fn))]
        segs, prev = [], None
        for r in rows:
            c = r.get("cmd") or {}
            h = c.get("head") or {}
            k = (h.get("neck_pitch"), h.get("head_pitch"), h.get("head_yaw") or 0.0, c.get("vtheta") or 0.0)
            if k != prev:
                segs.append([k, []])
                prev = k
            segs[-1][1].append(r)
        for k, rs in segs:
            if k[1] is None or k[2] != 0.0 or k[3] != 0.0:
                continue
            late = [r for r in rs if r["t"] - rs[0]["t"] >= 1.2 and r["foot"].get("bot") and r["foot"].get("top")]
            if len(late) < 3:
                continue
            key = f"neck {k[0]} head {k[1]}"
            out.setdefault(key, []).append(dict(run=fn, n=len(late), neck_read=statistics.median(r["np"] for r in late),
                                                head_read=statistics.median(r["hp"] for r in late),
                                                x_bottom=statistics.median(r["foot"]["bot"][0] for r in late),
                                                x_top=statistics.median(r["foot"]["top"][0] for r in late)))
    return out


def behaviour(mod, ball, honour_accept=False):
    duck = T.FakeDuck1128(ball)
    duck.head_pitch_max = 1.42
    duck.honour_accept = honour_accept
    ctl = mod.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    while ctl.phase not in ("done", "failed") and duck.t < 40:
        duck.advance()
        ctl.step()
    res = {k: v for k, v in ctl.result.items() if k in ("ok", "why", "x", "y", "bearing_deg")}
    return dict(ball=list(ball), honour_accept=honour_accept, result=res, t_s=round(duck.t, 2))


def replay_e2ec():
    """Frame-level replay of the recorded boxes (colour and learned, score >= YOLOE_CONF) through look()'s drop rule:
    committed `x < 0.03` against the new under_body, on the box's floor point pushed out by obj_radius (project()'s
    POS_EDGE rule; the diag holds the bottom-centre floor point, not the frame or the full leg joints)."""
    out = {}
    for fn in ("a1.jsonl", "a2.jsonl"):
        rows = [json.loads(x) for x in open(os.path.join(HERE, "..", "e2ec-diag", fn))]
        n = dict(rows=len(rows), boxes=0, below_h=0, old_drop=0, new_drop=0, kept_now_dropped_before=[],
                 dropped_now_kept_before=0)
        for r in rows:
            for b in (r.get("colour") or []) + (r.get("learned") or []):
                if b.get("floor") is None or b.get("s", 1.0) < new.YOLOE_CONF or not b.get("ok_min", True):
                    continue
                n["boxes"] += 1
                if not b.get("below_h"):
                    continue
                n["below_h"] += 1
                gx, gy = b["floor"]
                rr = math.hypot(gx, gy) or 1e-9
                p = (gx * (rr + 0.02) / rr, gy * (rr + 0.02) / rr)
                wm = 0.020 if b.get("wmm") is None else b["wmm"] / 1000.0   # learned boxes: no width kept, assume a ball's
                od = p[0] < 0.03
                nd = new.under_body(p) or (new.beside_feet(p) and not new.ball_box(b["box"], wm, 640, 360))
                n.setdefault("beside_by_position", 0)
                n["beside_by_position"] += new.beside_feet(p)
                n["old_drop"] += od
                n["new_drop"] += nd
                if od and not nd:
                    n["kept_now_dropped_before"].append(dict(t=r["t"], p=[round(p[0], 3), round(p[1], 3)],
                                                             head_cmd=(r.get("cmd") or {}).get("head")))
                n["dropped_now_kept_before"] += nd and not od
        out[fn] = n
    return out


def main():
    old_scan = old.SCAN
    res = dict(
        toe_line_x=T.TOE_LINE_X, ball_d=T.BALL_D, span=[T.TOE_LINE_X, 0.25],
        before=dict(read_1128=coverage(old_scan), literal=coverage(old_scan, literal=True)),
        after=dict(read_1128=coverage(new.SCAN), literal=coverage(new.SCAN, literal=True)),
        behaviour=dict(before=[behaviour(old, b) for b in ((0.10, 0.04), (0.13, -0.05), (0.02, 0.10))],
                       after=[behaviour(new, b) for b in ((0.10, 0.04), (0.13, -0.05), (0.02, 0.10))]
                       + [behaviour(new, b, honour_accept=True) for b in ((0.06, 0.04), (0.07, -0.045))]
                       + [behaviour(new, (0.025, 0.055))]),
        e2ec_rule_replay=replay_e2ec(),
        e2eb="traces/seepick_e2eb_a1.jsonl and _a2.jsonl hold phase events only (no boxes, joints or frames); the frames "
             "and brain logs are on the A7Z (~/duck-video, ~/duck-logs), so the e2eb search decisions cannot be replayed here",
    )
    with open(os.path.join(HERE, "search_cover_check.json"), "w") as f:
        json.dump(res, f, indent=1)
    with open(os.path.join(HERE, "search_cover_robot.json"), "w") as f:
        json.dump(dict(source="e2ec-diag/a1.jsonl, a2.jsonl (scan.py rows), standing, no turn, rows >= 1.2 s into a look",
                       looks=robot_stretches()), f, indent=1)
    for k in ("before", "after"):
        for m in ("read_1128", "literal"):
            c = res[k][m]
            print(k, m, [lk["stretch"] for lk in c["looks"]], "worst gap", c["worst_gap_m"], "from", c["gap_from_m"])
    for k in ("before", "after"):
        for b in res["behaviour"][k]:
            print(k, b["ball"], b["honour_accept"], b["result"])
    for fn, n in res["e2ec_rule_replay"].items():
        print(fn, {k: (v if not isinstance(v, list) else len(v)) for k, v in n.items()})


if __name__ == "__main__":
    main()
