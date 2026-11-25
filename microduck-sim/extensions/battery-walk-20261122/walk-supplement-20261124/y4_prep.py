"""Stage Y4 inputs: split the evening robot logs of 2026-11-24 into walk-mode stretches, write one command replay per
stretch and the robot's own measures (y4_metrics.measure), and check the replayed command against the logged one.

    python y4_prep.py --logs DIR --out DIR          (Mac mini; reads whole logs, writes stretches.json)

A stretch runs from the first walk-mode row to the last one before the mode leaves walk (a fall's tilt stop or the
phone's stop), at least 0.5 s long (the 0.0 s walk blips at 17:20:27 are the tilt stop re-firing, not walking).
The replay is scorecard-20261109/scorecard.py replay_of applied to the stretch: [[s from the stretch start, cmd]] at
every change of the logged control-file command. brain_sim_check drops "for_s" from each command; walk_wired.py
(cmu/mac/walk_wired.py 1121-1129) turns an expired for_s command into {"mode": "walk", 0, 0, 0}, writes it to the
control file and logs it as the next row's cmd, so the expiry is itself a change in the replay. The check below
rebuilds the command in force at every logged row from the replay and counts mismatches (must be 0), and lists the
for_s runs: a run longer than its for_s means the sender rewrote it (the app re-sends while a key is held).
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import y4_metrics as Y  # noqa: E402

LOGS = (("1718", "app1124-171856"), ("1713", "steprcn030-1124-171337"), ("1701", "steprcn030-1124-170111"))
MIN_STRETCH_S = 0.5


def rows_of(path):
    out = []
    with open(path, "rb") as f:
        for raw in f:
            if b'"q"' not in raw[:8]:
                continue
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            if r.get("t") is None:
                continue
            out.append(r)
    out.sort(key=lambda r: r["t"])
    return out


def replay_of(rows, t_from, t_to):
    """scorecard-20261109/scorecard.py replay_of: [[s, cmd]] for every change of the logged command in the window."""
    out, prev = [], None
    for r in rows:
        if not (t_from <= r["t"] < t_to) or not r.get("cmd"):
            continue
        key = json.dumps(r["cmd"], sort_keys=True)
        if key != prev:
            out.append([round(r["t"] - t_from, 3), r["cmd"]])
            prev = key
    return out


def strip(c):
    return {k: v for k, v in (c or {}).items() if k != "for_s"}


def at(replay, ts):
    rc = None
    for rt, c in replay:
        if ts >= rt:
            rc = c
        else:
            break
    return rc


def check(rows, replay, t0):
    # + 0.5 ms: replay times are rounded to 1 ms (replay_of); the sim applies a change on the first 20 ms tick after it
    bad = sum(json.dumps(strip(at(replay, r["t"] - t0 + 0.0005)), sort_keys=True) != json.dumps(strip(r.get("cmd")), sort_keys=True)
              for r in rows if r.get("cmd"))
    runs, cur = [], None
    for r in rows:
        c = r.get("cmd") or {}
        key = json.dumps(c, sort_keys=True)
        if cur and cur[0] == key:
            cur[2] = r["t"]
        else:
            if cur:
                runs.append(cur + [json.loads(cur[0])])
            cur = [key, r["t"], r["t"]]
    if cur:
        runs.append(cur + [json.loads(cur[0])])
    fs = []
    for i, (key, a, b, c) in enumerate(runs):
        if c.get("for_s") is None:
            continue
        nxt = runs[i + 1][3] if i + 1 < len(runs) else None
        fs.append(dict(for_s=float(c["for_s"]), dur_s=round(b - a + 0.02, 2),
                       then_zero=bool(nxt and nxt.get("mode") == "walk" and not any(float(nxt.get(k) or 0) for k in
                                                                                  ("vx", "vy", "vtheta")))))
    return dict(rows_checked=sum(1 for r in rows if r.get("cmd")), mismatches=int(bad), for_s_runs=len(fs),
                for_s_runs_followed_by_zero=sum(x["then_zero"] for x in fs),
                for_s_runs_within_for_s_plus_0p1=sum(x["dur_s"] <= x["for_s"] + 0.1 for x in fs),
                longest_over_for_s=round(max((x["dur_s"] - x["for_s"] for x in fs), default=0.0), 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, "replays"), exist_ok=True)
    cells = []
    for tag, stem in LOGS:
        rows = rows_of(os.path.join(a.logs, f"duck_wired_log_{stem}.jsonl"))
        seg, cur = [], None
        for i, r in enumerate(rows):
            if r.get("mode") == "walk":
                if cur is None:
                    cur = [i, i]
                cur[1] = i
            elif cur is not None:
                seg.append(cur)
                cur = None
        if cur is not None:
            seg.append(cur)
        k = 0
        for i0, i1 in seg:
            ta, tb = rows[i0]["t"], rows[i1]["t"]
            if tb - ta < MIN_STRETCH_S:
                continue
            k += 1
            name = f"{tag}_s{k}"
            span = tb - ta + 0.02
            sr = rows[i0:i1 + 1]
            rp = replay_of(sr, ta, tb + 0.01)
            json.dump(rp, open(os.path.join(a.out, "replays", f"{name}.json"), "w"))
            d = Y.frame(sr, ta)
            m = Y.measure(d, span)
            m["back_0.2"], m["back_0.4"] = Y.back_summary(m, -0.2), Y.back_summary(m, -0.4)
            prev_mode = rows[i0 - 1].get("mode") if i0 > 0 else None
            cells.append(dict(cell=name, log=stem, start_clock=rows[i0].get("t"), span_s=round(span, 2),
                              entered_from=prev_mode, exit_to=rows[i1 + 1].get("mode") if i1 + 1 < len(rows) else None,
                              replay=f"replays/{name}.json", replay_changes=len(rp), cmd_check=check(sr, rp, ta),
                              robot=m))
            print(f"{name}: {span:.1f} s from {prev_mode}, {len(rp)} command changes, falls "
                  f"{[(f['t_s'], f['direction'], f['held'], f['s_since_release']) for f in m['falls']]}, "
                  f"cmd check {cells[-1]['cmd_check']}", flush=True)
    Y.dump(os.path.join(a.out, "stretches.json"), dict(min_stretch_s=MIN_STRETCH_S, cells=cells))


if __name__ == "__main__":
    main()
