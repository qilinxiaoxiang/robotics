"""Stage T1 exam: compact per-seed summary of one exam run, so t1_compare.py never reads tick logs.

    python t1_summary.py --cells <OUT>/cells/<run> --stretches y4/out/stretches.json --stretches y4/long/stretches.json \
        --out <OUT>/t1_summary.json [--workers 8]

Runs on the instance after the cells (t1_exam.sh), and once on this MacBook over the parent's fetched bw-y4-aws-3
cells to give rcn030's Y4 numbers. Per cell and seed:
- from cell.json (always; y4_cell measured it on the full tick log): falls and the back presses (y4_metrics.measure:
  swings_per_s_foot, odo_v, true_v, cut_by_fall);
- from the tick log (.jsonl or .jsonl.gz), only when it reaches the seed's own fall or the run end (the check of
  settle/settle_after_release.py, which found truncated local copies): the releases of settle_after_release.analyse
  (sw_win = swings 1..5 s after the release, jumps_s = action jumps per s 0..5 s after, pre.jumps_s = the last <= 2 s
  of the held press, scored = zero stretch >= 1.0 s), forward presses with the y4_metrics back-press window and
  measures (compare.gait odo_v, compare.jumps), and turn-in-place presses with evening.py's share (mean yaw rate about
  world up, compare.wz_world, over the whole press divided by the command; presses >= 0.8 s).
Seeds whose tick log is missing or cut short keep ticks=false; the compare then leaves that cell-seed out on both sides.
"""
import argparse
import glob
import gzip
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "settle"))
# compare.py: beside this file on the instance (y4/compare.py), in ../michael-compare-20261124 on this MacBook
sys.path.append(os.path.join(os.path.dirname(HERE), "michael-compare-20261124"))
import settle_after_release as S  # noqa: E402  (sets Y4_FK_XML's default before y4_metrics loads)
import y4_metrics as Y  # noqa: E402
C = Y.C
STAND_S, TAIL_S = 6.0, 0.5


def stream(path, lo, hi):
    op = gzip.open if path.endswith(".gz") else open
    out = []
    with op(path, "rb") as f:
        for raw in f:
            if b'"q"' not in raw:
                continue
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            t = r.get("t")
            if t is None or not (lo - 1e-6 <= t <= hi + 1e-6):
                continue
            out.append(S.slim(r, False))
    out.sort(key=lambda r: r["t"])
    return out


def press_rows(d, falls):
    t = d["t"]
    t_end = falls[0]["t_s"] if falls else (t[-1] if len(t) else 0.0)
    fwd, turn = [], []
    for c, a, b in C.presses(d):
        ta, tb = float(t[a]), float(t[b])
        k = Y.kind(c)
        cut = bool(falls and tb >= t_end - 0.05)
        if k == "fwd" and tb - ta > 0.3:
            kk = np.where((t >= ta) & (t <= tb))[0]
            g = C.gait(d, Y.fk(), ta, tb)
            fwd.append(dict(cmd=list(c), start_s=Y.r3(ta, 2), dur_s=Y.r3(tb - ta + 0.02, 2), cut_by_fall=cut,
                            jumps_s=Y.r3(C.jumps(d["act"][kk], t[kk]), 3), odo_v=Y.r3(g["odo_v"], 4)))
        if k in ("turnL", "turnR") and tb - ta >= 0.8:
            kk = np.where((t >= ta) & (t <= tb))[0]
            vt = c[2]
            w = C.wz_world(d, kk) * np.sign(vt)
            turn.append(dict(cmd=list(c), start_s=Y.r3(ta, 2), dur_s=Y.r3(tb - ta + 0.02, 2), cut_by_fall=cut,
                             share=Y.r3(float(w.mean() / abs(vt)), 3)))
    return fwd, turn


def one(job):
    name, seed, span, replay_path, cs, tick = job
    m = cs.get("sim")
    falls = (m or {}).get("falls") or []
    row = dict(seed=seed, exit=cs.get("exit"), measured=m is not None,
               falls=[dict(t_s=f["t_s"], direction=f["direction"], held=f["held"],
                           s_since_release=f["s_since_release"]) for f in falls],
               back=[dict(cmd=p["cmd"], dur_s=p["dur_s"], cut_by_fall=p["cut_by_fall"],
                          swings_per_s_foot=p.get("swings_per_s_foot"), odo_v=p.get("odo_v"), true_v=p.get("true_v"))
                     for p in (m or {}).get("presses", []) if p["kind"] == "back" and "odo_v" in p],
               ticks=False)
    if m is None or tick is None:
        row["why_no_ticks"] = "not measured" if m is None else "no tick log"
        return name, row
    rows = stream(tick, STAND_S, STAND_S + span + TAIL_S)
    ff = falls[0]["t_s"] if falls else None
    need = STAND_S + (ff if ff is not None else span + TAIL_S) - 0.1
    last = rows[-1]["t"] if rows else -1
    if last < need:
        row["why_no_ticks"] = f"truncated: last t {last:.2f} < {need:.2f}"
        return name, row
    replay = json.load(open(replay_path))
    d = Y.frame(rows, STAND_S, S.cmd_at_fn(replay))
    del rows
    m2, rel = S.analyse(d, span)
    fwd, turn = press_rows(d, m2["falls"])
    keep = ("after", "start_s", "dur_s", "ends_in_fall", "scored", "sw_win", "jumps_s", "sw5")
    row.update(ticks=True, fwd=fwd, turn=turn,
               releases=[dict({k: r.get(k) for k in keep},
                              pre_jumps_s=(r.get("pre") or {}).get("jumps_s"),
                              pre_window_s=(r.get("pre") or {}).get("window_s")) for r in rel],
               falls_from_ticks=len(m2["falls"]))
    return name, row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cells", required=True, help="<OUT>/cells/<run>: one folder per cell with cell.json")
    ap.add_argument("--stretches", action="append", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--workers", type=int, default=1)
    a = ap.parse_args()
    st = {}
    for p in a.stretches:
        for c in json.load(open(p))["cells"]:
            st[c["cell"]] = (c, os.path.join(os.path.dirname(os.path.abspath(p)), c["replay"]))
    jobs = []
    found = []
    for cp in sorted(glob.glob(os.path.join(a.cells, "*", "cell.json"))):
        cj = json.load(open(cp))
        name = cj["cell"]
        if name not in st:
            continue
        found.append(name)
        od = os.path.dirname(cp)
        for cs in cj["seeds"]:
            s = cs["seed"]
            tick = next((p for p in (os.path.join(od, f"seed{s}.ticks.jsonl.gz"), os.path.join(od, f"seed{s}.ticks.jsonl"))
                         if os.path.exists(p)), None)
            jobs.append((name, s, float(st[name][0]["span_s"]), st[name][1], cs, tick))
    out = {n: dict(span_s=st[n][0]["span_s"], log=st[n][0]["log"], seeds={}) for n in found}
    with ProcessPoolExecutor(max(1, a.workers)) as ex:
        for name, row in ex.map(one, jobs):
            out[name]["seeds"][str(row["seed"])] = row
            print(name, "seed", row["seed"], "ticks", row["ticks"], row.get("why_no_ticks", ""), flush=True)
    Y.dump(a.out, dict(cells_dir=os.path.abspath(a.cells), cells=out))
    print(f"wrote {a.out}: {len(found)} cells, {len(jobs)} seeds, "
          f"{sum(r['ticks'] for c in out.values() for r in c['seeds'].values())} with usable tick logs")


if __name__ == "__main__":
    main()
