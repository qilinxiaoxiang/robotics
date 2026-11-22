"""Stage Y2 (TRAIN-CONTRACT.json): does a slack USB lead with real stiffness, between the charger pack and a power bank
lying on the floor, hold walk61's right turn in place while its left turn stays normal, as on the robot 2026-11-21 20:12?

Run on the Mac mini from guide/firmware/mac:
  python lead_repro.py OUT MANIFEST BATCH
Rows go to OUT/rows_BATCH.jsonl, the summary to OUT/summary_BATCH.json and stdout, tick logs (robot-log format, for
odo2.py) to OUT/ticks/; OUT/STATUS is the heartbeat (RUNNING n/N, then DONE or FAILED).

Each cell is one lead setting; it runs a 7 s right turn and a 6 s left turn (vtheta -0.5 / +0.5, vx 0), then 2.5 s at
zero command. Batches:
  photo  the lead as it was on the robot (these cells decide): 1 m rubber lead; the layout of Shawn's photo (one loop,
         bank 0.45 m behind and left) at EI low / typical / high, memory 0.5 and 1, with more slack, and a plain bow
         with the bank behind or behind-left; the no-lead control; reported only: floor grip 0.6, supply 6.4 V and
         the backward-speed ranking check; eval seeds 0 to 4.
  sweep  the kill grid: bow layout, 8 bank bearings x 2 distances x lead 1, 2, 3 m x rubber and braided x EI low /
         typical / high; seed 0 only (screening; a cell that comes close is rerun on seeds 0 to 4 with `cells`).
  cells  rerun on seeds 0 to 4 the cells named in OUT/cells.json (a list of [name, lead dict]).

Per cell (medians over seeds): right and left turn in the commanded direction, deg; swing back to the left in the 2.5 s
after the right turn; world-x travel in the right turn; the lead's moment about the vertical on the trunk (+ = toward
left); the largest lead tension; how far the bank moved; contacts of the lead with the legs; falls.
slack = the bank moved under 1 cm and the lead tension stayed under 2.0 N (the bank slides at about 2.5 N).
reproduces = slack, no fall, right turn within 20 deg of its start, left turn at least 90 deg (the stage's pass line).
"""
import json
import os
import statistics
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

OUT, MAN, BATCH = sys.argv[1], sys.argv[2], sys.argv[3]
PY = os.path.expanduser("~/.venvs/microduck-dyn/bin/python")
TURN = {"R": ("-0.5", "7"), "L": ("0.5", "6")}
EI = {"rubber": (3e-4, 1e-3, 4e-3), "braided": (5e-4, 1.5e-3, 6e-3)}  # yardstick/lead-params-sources.md, range in use


def cells_photo():
    """The lead as it was on the robot: 1 m smooth rubber lead, bank behind or behind-left. These cells decide."""
    cells = [("none", None, [])]
    for ei in EI["rubber"]:
        for mem in (0.5, 1.0):
            cells.append((f"photo_rubber_ei{ei:g}_mem{mem:g}", dict(type="rubber", layout="photo", ei_nm2=ei, memory=mem), []))
    for ei in (1e-3, 4e-3):  # Shawn: during the stuck turns the bank was probably closer than in the photo
        cells.append((f"photo_rubber_ei{ei:g}_mem0.5_slack15", dict(type="rubber", layout="photo", ei_nm2=ei, memory=0.5, extra_slack_m=0.15), []))
        for bearing in (135, 180):
            cells.append((f"bow_rubber_ei{ei:g}_len1_d0.45_b{bearing}",
                          dict(type="rubber", layout="bow", ei_nm2=ei, length_m=1.0, bank_dist_m=0.45, bank_bearing_deg=bearing, memory=0.5), []))
    # Reported only, on the typical photo cell: a hard floor with less grip, the supply sag seen while turning (6.4 V),
    # and the ranking check (backward speed -0.2 freed the turn on the robot: trials F, G against A).
    base = dict(type="rubber", layout="photo", ei_nm2=1e-3, memory=0.5)
    cells.append(("sens_floor0.6_photo_rubber_ei0.001", base, ["--floor-mu", "0.6"]))
    cells.append(("sens_volt6.4_photo_rubber_ei0.001", base, ["--volt", "6.4"]))
    cells.append(("rank_back0.2_photo_rubber_ei0.001", base, ["--vx", "-0.2"]))
    cells.append(("rank_back0.2_none", None, ["--vx", "-0.2"]))
    return cells, range(5)


def cells_sweep():
    cells = []
    for kind in ("rubber", "braided"):
        for ei in EI[kind]:
            for length in (1.0, 2.0, 3.0):
                for frac in (0.45, 0.75):  # bank distance as a share of the lead: both leave the lead slack
                    for bearing in range(0, 360, 45):
                        d = dict(type=kind, layout="bow", ei_nm2=ei, length_m=length, bank_dist_m=round(frac * length, 3),
                                 bank_bearing_deg=bearing, memory=0.5)
                        cells.append((f"bow_{kind}_ei{ei:g}_len{length:g}_d{frac:g}_b{bearing}", d, []))
    return cells, range(1)


def cells_named():
    return [(c[0], c[1], c[2] if len(c) > 2 else []) for c in json.load(open(os.path.join(OUT, "cells.json")))], range(5)


def cells_smoke():
    """Two cells, seed 0: does the control still turn as before, and does the lead start without penetrations?"""
    return [c for c in cells_photo()[0] if c[0] in ("none", "photo_rubber_ei0.001_mem0.5")], range(1)


CELLS, SEEDS = {"smoke": cells_smoke, "photo": cells_photo, "sweep": cells_sweep, "cells": cells_named}[BATCH]()
CASES = [(n, d, x, k, s) for n, d, x in CELLS for s in SEEDS for k in ("R", "L")]
os.makedirs(os.path.join(OUT, "ticks"), exist_ok=True)


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def run(case):
    name, lead, extra, k, s = case
    vth, secs = TURN[k]
    cmd = [PY, "brain_sim_check.py", "--model", "asbuilt", "--manifest", MAN, "--historical-model",
           "charger pack refitted 2026-11-21, stage Y2 lead reproduction", "--volt", "7.15", "--drop", "0.036",
           "--after-walk", "2.5", "--seed", str(s), "--vx", "0", "--vtheta", vth, "--walk-s", secs,
           "--tick-log", os.path.join(OUT, "ticks", f"{name}_{k}_s{s}.jsonl")] + list(extra)
    if lead is not None:
        # rest_curv 0: the model bends its built-in curve about each segment's own z axis, whose direction comes from
        # the layout code, not from the real lead; a one-sided curl would bias left against right (code review 11-21).
        lead = dict(dict(rest_curv=0), **lead)
        cmd += ["--lead", ",".join(f"{a}={b}" for a, b in lead.items())]
    row = dict(cell=name, dir=k, seed=s)
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
    except subprocess.TimeoutExpired:
        row["err"] = "timeout 900 s"
        return row
    row["rc"] = r.returncode
    try:
        j = json.loads([x for x in r.stdout.splitlines() if x.startswith("{")][-1])
        sign = 1.0 if k == "L" else -1.0
        row.update(turn=round(sign * j["yaw_walk_deg"], 1), back_left=round(wrap(j["yaw_deg"] - j["yaw_walk_deg"]), 1),
                   fell=j["fell_at"], tilt=j["max_tilt"], dist_x=j["dist_x"], path_m=j["path_m"], turn_in=j["turn_mean"])
        if lead is not None:
            ls = j["lead"]
            row.update(tension_max=ls["lead_tension_max"], mz_mean=ls["lead_moment_z_mean"], mz_peak=ls["lead_moment_z_peak"],
                       bank_moved=ls["bank_moved_m"], leg_contacts=ls["lead_leg_contacts"], start=ls["start"])
    except (IndexError, ValueError, KeyError, TypeError) as e:
        row["err"] = f"{type(e).__name__}: {e} | " + (r.stderr or r.stdout)[-400:]
    return row


def status(text):
    open(os.path.join(OUT, "STATUS"), "w").write(text + "\n")


def med(rows, key):
    v = [r[key] for r in rows if r.get(key) is not None]
    return round(statistics.median(v), 4) if v else None


def main():
    t0 = time.time()
    rows = []
    status(f"RUNNING 0/{len(CASES)} 0s batch {BATCH}")
    with open(os.path.join(OUT, f"rows_{BATCH}.jsonl"), "w") as f, ThreadPoolExecutor(8) as ex:
        for row in ex.map(run, CASES):
            rows.append(row)
            f.write(json.dumps(row) + "\n")
            f.flush()
            status(f"RUNNING {len(rows)}/{len(CASES)} {time.time() - t0:.0f}s batch {BATCH}")
    summary = {}
    for name, lead, _extra in CELLS:
        ok =[r for r in rows if r["cell"] == name and "err" not in r]
        rr, ll = [r for r in ok if r["dir"] == "R"], [r for r in ok if r["dir"] == "L"]
        s = dict(right_deg=med(rr, "turn"), left_deg=med(ll, "turn"), right_all=[r["turn"] for r in rr], left_all=[r["turn"] for r in ll],
                 back_left_after_right=med(rr, "back_left"), dist_x_right=med(rr, "dist_x"), turn_in_right=med(rr, "turn_in"),
                 falls=sum(r["fell"] is not None for r in ok), tilt_max=max((r["tilt"] for r in ok), default=None),
                 errors=sum(r["cell"] == name and "err" in r for r in rows))
        if lead is not None:
            tens = [r["tension_max"] for r in ok if r.get("tension_max") is not None]
            moved = [r["bank_moved"] for r in ok if r.get("bank_moved") is not None]
            s.update(mz_mean_right=med(rr, "mz_mean"), mz_mean_left=med(ll, "mz_mean"), tension_max=max(tens, default=None),
                     bank_moved_max=max(moved, default=None), leg_contacts_max=max((r["leg_contacts"] for r in ok), default=None),
                     start=ok[0]["start"] if ok else None)
            s["slack"] = bool(tens and moved and max(tens) < 2.0 and max(moved) < 0.01)
            s["reproduces"] = bool(s["slack"] and s["falls"] == 0 and s["errors"] == 0 and s["right_deg"] is not None
                                   and s["left_deg"] is not None and abs(s["right_deg"]) <= 20.0 and s["left_deg"] >= 90.0)
        summary[name] = s
    json.dump(summary, open(os.path.join(OUT, f"summary_{BATCH}.json"), "w"), indent=1)
    print(json.dumps(summary, indent=1))
    status(f"DONE {len(rows)}/{len(CASES)} {time.time() - t0:.0f}s batch {BATCH} reproduces={sum(bool(v.get('reproduces')) for v in summary.values())}")


if __name__ == "__main__":
    try:
        main()
    except Exception as e:  # the heartbeat must say so
        status(f"FAILED {type(e).__name__}: {e}")
        raise
