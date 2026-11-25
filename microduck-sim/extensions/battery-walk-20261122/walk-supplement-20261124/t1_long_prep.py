"""Stage T1 exam, scripted cell set "long": writes t1-long/stretches.json and t1-long/replays/<cell>.json in the
format y4_prep.py writes, so y4_cell.py replays each cell unchanged (one sim run per seed, fresh 6 s open-loop stand,
then walk mode with the replay from --walk-at).

    python3 t1_long_prep.py            (writes beside this file; no sim, no robot)

Each cell is its own stretch, so a fall in one cell cannot void another: 1.0 s of zero command in walk mode (walk
entry, as the robot enters walk before a press), one press, then 8.0 s of zero command. The back -0.2 cell holds the
press twice (4 s press, 8 s zero, 4 s press, 8 s zero): two identical one-press cells would repeat the same seeds and
give the same numbers twice. No head commands. Commands use the Y4 replay's command dict ({"mode": "walk", "vx",
"vy", "vtheta"}); for_s is left out because brain_sim_check drops it.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "t1-long")
LEAD_S, ZERO_S = 1.0, 8.0


def cmd(vx=0.0, vt=0.0):
    return {"mode": "walk", "vx": vx, "vy": 0, "vtheta": vt}


# (cell, [(vx, vtheta, press s), ...])
CELLS = [("long_f15", [(0.25, 0.0, 15.0)]), ("long_f12", [(0.25, 0.0, 12.0)]), ("long_f10", [(0.25, 0.0, 10.0)]),
         ("long_f08", [(0.25, 0.0, 8.0)]), ("long_f05", [(0.25, 0.0, 5.0)]),
         ("long_b04_10", [(-0.4, 0.0, 10.0)]), ("long_b04_08", [(-0.4, 0.0, 8.0)]), ("long_b04_05", [(-0.4, 0.0, 5.0)]),
         ("long_b02_x2", [(-0.2, 0.0, 4.0), (-0.2, 0.0, 4.0)]),
         ("long_tl05", [(0.0, 0.5, 4.0)]), ("long_tr05", [(0.0, -0.5, 4.0)])]


def main():
    os.makedirs(os.path.join(OUT, "replays"), exist_ok=True)
    cells = []
    for name, presses in CELLS:
        rp, t = [[0.0, cmd()]], LEAD_S
        for vx, vt, dur in presses:
            rp.append([round(t, 3), cmd(vx, vt)])
            t += dur
            rp.append([round(t, 3), cmd()])
            t += ZERO_S
        json.dump(rp, open(os.path.join(OUT, "replays", f"{name}.json"), "w"))
        cells.append(dict(cell=name, log="t1-long-scripted", span_s=round(t, 2), replay=f"replays/{name}.json",
                          presses=[dict(vx=vx, vtheta=vt, dur_s=d) for vx, vt, d in presses], robot=None))
        print(name, round(t, 2), "s", json.dumps(rp))
    json.dump(dict(set="long", lead_s=LEAD_S, zero_after_s=ZERO_S, cells=cells),
              open(os.path.join(OUT, "stretches.json"), "w"), indent=1)
    print(f"{len(cells)} cells, {sum(c['span_s'] for c in cells):.1f} s of replay per seed")


if __name__ == "__main__":
    main()
