"""bend_conditions.json -> skill_gyro_table.json: the robot's measured gyro high-frequency sd per bend phase and leg-rms-
speed bin, as measured (upper bounds, not scaled), for q1_pick_judge.py --skill-gyro-table.

A bin that held under 15 robot ticks in a phase (hold [0.6, 1.2)) takes the pooled all-phase value of that bin; the
filled entries are listed under "filled".

  python3 make_skill_gyro_table.py
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
EDGES = [0.0, 0.05, 0.15, 0.3, 0.6, 1.2, 99.0]


def main():
    src = json.load(open(os.path.join(HERE, "bend_conditions.json")))
    pooled = {tuple(b["bin"]): b for b in src["phases"]["all"]["bins"]}
    table, filled = {}, []
    for ph in ("descent", "hold", "rise"):
        have = {tuple(b["bin"]): b for b in src["phases"][ph]["bins"]}
        row = []
        for lo, hi in zip(EDGES[:-1], EDGES[1:]):
            b = have.get((lo, hi))
            if b is None:
                b = pooled[(lo, hi)]
                filled.append(dict(phase=ph, bin=[lo, hi], from_="all phases", n=b["n"]))
            row.append(round(b["gyro_robot_sd"], 5))
        table[ph] = row
    out = dict(
        purpose="Gyro noise sd per axis (rad/s) that q1_pick_judge.py --skill-gyro-table injects while the brain is in "
                "seepick mode, instead of noisy_check's walking model hypot(0.02, 0.35 x rms leg speed)",
        units="rad/s, per gyro axis",
        leg_speed="rms over the 10 leg servos of the joint speed (rad/s); robot: central position difference; sim: the "
                  "sim's true joint speed as noisy_check uses it",
        bin_edges=EDGES,
        sd=table,
        filled=filled,
        estimator="per axis sample minus the centred 5-sample mean, divided by sqrt(1 - 1/5) (white-noise sd "
                  "equivalent), rms over axes and ticks in the bin; ticks need 5 consecutive fresh, IMU-valid rows. "
                  "Real motion stays in the residual, so every value is an upper bound of the robot's noise.",
        phases_robot="groundpick mode rows of the robot logs: descent = gp_phase < 0.329 before the rise command, "
                     "hold = gp_phase at 0.33 before the rise command, rise = from the rise command to the hand-back",
        phases_sim="seepick sp_phase (0 -> 1 at 0.25 per s): descent [0, 0.34), hold [0.34, 0.40) (the jaw closes at "
                   "the bottom, SP_JAW close_start 0.34 / close_end 0.40), rise [0.40, hand-back at 0.9)",
        source_logs=[dict(bend=b) for b in src["bends"]],
        source=dict(analysis="q1-20261127/bend-conditions/bend_conditions.py",
                    data="q1-20261127/bend-conditions/bend_conditions.json",
                    windows="q0-20261127/rise-replay/windows/raw_gp11*.json.gz (logs listed in windows/index.json)"),
        made="2026-11-27",
    )
    json.dump(out, open(os.path.join(HERE, "skill_gyro_table.json"), "w"), indent=1)
    print(json.dumps(table), filled)


if __name__ == "__main__":
    main()
