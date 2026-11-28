"""Writes trace_read.txt / trace_read.json: the summary below plus the three reads (trace_read.py areas 1-2,
descent_read.py, stance_read.py), run in that order first.

  microduck_rl/.venv/bin/python combine.py
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PARTS = ("trace_read_area12", "descent_read", "stance_read")

SUMMARY = """Trace read 2026-11-27 (files only; area 3 one kinematic model compile, mj_forward only, peak 2.7 GB)
Sim: q1-20261127/out/bw-q0c-1/cells groundpick61_b650_t0 (4 traced seeds of 32), seepick61_b650_t0; robot: 10 bends
q0-20261127/rise-replay/windows/raw_gp11*.json.gz. Joints folded (right - left)/2, right-leg sign. Robot pitch = walk_brain
body_gravity with the 4.0 deg pitch trim in the brain on 11-02..11-17; sim 'seen' = trace grav (brain gb), 'true' = trunk.

1. Skill gyro table applied: every seepick tick matches the table (gp61_b650 591/591, sp61_b650 745/745, gp61_w918
   157/157, max diff 0), every other tick matches hypot(0.02, 0.35 rms) (604/604, 1659/1659, 604/604); 0 trace_error rows.
2. Robot gp_phase runs at the same 0.25/s as the sim; the robot holds at 0.33 and its rise command restarts at 0.34, so
   phase 0.40 comes 0.27 s after the rise command (aligned on phase 0.40 below). Robot hold 0.33 -> rise command: median
   3.3 s, mean 14.4 s, range -0.56 (no hold, gp1113a_243, still rose) to 83.5 s; sim 0.29 s.
   Descent aligned on the hip goal crossing 0.80 rad: to +0.06 s goals, positions and seen pitch agree (0.05 rad, 0.1 deg);
   servo lag is the same on both (goal - pos at +0.10 s: hip 0.39 / 0.39, ankle 0.54 / 0.54 rad). From +0.10 s the robot
   policy asks 0.08-0.15 rad more hip and 0.11-0.12 rad more ankle, its trunk reads 0.7 / 2.9 / 3.7 / 5.5 / 7.7 deg more
   nose-down at +0.10 / 0.14 / 0.18 / 0.22 / 0.26 s; at +0.26 to +0.34 s the sim policy turns its hip goal back (1.05 ->
   0.83 against the robot's 1.14), the sim trunk stalls at 15 deg true / 11 seen while the robot reaches 24, the sim feet
   leave flat (trunk 3-14 deg behind feet-flat at +0.34 to +0.46 s), the sim nearly stands up (seen -4 deg at 0.75 s) and
   bends again to a shallower bottom. Bottom: robot hip/knee/ankle 1.32/-0.51/-1.32, seen 34.1 [29.9, 36.4]; sim gp61
   1.14/-0.69/-1.36 (ankle on the model's 1.36 limit), true 25.2, seen 21.3; sim sp61 1.14/-1.03/-1.29, true 47.5.
   Rise (phase 0.40 aligned): goal shapes match the robot's (hip goal to 0.13-0.17 by +0.3 s, knee and ankle extend at
   +0.5-0.7 s) and tracking lag is similar; from the shallower bottom the sim trunk goes to -20 deg true at +0.8 s against
   the robot's -2 (falls at +0.94, +1.02 s in the two seeds that fell inside the trace). sp61 extends knee (+0.36 by +0.1 s)
   and ankle early from a 47 deg bottom and ends at +4 deg.
   First departure: the pitch the policy reads, together with the policy goals it drives, from +0.10 s of the descent;
   joint tracking is not first.
3. Same joints, feet flat, 650 mAh model (asbuilt + battery-20261104-w-20261124 manifest, 840 g):
   stand: robot seen -1.1 [-3.6, 2.9], model 0.6 [-0.6, 3.0] (model - robot +1.5 [-1.4, 4.4]); COM 13.6 [13.2, 15.5] mm
   ahead of heel, 33.8 [29.4, 35.1] mm behind toe.  hold: robot seen 34.1 [29.9, 36.4], model 30.1 [26.1, 31.9] (model -
   robot -3.8 [-5.5, -3.2]); COM 17.1 [11.8, 18.8] mm ahead of heel, 29.6 [26.3, 35.6] mm behind toe.
   Sim reads true - 4 deg (judge: MICRODUCK_IMU_PITCH_TRIM=4.0, no --imu-pitch): for the robot's own joints the sim policy
   would read 2.3 deg (stand) and 8.0 deg (bottom) less nose-down than the robot did; with --imu-pitch 4: +1.7 and -4.0.
   Sim poses sit within 0.6 deg of feet-flat to +0.22 s. Offsets between logged position and servo angle: MOTOR_OFFSET
   (knees +-45, left ankle -90, right hip pitch -91.41 deg) is the same table the sim brain uses; 11-12 commits put a
   +3 deg left hip roll zero shift (file on the A7Z) and an IMU roll trim -3 then 0 (A7Z copy 'still to replace') around
   the 11-13 / 11-17 bends: roll only, not applied in the sim, not confirmed from the logs (no header records them).
"""


def main():
    txt = [SUMMARY]
    J = {"summary": SUMMARY}
    for p in PARTS:
        txt.append(f"\n===== {p}.txt =====\n" + open(os.path.join(HERE, p + ".txt")).read())
        J[p] = json.load(open(os.path.join(HERE, p + ".json")))
    open(os.path.join(HERE, "trace_read.txt"), "w").write("".join(txt))
    json.dump(J, open(os.path.join(HERE, "trace_read.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
