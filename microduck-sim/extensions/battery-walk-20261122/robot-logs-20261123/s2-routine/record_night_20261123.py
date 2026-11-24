"""Record the 2026-11-23 night robot routines into stage S2 of TRAIN-CONTRACT.json (adds keys only)."""
import json
import pathlib
import subprocess

E = pathlib.Path(__file__).resolve().parents[2]
C = E / "TRAIN-CONTRACT.json"
REC = subprocess.run(["date", "+%Y-%m-%d %H:%M %Z"], capture_output=True, text=True).stdout.strip()
R = "robot-logs-20261123/s2-routine/"
X = "robot-logs-20261123/s2-extra/"

b1_routine = {
    "date": "2026-11-23 23:40:20 to 23:43:43 EST, unattended s2_routine.py passline, 14 steps, brain log duck_wired_log_deploy1123-232253.jsonl",
    "stands": "3 of 3 zero-command stands of 15.0 s held: no steps, 0.0 cm moved, max tilt 1.3, 1.9 and 1.9 deg, no tilt stop",
    "straight_walks": "5 walks at vx 0.25 for 5.5 s, no fall, start delay after a still stand each: walk1 jumps 8.86/s, tilt 10.2 deg, delay 0.29 s, 74.5 cm, yaw -6 deg; walk2 5.48/s, 11.8 deg, 0.34 s, 52.2 cm, +0 deg; walk3 12.19/s, 14.0 deg, 0.33 s, 73.4 cm, +1 deg; walk4 7.59/s, 12.5 deg, 0.43 s, 61.9 cm, -16 deg; walk5 5.48/s, 11.0 deg, 0.67 s, 57.3 cm, +2 deg (routine printout, jumps over the whole press)",
    "scored_medians": "b1_passline_result.json scored 6 straight presses (walk4 split into 3.72 s and 2.08 s presses). Pass-line medians over the 4 presses held at least 5 s: jumps first 3 s 7.55/s (line at most 6.5: missed); slow yaw-rate sd 24.2 deg/s (line at most 19: missed); turn-input sd 0.482 (line at most 0.40: missed) and clamp share up to 0.24 of ticks at the 1.0 clamp (line: no stretch: missed); |net heading rate| 0.35 deg/s (line at most 4.5: met). Over all 6 presses of 1 s or more: 7.46 / 27.3 / 0.516, clamp share max 0.42, |heading| 0.5 deg/s. No fall in any press.",
    "turns": "left (vtheta +0.5, 6 s): left1 +164 deg (21 steps), left2 +171 deg (19 steps), left3 +173 deg (16 steps), all in the commanded direction. Right (vtheta -0.5, 6 s): right1 +2 deg, no steps; right2 +0 deg, no steps; right3 -137 deg, 20 steps. No fall.",
    "verdict": "b1 misses the S2 pass line: median jumps first 3 s 7.55 > 6.5, slow yaw-rate sd 24.2 > 19 deg/s, turn-input sd 0.482 > 0.40, and stretches at the 1.0 clamp (share up to 0.24); net heading 0.35 deg/s meets its line. It also fails the turn condition: 2 of 3 right turns of 6 s did not start (no steps).",
    "source": R + "run_b1_passline.txt, " + R + "b1_passline_result.json (scored on the Mac mini, fetched by rsync), " + R + "routine_results.jsonl",
    "recorded": REC,
}

b1_starts = {
    "date": "2026-11-23 23:47:52 to 23:52:08 EST, unattended s2_routine.py starts, 24 steps, same brain log",
    "after_3s_stand": "right turn 1 of 2 started (start3_right1 -91 deg, 13 steps; start3_right2 +0 deg, no steps); left turn 2 of 2 (+89, +81 deg); straight 2 of 2 (38.3 cm with -10 deg, 34.4 cm with +14 deg)",
    "after_10s_stand": "right turn 0 of 2 started (start10_right1 +1 deg, start10_right2 -2 deg, no steps either); left turn 2 of 2 (+88, +83 deg); straight 2 of 2 (33.3 cm with -7 deg, 33.3 cm with +3 deg)",
    "presses": "each 3.0 s commanded (3.3 to 3.4 s measured); no fall; stands max tilt 1.3 to 3.5 deg",
    "right_turns_from_stand_not_started_total": "5 of 7 over both runs (passline 2 of 3, starts 3 of 4); left and straight starts 8 of 8 in the starts run",
    "source": R + "run_b1_starts.txt, " + R + "run_b1_passline.txt, " + R + "routine_results.jsonl",
    "recorded": REC,
}

b2_routine = {
    "date": "2026-11-23 23:57:10 to 23:58:32 EST, unattended s2_routine.py passline on bw-s2c-b2, brain log duck_wired_log_deploy1123-235419.jsonl; stopped after 7 of 14 steps by a fall",
    "steps_done": "stand1 15.0 s held, max tilt 3.0 deg; walk1 vx 0.25: 65.8 cm, -21 deg, jumps 8.7/s, tilt 10.5 deg, start delay 0.74 s; left1: +178 deg, 22 steps, tilt 11.9 deg; fix_before_walk2 (routine's correcting right turn, 1.3 s): -30 deg, 3 steps; walk2: 82.4 cm, -14 deg, jumps 11.77/s, tilt 22.7 deg; right1: -173 deg, 25 steps, tilt 8.9 deg; fix_before_walk3 (correcting right turn, 0.9 s): -19 deg, 3 steps, max tilt 111.0 deg as printed, tilt stop: mode became stand",
    "scored_values": "b2_passline_result.json: 3 straight presses of 1 s or more (5.88, 1.21, 4.59 s); only one press held 5 s or more, so no verdict on the steadiness line. That press: jumps first 3 s 8.65/s, slow yaw-rate sd 23.9 deg/s, turn-input sd 0.442, clamp share 0.02, |heading| 3.3 deg/s. Medians over the 3 presses: 8.65 / 25.4 / 0.442, clamp share max 0.43, |heading| 3.3 deg/s. attempts(): stand held 25.7 s; walk attempt 61.7 s with 7 presses ended 'fell' (max tilt 28.0 deg in that attempt's score); then stand 1.8 s on the stand slot.",
    "fall": "during the 0.9 s right correcting turn inserted by the routine before walk3 (fix_before_walk3, vtheta -0.5), max tilt 111.0 deg as printed; the brain went to stand; Shawn picked the robot up.",
    "fall_trace": "the brain's turn input went from -0.47 to the -1.25 spin clamp within 0.9 s while the robot had not yet turned (tick slice fix_before_walk3.jsonl, read 2026-11-24 00:00)",
    "verdict": "b2 fails the 'no fall' line.",
    "source": R + "run_b2_passline.txt, " + R + "b2_passline_result.json (scored on the Mac mini, fetched by rsync), " + R + "routine_results.jsonl",
    "recorded": REC,
}

prediction = {
    "b1_passline": {
        "jumps_first_3s": "predicted 6.0 to 7.5/s, more likely missed than met; read 7.55 (presses of 5 s) / 7.46 (all): line missed as predicted: hit (value 0.05 above the range on the 5 s median)",
        "slow_yaw_sd": "predicted 14 to 22 deg/s, near the line; read 24.2: miss",
        "turn_input_sd": "predicted 0.30 to 0.42, met more likely than not; read 0.482, missed: miss",
        "clamp_stretch": "predicted at least one press with a short stretch at the 1.0 clamp; read clamp share up to 0.24: hit",
        "net_heading": "predicted under 4.5 deg/s; read 0.35: hit",
        "stands": "predicted 3 of 3; read 3 of 3: hit",
        "turns": "predicted all six in the commanded direction, 180 to 230 deg each; read left +164, +171, +173 deg, right +2, +0 (no steps), -137 deg: miss",
        "late_starts": "predicted at most one late start over 1 s; read every start delay at most 0.48 s for turns, but 2 right turns never started: miss",
        "no_fall": "predicted no fall; read no fall: hit",
    },
    "b2_passline": {
        "jumps_first_3s": "predicted 7 to 9/s (missed); read 8.65 (one press of 5 s): hit",
        "slow_yaw_sd": "predicted 19 to 27 deg/s; read 23.9 (5 s press), 25.4 (all 3): hit",
        "turn_input_sd": "predicted 0.40 to 0.50 (missed); read 0.442: hit",
        "clamp_stretch": "predicted present; read share 0.02 on the 5 s press, up to 0.43 over all presses: hit",
        "stands": "predicted 3 of 3; read 1 of 1 done, the others not reached after the fall: miss (not reached)",
        "left_turns": "predicted 3 of 3; read 1 of 1 done (+178 deg): not reached",
        "right_turns_from_stand": "predicted at least 1 of 3 does not start; read right1 -173 deg started, the other two not reached: miss on the one done",
        "no_fall": "predicted no fall; fell during fix_before_walk3: miss",
    },
    "source": R + "PREDICTION-b1-passline.txt, " + R + "PREDICTION-b2-passline.txt, " + R + "b1_passline_result.json, " + R + "b2_passline_result.json, " + R + "run_b1_passline.txt, " + R + "run_b2_passline.txt",
    "recorded": REC,
}

correction = {
    "what_was_wrong": "the hip yaw numbers in HANDOFF-20261123-night.md section 4 (Toe-out) and the phrase 'legs settled before the freeze' came from scripts (s2-*/hipyaw.py, freeze.py) that indexed the log's q array in policy order; q is in servo ID order (0 R_ankle, 1 R_knee, 2 R_hip_pitch, 3 R_hip_roll, 4 R_hip_yaw, 5 L_ankle, 6 L_knee, 7 L_hip_pitch, 8 L_hip_roll, 9 L_hip_yaw, 10 head_pitch, 11 neck_pitch, 12 head_yaw, 13 head_roll). What hipyaw.py printed as L / R was q[0] = R_ankle and q[9] = L_hip_yaw.",
    "hip_yaw_sign": "from the MJCF both hip yaw axes point down: left_hip_yaw + is toe in, - toe out; right_hip_yaw + is toe out, - toe in",
    "hip_yaw_straight_vx025": "means L / R (first 1 s of each run dropped): walk61 -3.7 / +1.4 deg; b2 -10.6 / +13.8; a1 -11.9 / +11.3; a2 -11.7 / +16.7; b1 -16.2 / +14.6. Against walk61: L -6.9 to -12.5 deg, R +10.0 to +15.3 deg, i.e. both feet more toed out than walk61.",
    "hip_yaw_stand": "walk-slot zero command, L / R: walk61 +0.4 / +1.1 deg (stand slot -0.2 / -0.4); b2 -3.4 / +1.7; a1 -4.2 / +3.5; a2 -3.6 / +2.2; b1 -4.5 / +2.8",
    "b1_freeze_corrected": "at the b1 right turn at 63.23 s (6.02 s, vtheta -0.5) the zero-command run before it lasted 1.41 s, and the legs were still moving: last leg change of 0.01 rad or more 0.41 s before the press, 0.005 at 0.37 s, 0.002 at 0.14 s. readings.txt lists this press as not settled, delay never. The legs had not settled.",
    "head_and_neck_pitch_at_stand": "walk-mode stands, mean of per-stand means, head_pitch / neck_pitch: walk61 walk slot +25.8 / +11.6 deg (stand slot +24.7 / +11.4); b2 +29.4 / -0.8; a1 +26.3 / -7.4 (one 3 s stand); a2 +26.1 / -5.7; b1 +23.7 / -2.1. Neck pitch sits 12.4 to 19.0 deg below walk61 on every S2 policy; head pitch within -2.1 to +3.6 deg of walk61.",
    "backing_ratio": "odometry (manifest battery-v2m5-20261121) back/forward speed ratio at vx -0.4 vs +0.25: walk61 -1.23 (1 backward press, -0.135 m/s); b2 -0.30 (-0.033 m/s); a1 -0.17 (-0.024); a2 -0.12 (-0.013); b1 -0.18 (-0.024). Forward medians 0.111 to 0.140 m/s.",
    "start_delays": "presses of 1 s or more after a walk-mode zero command, median delay settled / not settled: walk61 0.14 / 0.13 s (1 never of 44); b2 0.23 / 0.19 s; a1 0.21 / 0.20 s; a2 0.32 / 0.28 s (2 left turns never started); b1 0.64 (n 1) / 0.20 s (1 never: the 63.2 s right turn)",
    "sim_screens": "12 seeds each, no falls in any case. Back at vx -0.4: b1 -0.099, b2 -0.101, a1 -0.104, a2 -0.086 m/s; forward at 0.25: 0.113, 0.112, 0.087, 0.103 m/s (sim backs at about 0.8 to 0.9 of forward speed, robot at 0.12 to 0.30). Turns from a stand (6 s): 0 of 12 under 30 deg for every policy, left and right (|turn| at least 134 deg). Straight from a stand: walked under 0.1 m in 6 s in 2, 1, 1, 2 of 12 seeds (b1, b2, a1, a2). Sim hip yaw at fwd 0.25, L / R: b1 -22.6 / +22.2, b2 -18.9 / +19.1, a1 -19.0 / +16.4, a2 -18.8 / +19.8 deg.",
    "not_available": "the handoff's S1 seed 2 hip yaw has no corrected value in s2-extra",
    "source": X + "hipyaw_fixed.txt, " + X + "hipyaw_fixed.py, " + X + "readings.txt, " + X + "backing.txt, s2-sim-extra-20261123/summary.txt, HANDOFF-20261123-night.md section 4",
    "recorded": REC,
}

d = json.loads(C.read_text())
s2 = [s for s in d["lines"][0]["stages"] if s["id"] == "S2"][0]
for k, v in [
    ("robot_routine_b1_20261123", b1_routine),
    ("robot_starts_b1_20261123", b1_starts),
    ("robot_routine_b2_20261123", b2_routine),
    ("prediction_check_20261123_night", prediction),
    ("joint_reading_correction_20261124", correction),
]:
    key = k if k not in s2 else k + "_b"
    s2[key] = v
    print("added", key)
C.write_text(json.dumps(d, indent=1, ensure_ascii=False) + "\n")
