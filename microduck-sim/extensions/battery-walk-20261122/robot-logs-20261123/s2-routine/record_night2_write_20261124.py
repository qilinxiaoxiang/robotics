"""Write the 2026-11-24 00:02-00:22 b1 robot results into TRAIN-CONTRACT.json (stage S2) and CURRENT-STATE.json."""
import datetime
import json
from pathlib import Path

D = Path(__file__).resolve().parent
E = D.parents[1]
R = E.parents[1]
NOW = datetime.datetime.now().strftime("%Y-%m-%d %H:%M EST")
SRC = "robot-logs-20261123/s2-routine/"

contract_path = E / "TRAIN-CONTRACT.json"
c = json.loads(contract_path.read_text())
s2 = [s for s in c["lines"][0]["stages"] if s["id"] == "S2"][0]

s2["robot_turn_input_test_b1_20261124"] = {
    "date": "2026-11-24 00:01:59 to 00:09:18 EST, unattended s2_routine.py seq on bw-s2c-b1, brain log duck_wired_log_deploy1124-000156.jsonl",
    "spin_max_test": "00:02 to 00:07, right turns of 3 s at vtheta -0.5 from a 4 s still stand, left turns at +0.5 between. Default clamp 1.25: started 1 of 4 (seq2 -5 deg, seq10 -46 deg with 8 steps, seq18 +2 deg, seq26 +2 deg). spin_max 1.0: started 0 of 4 (seq6 -1, seq14 +0, seq22 +1, seq30 -1 deg, no steps in any). Left: 8 of 8 started, +79 to +102 deg in 3.3 to 3.5 s (4 at the default clamp, 4 with spin_max 1.0). No fall.",
    "spin_max_prediction": "predicted, if an input beyond the trained range causes the freeze: spin_max 1.0 starts at least 3 of 4, the default at most 1 of 4. Read 0 of 4 and 1 of 4: the hypothesis is refuted (miss for the hypothesis; the prediction file named this outcome as its refuting case)",
    "step_input_test": "00:08 to 00:09, right turns of 3 s commanded at vtheta -1.0 from a 4 s still stand: started 2 of 2 with start delay 0.21 and 0.22 s; seq2 -102 deg (10 steps, tilt 9.7 deg), seq6 -60 deg (11 steps) and then fell; one left turn at +0.5 between (+81 deg). The run stopped at the fall after 6 of 16 steps.",
    "step_input_prediction": "predicted, if the slow climb of the input is the trigger: at least 3 of 4 right turns at -1.0 start within 1 s (over 60 deg in 3 s). Read 2 of 2 started within 0.22 s (-102 and -60 deg): hit on the 2 done; the other 2 were not reached because of the fall",
    "fall": "seq6_right_v1.0 at 00:09:15: fell 0.5 to 0.9 s after the release (sideways, roll -28 deg at 0.7 s per PREDICTION-night-chain.txt), max tilt 118.4 deg as printed, brain went to stand; Shawn stood the robot up",
    "finding": "capping the turn input at the trained range (spin_max 1.0) did not help: 0 of 4 right turns started against 1 of 4 at the default clamp. A step input (vtheta -1.0, input at the clamp within three ticks) started 2 of 2 within about 0.2 s, so the slow rise of the input at vtheta -0.5 is the leading suspect for the right-turn freeze from a stand; 2 turns is a small count. The faster turn was followed by one fall after the release.",
    "source": SRC + "run_b1_spinmax.txt, " + SRC + "PREDICTION-b1-spinmax.txt, " + SRC + "run_b1_stepturn.txt, " + SRC + "PREDICTION-b1-stepturn.txt, " + SRC + "routine_results.jsonl",
    "recorded": NOW,
}

s2["robot_head_ab_b1_20261124"] = {
    "date": "2026-11-24 00:12:04 to 00:21:26 EST, 8 unattended s2_routine.py seq runs on bw-s2c-b1 alternating arms (run_b1_head_default_1..4, run_b1_head_up_1..4), each 2 straight walks of 5.5 s at vx 0.25 with a left turn of 6.3 s after each; same brain log",
    "default_head": "8 walks commanded, 2 did not start (0 steps: default_1 and default_2 first walks), 6 walked, 0 falls. Jumps per s over the walk 6.02, 5.46, 8.78, 8.73, 8.02, 9.32 (median 8.38); max tilt 10.5, 10.5, 10.5, 11.2, 10.0, 11.1 deg (median 10.5); measured head pitch mean 24.2 deg",
    "head_up": "head_pitch 0.05 (17 deg up): 8 walks commanded, 1 did not start (head_up_4 first walk), 7 walked, 1 fall. Jumps per s 7.38, 9.98 (the fall), 7.87, 8.75, 2.57, 5.32, 11.1 (median 7.87); max tilt 12.1, 93.6 (the fall), 10.9, 10.1, 11.5, 9.7, 14.6 deg (median 11.5; 11.2 without the fall); measured head pitch mean 8.7 deg. head_up_3's first walk stepped only 5 times (15.8 cm)",
    "fall": "head_up_1 second walk at 00:13:37: 5.0 s into the walk, fell forward first (body-frame gravity x 0.39 at onset in the tick slice) then rolled to one side, max tilt 93.6 deg as printed, brain went to stand; Shawn stood the robot up",
    "prediction": "predicted no difference the test can resolve: medians of jumps per s within 2.0 (read 8.38 vs 7.87, 0.51 apart: hit), max tilt within 2 deg (read 10.5 vs 11.5: hit), measured head pitch at least 10 deg apart (read 24.2 vs 8.7, 15.5 apart: hit). The prediction file planned 6 walks per arm; 8 per arm were run",
    "finding": "with 6 and 7 walks per arm the head pose shows no difference in jumps or tilt that this count can resolve; the one fall was in the head-up arm (1 of 7 walked) and the default arm had none (0 of 6), which is too few to tie the fall to the head pose. Walks that did not start: 2 of 8 default, 1 of 8 head up.",
    "source": SRC + "run_b1_head_default_1.txt .. _4.txt, " + SRC + "run_b1_head_up_1.txt .. _4.txt, " + SRC + "PREDICTION-night-chain.txt, " + SRC + "routine_results.jsonl",
    "recorded": NOW,
}

s2["robot_start_failures_b1_20261124"] = {
    "straight_walks": "b1, 2026-11-23 23:40 to 2026-11-24 00:21, all routine runs: 26 straight walks at vx 0.25 commanded, 3 did not start (0 steps: 00:12:04, 00:14:43, 00:20:45, all the first walk of a head A/B run after the routine's stand), 23 walked",
    "right_turns_from_stand": "b1, vtheta -0.5 (both clamps, correction turns excluded): 15 commanded, 12 did not start (under 30 deg, 0 steps), 3 started (passline right3 -137 deg, start3_right1 -91 deg, seq10_right -46 deg). Every one followed a still stand (settled true). At vtheta -1.0: 2 of 2 started",
    "left_turns": "b1 left turns at +0.5: every one started (over 30 deg)",
    "source": SRC + "routine_results.jsonl (rows with policy bw-s2c-b1, counted by record_night2_20261124.py)",
    "recorded": NOW,
}

s2["robot_turn_release_falls_20261124"] = {
    "count": "all routine runs 2026-11-23 23:40 to 2026-11-24 00:21 (b1 and b2). Turns over 30 deg: right 6, 1 followed by a fall; left 35, 0 followed by a fall. Every right turn that stepped (correction turns of the routine included): 9, 2 followed by a fall; left 35 stepped, 0 falls. The main session's count of right 2 of 9 matches the second count; left is 0 of 35, not about 20",
    "falls": "bw-s2c-b2 run_b2_passline.txt fix_before_walk3 at 23:58:30 (routine's 0.9 s correcting right turn, -19 deg, right after right1 -173 deg), max tilt 111.0 deg; bw-s2c-b1 run_b1_stepturn.txt seq6_right_v1.0 at 00:09:15 (vtheta -1.0, -60 deg), fell 0.5 to 0.9 s after the release, max tilt 118.4 deg",
    "turn_start_table": "turn_start_table.py over the slices: before every right and left turn the hip roll stance is R +3.5 to +9.3, L -7.1 to -10.5 deg; right turns that never started show no weight shift, those that started shifted at 0.64 to 1.80 s, left turns shifted at 0.79 to 1.19 s",
    "source": SRC + "run_*.txt (count_turn_releases_20261124.py), " + SRC + "routine_results.jsonl, " + SRC + "turn_start_table.py on " + SRC + "slices/",
    "recorded": NOW,
}

s2["stance_asymmetry_check_20261124"] = {
    "summary": [
        "Zero-command stands, hip roll angle L / R: walk61 on the 650 mAh backpack (11-04, 11-06 x2) -5.1 to -6.2 / +5.1 to +6.7 deg; walk61 on the 3000 mAh backpack 11-22 -5.1 / +4.4; tonight's S2 policies b2, a2, b1 -7.7 to -9.8 / +4.3 to +6.2 deg (a1 has no stand).",
        "Hip roll goal minus position L / R: walk61 650 mAh -2.5 to -11.7 / -0.5 to +10.2 deg; walk61 3000 mAh -8.5 / +9.3; S2 -11.2 to -14.2 / +15.7 to +17.5 deg.",
        "Hip roll current L / R: walk61 650 mAh -17 to -58.5 / -15.5 to +48.5 mA; walk61 3000 mAh -43 / +49; S2 -62 to -79 / +95 to +104 mA.",
        "So the S2 policies stand with the left hip rolled 2 to 4 deg further out than walk61 and push the right hip roll about twice as hard as walk61 did on either backpack.",
        "Limit: walk61 on the 3000 mAh backpack has a single 5.1 s stand (11-22 18:48 log); the 11-20 and 11-21 logs are other policies of that period.",
    ],
    "source": "robot-logs-20261123/s2-asym/TABLE.txt, robot-logs-20261123/s2-asym/TABLE_1122b.txt",
    "recorded": NOW,
}

att = s2["attempts"][0]
att["result"] = ("no S2 policy meets the pass line on the robot: b1 misses three steadiness lines in the unattended routine and its "
                 "right turn from a stand did not start in most tries; b2 fell in the routine; a1 is on the kill line; a2 was not run "
                 "through the routine and missed the turn-input line on its hand-driven presses")
att["evidence"] = ("S2 keys robot_routine_b1_20261123, robot_routine_b2_20261123, robot_comparison_20261123, "
                   "robot_turn_input_test_b1_20261124, robot_head_ab_b1_20261124, robot_start_failures_b1_20261124, "
                   "robot_turn_release_falls_20261124, stance_asymmetry_check_20261124")
att["verdict_note"] = ("verdict left at running on " + NOW + ": the checker's word for a failed attempt is 'fail', and with it "
                       "train_contract_check.py reports 'the last attempt (n=1) has verdict fail, not running: write the next "
                       "attempt' and the contract goes BLOCKED (tested on a scratch copy). Set it to fail when the next attempt "
                       "or stage is written. The a2 and b2 pass-line runs of the night chain were not run (chain stopped about "
                       "00:22 on Shawn's word); the b1 backing step was cut before its first step completed.")
contract_path.write_text(json.dumps(c, indent=1, ensure_ascii=False) + "\n")

state_path = R / "CURRENT-STATE.json"
st = json.loads(state_path.read_text())
f = st["facts"]["walking_policy"]
old = {"value": f["value"], "verified_at": f["verified_at"], "source": f["source"], "until": "2026-11-24",
       "why": "b1 redeployed 00:01 and the 00:02 to 00:22 turn, head and start tests added"}
f["superseded"].insert(0, old)
f["value"] = (
    "no policy has passed the S2 line on the 3000 mAh battery backpack (2026-11-24); none has completed the fixed routine. "
    "Standing of the four S2 policies: b1 misses three steadiness lines in the routine (jumps 7.55/s, slow yaw sd 24.2, turn sd 0.482) "
    "and its right turn from a stand at vtheta -0.5 did not start 12 of 15 times; b2 fell in the routine; a1 is on the kill line; "
    "a2 was not run through the routine (hand-driven turn sd 0.455, over 0.40). Three falls that night, Shawn stood the robot up each "
    "time: b2 right-turn release 23:58, b1 right-turn release 00:09 (vtheta -1.0), b1 straight walk 00:13 (head 17 deg up). "
    "~/duck-policy on the A7Z names /home/radxa/policies/bw-s2c-b1 (S2 arm B seed 1), both slots the candidate, and the brain has run "
    "it since the 2026-11-24 00:01 deploy (log ~/duck-logs/duck_wired_log_deploy1124-000156.jsonl)."
)
f["verified_at"] = "2026-11-24"
f["source"] = ("routine runs 2026-11-24 00:02 to 00:21 (extensions/battery-walk-20261122/robot-logs-20261123/s2-routine/run_b1_*.txt "
               "headers name the brain log deploy1124-000156); deploy and slots as reported by the main session; contract S2 keys "
               "robot_routine_*_20261123, robot_comparison_20261123 and the 20261124 entries")
state_path.write_text(json.dumps(st, indent=1, ensure_ascii=False) + "\n")
print("written", NOW)
