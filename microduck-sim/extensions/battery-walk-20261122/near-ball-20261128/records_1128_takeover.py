#!/usr/bin/env python3
"""Records written by the session that took the near-ball / pickup line over on 2026-11-28 (hand-over file
HANDOVER-20261128.md in this folder). Run once per step; every step is idempotent.

  python3 records_1128_takeover.py problems     FETCH-PROBLEMS.json: F08 updated, F15 to F19 added, the items the
                                                hand-over left out listed under other_open_items
"""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
BW = HERE.parent
PROBLEMS = BW / "FETCH-PROBLEMS.json"
NOW = "2026-11-28 20:40"

F08_CAUSE = (
    "Measured 2026-11-28 by the takeover session from the training record (mac-mini:~/code/microduck-train-aws/"
    "bw-n1-near-s1/out/runs/bw-n1-near-s1/metrics.jsonl, iterations 6000 to 6999): nothing was learned. The near "
    "position error stayed at 0.056 m from the first to the last row, the near_pose reward at about 1.1 per s, the "
    "mean reward went 115 to 108, action std 0.21. Why, from the reward's own arithmetic (near-ball-20261128/"
    "n1_slope.py, position term 2.0*exp(-d^2/0.03^2) per s over the bucket's own press draws): standing still pays "
    "0.450 per s, following 30 % of the way 0.657, all of it 2.000, and leaning 2 cm toward the goal without a step "
    "0.814. A lean pays more than a partial step, so from a stand the nearest gain was to lean, not to step. "
    "Read from the code by the previous session (not re-read here): the goal pose was only in the reward "
    "(neither actor nor critic saw it), a random heading trim drifted the yaw target, the in-job stop line sat above "
    "the do-nothing score, training started from the parent's full state with a flat action spread of 0.21. The result "
    "refutes this reward design, not slow steps as such. What it leaves broken on the robot: seepick's fine moves "
    "(--goto and --direct) command 0.08 m/s forward and 0.07 m/s sideways (GOTO_VX, GOTO_VY), and the deployed walker "
    "does not lift a foot under about 0.12 m/s (N0, simulator, 10 of 10 seeds), so those moves do nothing."
)
F08_CM = (
    "No training first: the deployed walker's own short presses as the near-ball moves. It does step at vx 0.25, vy "
    "0.20 and vtheta 0.3. In the simulator, from a quiet stand with the head held still, a forward press of 0.6, 1.0 "
    "and 1.5 s ends 4.5, 8.8 and 13.3 cm ahead with a spread (sd over 10 seeds) of 0.4 to 0.5 cm and a heading spread "
    "of about 2.3 deg (near-ball-20261128/moves_read.json, cells fwd06, fwd10, fwd15, read 4 s after the command). So: "
    "the approach stops with the ball 13 to 22 cm ahead (not at the toes), the ball is measured standing, one turn or "
    "side press centres it, one forward press timed for the gap carries it into the bite band, and it is measured "
    "again before the bite. The robot's own numbers for these presses come from the approved robot routine N0R "
    "(robot_slow_moves.py) with rows added for the 1.0 s press and the 0.3 rad/s turn. Slow-step training is reopened "
    "only if the robot's press spread cannot land in the band."
)
F08_CM_ZH = (
    "先不训练：用现在走路模型自己的“短促一按”当近球挪动。它在前进 0.25、侧移 0.20、转 0.3 时会迈步；仿真里从静止站立、头不动时，"
    "按 0.6/1.0/1.5 秒分别前进 4.5/8.8/13.3 cm，落点散布 0.4 到 0.5 cm。做法：approach 停在球前 13 到 22 cm（不贴脚），站着量球，"
    "一次转身或侧移对正，再按算好的时长前进一次进咬合区，叼之前再量一次。真机上的实际数值用已批准的真机测量（N0R，约 10 分钟）来定；"
    "只有真机散布大到落不进咬合区，才重新考虑训练慢走"
)
F08_ASK = {
    "action": "Power the robot on, let it stand on the floor with the orange ball about 12 cm ahead of the toes, and stay "
              "beside it for the N0R routine (about 10 minutes; the routine says when the ball must be put back).",
    "existing_data_checked": [
        {"source": "q0-20261127/approach_stops_20261127.json (5 arrivals of the 2026-11-27 voice fetches)",
         "lacks": "where the walk stops only (ball left at x 0.113 to 0.176); no press from a quiet stand"},
        {"source": "near-ball-20261128/robot-20261128/FINDINGS.md section 3 (creeps of 2026-11-28 afternoon)",
         "lacks": "three presses, one sample each (0.37 s 3.4 cm, 0.79 s 11.9 cm, 1.4 s 7 to 8 cm), taken with the head "
                  "moving and moves back to back; no repeat, so no spread"},
        {"source": "near-ball-20261128/moves_read.json (simulator, 10 seeds a move)",
         "lacks": "it is the simulator, and it reads the three robot presses low (0.0 against 3.4 cm, 7.1 against 11.9, "
                  "5.5 against 7 to 8), so its distances cannot be used as the robot's"},
        {"source": "seepick.py NUDGE_S comment (12 creeps on the robot, 2026-11-01)",
         "lacks": "old 737 g body and the retired walker"},
    ],
}

NEW = [
    {
        "id": "F15",
        "zh": "快接近球时把球踢走，停不到能叼的位置；应该按目标位置和朝向区间一次挪到位，而不是动两下再看",
        "words": [
            {"time": "2026-11-28 16:12",
             "quote": "球被踢走了好几次 我甚至都帮它捡回来放到它视野中了一次 可见现在approach的过程尤其是快接近球的时候 还有非常大的问题"},
            {"time": "2026-11-28 16:12",
             "quote": "它每次移动应该有一个目标位置和朝向区间"},
            {"time": "2026-11-28 17:47",
             "quote": "是不是不如索性停近一点 顶多挪两次 然后框定视野里面的一块区域"},
        ],
        "problem": "The walk up to the ball does not leave it where the bite works, and the moves that should close the "
                   "last centimetres kick it or do nothing.",
        "cause": "Three measured facts that do not fit together. (1) The bite holds only with the ball about 5 to 8 cm "
                 "ahead of the toes (x about 0.080 to 0.097), a band under 2 cm deep (19 bites, analysis-1128/"
                 "region.json). (2) The walk stops with the ball at x 0.113 to 0.176 (5 arrivals on 2026-11-27, "
                 "q0-20261127/approach_stops_20261127.json), and where a walk coasts to a stop spreads about +-1.8 cm "
                 "(approach.py NEAR_COAST_M comment), wider than the band; nearer than about x 0.10 the walking "
                 "camera no longer shows the ball. (3) The fine moves after the stop either command speeds the walker "
                 "does not step at (F08) or are step-backs that turned the trunk 11 to 41 deg (2026-11-28 afternoon). "
                 "--stop-near, which walks the ball in to x 0.087, has never run on the robot and asks the walk's "
                 "stop for a precision it does not have.",
        "countermeasure": "Stop the walk with the ball 13 to 22 cm ahead, where it is never under the feet and the "
                          "standing camera sees it, then at most two measured presses (F08) into the band. The stop "
                          "distance and the presses are set from the robot's N0R numbers.",
        "countermeasure_zh": "approach 停在球前 13 到 22 cm（脚碰不到球、站着能看见球），然后最多两次“量一下、按一下”挪进咬合区（见 F08）；"
                             "停点和按的时长用真机 N0R 的数来定",
        "status": "cause_found",
        "next": "agent: change the stop target and the direct flow's moves in approach.py and seepick.py once the "
                "previous session's helpers have released those files; rehearse in the simulator; robot numbers "
                "from N0R",
    },
    {
        "id": "F16",
        "zh": "找球时视野明明扫过球却没认出来",
        "words": [
            {"time": "2026-11-28 15:46",
             "quote": "这次后退过程中把球踢走了 然后他就开始乱找"},
            {"time": "2026-11-28 15:47",
             "quote": "但凡它的帧数比较高 或者帧与帧之间能拼成一个无缝全景图 它肯定能看到"},
        ],
        "problem": "During the search turn the ball passed through the picture and was not acted on.",
        "cause": "From the previous session's frame-by-frame read of the two searches (2026-11-28 15:55, not repeated "
                 "here): the ball was detected, and the result was dropped. It is geometry, not frame rate: the "
                 "search's lowest look leaves the floor 7 to 16 cm ahead of the feet uncovered, and a confirmed box "
                 "that projects beside or under the body is discarded (approach.py line 719, `p[0] < 0.03`, still "
                 "there today). A higher frame rate would not have found either ball; the board cannot go above "
                 "about 2 detector passes a second anyway. The fix promised at 15:52 was never made.",
        "countermeasure": "In approach.py's search: a lowest look that covers the floor from the toes out, and a "
                          "confirmed box beside the body turns the body toward it. Checked by replaying the two "
                          "recorded searches.",
        "countermeasure_zh": "改 approach 的找球：最低头的那一眼要盖住脚前这段地面；身体旁边确认是球的框不再丢掉，而是转过去。用那两次录下的找球过程回放验证",
        "status": "cause_found",
        "next": "agent: after the position-rule change is reviewed and committed (same file)",
    },
    {
        "id": "F17",
        "zh": "球离脚太近时没有可靠的办法（后退会转向、踉跄）",
        "words": [
            {"time": "2026-11-28 15:08",
             "quote": "这个情况应该是往后微调一点位置，后退两步。因为我们的后退其实速度很慢，是可以用于后退的。"},
            {"time": "2026-11-28 15:28",
             "quote": "其实第一次后退的距离已经足够好了 但是它又后退了一次 然后失去平衡 又往前踉跄了两步 现在又太近了"},
        ],
        "problem": "A ball nearer than the bite band ends the try: the flow has no move that takes the body back.",
        "cause_unknown_test": "What the walker does on a backward command on the robot is known from single samples "
                              "only (0 to 3.4 cm of retreat with 11 to 41 deg of turn; the simulator says 9.4 cm at "
                              "-0.20, so the simulator cannot be used for it). The N0R routine carries the rows "
                              "back10 and back20, three repeats each, read but not deciding.",
        "countermeasure": "Avoid it by where the walk stops (F15): the ball is never brought nearer than the band. "
                          "A step back is used only if the N0R rows show a repeatable retreat without a turn.",
        "countermeasure_zh": "靠停点避免（F15）：不把球带到比咬合区更近的地方。只有真机 N0R 的后退数据显示后退可重复且不带转向，才启用后退",
        "status": "open",
        "next": "agent: read the back rows of N0R when it has run",
    },
    {
        "id": "F18",
        "zh": "“直接叼”的判定范围比实测能叼住的范围宽，范围边上的球会白咬一次",
        "words": [
            {"time": NOW,
             "quote": "found by the takeover session while reading the direct flow against the 19 bites",
             "found_by_agent": True},
        ],
        "problem": "The direct flow bites at once for a ball at x 0.057 to 0.105 (seepick.py BITE_X); the 19 bites held "
                   "only at 5.2 to 6.6 cm ahead of the toes (x about 0.080 to 0.097), with one hold further out.",
        "cause": "BITE_X is the old pick window of seepick61 and was not narrowed after the evening's bites: 2 of 2 "
                 "nearer than the band missed (x 0.073, 0.074), 0 of 5 beyond it held with 2 forward falls (x 0.111 "
                 "to 0.115). pick_map's own far limit was lowered to 0.10 that evening; the direct flow's was not.",
        "countermeasure": "BITE_X set from the 19 bites (near edge 0.078, far edge 0.098), in the same change as F15.",
        "countermeasure_zh": "把“直接叼”的前后范围按 19 次实测收到脚尖前约 5 到 7 cm，和 F15 一起改",
        "status": "cause_found",
        "next": "agent: with F15, once seepick.py is released",
    },
    {
        "id": "F19",
        "zh": "合嘴前后右髋侧摆几乎不跟指令（指令变 0.13 弧度，读数不动）",
        "words": [
            {"time": "2026-11-28 19:39",
             "quote": "side note of the previous session's left-pull analysis, never followed up or reported",
             "found_by_agent": True},
        ],
        "problem": "In 12 straight bites the right hip roll read changed +0.001 +- 0.005 rad from 0.5 s before to 0.24 s "
                   "after the jaw-close command while its goal changed -0.126 +- 0.046; the left hip roll moved "
                   "+0.228 against a goal change of +0.094 (analysis-1128/leftpull.json).",
        "cause_unknown_test": "Offline first (running 2026-11-28 20:30): the same joint's tracking in the evening's "
                              "walking and on earlier days' logs, and whether a limit or clamp holds it. If the "
                              "logs cannot tell load from a servo fault: that servo's present load, temperature and "
                              "error flags at the next power-on (no action from Shawn).",
        "countermeasure": "Decided by the test: a servo or zero fault goes to FAULTS.json and is repaired before any "
                          "pick training treats the left pull (F03) as the policy's own.",
        "countermeasure_zh": "先用已有日志查这颗舵机平时跟不跟指令；分不清是负载还是舵机问题的话，下次开机时读它的负载、温度和报错（不需要你动手）",
        "status": "open",
        "next": "agent: read the offline check's result; update F03 if the left pull has a hardware part",
    },
]

OTHER = [
    {"item": "Mac mini scorecard has written no result row since 2026-11-24: scorecard.py line 253 MODEL_BY_DATE still "
             "maps every run since 11-02 to the retired battery-20261104 body, which brain_sim_check refuses. Fixing the "
             "map reruns about 2000 replays (hours of Mac mini CPU).",
     "said": "2026-11-28 15:11 (previous session): 这个没动，试验结束后再处理",
     "owner": "agent", "status": "open",
     "next": "map dates from 2026-11-22 to battery-v2m5-20261121 and let the ledger job rerun when no near-ball "
             "simulation needs the Mac mini"},
    {"item": "The three fixes ChatGPT's review led to (wrong-weights fallback in the Q1 training scripts) are still "
             "uncommitted in microduck-sim/microduck_rl-pick918 (cmu/finetune/residual/q1_hb.py, q1_train.sh, "
             "src/mjlab_microduck/tasks/__init__.py).",
     "said": "2026-11-28 03:48 (previous session): 它的三个修复是 03:34 改在本地的，没提交",
     "owner": "agent", "status": "open", "next": "review and commit before any further pick training"},
    {"item": "Route review of stage Q1 (two residual-training routes, killed) is not written in TRAIN-CONTRACT.json.",
     "said": "hand-over section 5", "owner": "agent", "status": "open",
     "next": "written together with the pick simulator-exam stage (F10)"},
    {"item": "OVERVIEW page (overview.json, OVERVIEW.html) not updated since the evening's results.",
     "said": "hand-over section 2 item 7", "owner": "agent", "status": "open", "next": "after the N1 route review"},
    {"item": "The printed green region (+-6 cm, 3 to 10.5 cm ahead of the toes) is wider than the code's range.",
     "said": "hand-over section 2 item 13", "owner": "agent", "status": "open",
     "next": "reissue the sheet from the code's constants after F18 is changed"},
]


def problems():
    data = json.loads(PROBLEMS.read_text(encoding="utf-8"))
    by_id = {e["id"]: e for e in data["problems"]}
    f08 = by_id["F08"]
    f08.update(cause=F08_CAUSE, countermeasure=F08_CM, countermeasure_zh=F08_CM_ZH, status="in_progress",
               ask_shawn=F08_ASK,
               next="agent: N1 route review in TRAIN-CONTRACT.json; presses into the direct flow (F15); the N0R "
                    "robot routine with Shawn present")
    f01 = by_id["F01"]
    if not any(w["time"] == "2026-11-28 17:47" for w in f01["words"]):
        f01["words"].append({"time": "2026-11-28 17:47", "quote": "这个区域最好能大一点"})
    f11 = by_id["F11"]
    if not any(w["time"] == "2026-11-28 15:50" for w in f11["words"]):
        f11["words"].append({"time": "2026-11-28 15:50", "quote": "什么时候能测端到端 从语音开始"})
    f06 = by_id["F06"]
    if "green sheet" not in f06["next"]:
        f06["next"] += "; the printed green sheet is reissued from the code's range (other_open_items)"
    for e in NEW:
        if e["id"] in by_id:
            by_id[e["id"]].update(e)
        else:
            data["problems"].append(e)
    data["other_open_items"] = OTHER
    data["purpose"] = data["purpose"].split(" Items the hand-over")[0] + (
        " Items the hand-over of 2026-11-28 left open that are not fetch problems are listed under other_open_items.")
    PROBLEMS.write_text(json.dumps(data, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print("problems:", len(data["problems"]), "other_open_items:", len(OTHER))


def hiproll():
    """F19 after the offline check: load, not a servo fault."""
    data = json.loads(PROBLEMS.read_text(encoding="utf-8"))
    e = {x["id"]: x for x in data["problems"]}["F19"]
    e.pop("cause_unknown_test", None)
    e.update(
        cause="Not a servo fault and not a clamp: load. Offline check of 2026-11-28 (analysis-1128/hiproll_check.py "
              "and .json; evening log plus walking logs of 11-23, 11-24 and 11-25): with both feet on the floor both "
              "hip rolls follow their goals poorly on every day checked (gain of read on goal over 0.2 s: right 0.05 "
              "to 0.08, left -0.05 to 0.13 while walking), the same as FAULTS.json T7 of 11-12. In the 19 bite "
              "windows there is no hardware fault row, the supply is 7.0 to 7.4 V, the right servo's current points "
              "at its goal in 96 % of rows and it draws the same current per tick of error as the left (0.41 against "
              "0.40 mA); its read is not pinned (0.02 to 0.12 rad, limit +-0.384). On the 11-24 stand it tracked like "
              "the left (gain 0.45 against 0.42). The error at the jaw close is a median 0.049 rad, the size of the "
              "0.05 rad stiction band walk_brain.py records for loaded leg joints.",
        countermeasure="None needed for the servo. The left pull (F03) stays the pick policy's own command.",
        countermeasure_zh="不是舵机故障，是双脚着地时的负载：两侧髋侧摆平时都跟不紧指令（11-23 起的日志都这样），电流方向和大小正常。不需要处理；"
                          "“合嘴往左拉”（F03）仍然是叼球模型自己的指令",
        status="answered",
        next="agent: none. If a doubt remains, one reading settles it: feet off the floor in stand mode, step the "
             "right hip roll goal by 0.1 rad and read it back (not asked of Shawn now)")
    PROBLEMS.write_text(json.dumps(data, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print("F19 answered")


CONTRACT = BW / "TRAIN-CONTRACT.json"
ARCHIVE = BW / "contract-archive"
N1_REVIEW = {
    "date": "2026-11-28 20:50",
    "by": "Fable, takeover session 6895c7d4 (hand-over near-ball-20261128/HANDOVER-20261128.md)",
    "after_attempt": 1,
    "finding": "Both seeds learned nothing: near_pos_err_m stayed 0.056 m and near_pose about 1.1 per s over iterations "
               "6000 to 6999, mean reward 115 to 108, action std 0.21 (metrics.jsonl of bw-n1-near-s1 on the Mac "
               "mini). The reward had no slope from a stand: its position term pays 0.450 per s for standing, 0.657 "
               "for following 30 % of the way, 2.000 for all of it, and 0.814 for leaning 2 cm with no step "
               "(near-ball-20261128/n1_slope.py). The attempt refutes this reward design, not slow steps as such.",
    "shared_by_both_failures": [
        "one attempt, two seeds, the same recipe: a pose reward added to a walker that stands at these commands, "
        "started from a stand, with the goal pose in the reward only",
        "the route list had rejected the no-training route on robot samples taken with the head moving and moves "
        "back to back (one sample each), which stage N0R was written to repeat cleanly and which never ran",
        "meanwhile the robot code built for this line (seepick --goto and --direct, GOTO_VX 0.08, GOTO_VY 0.07) "
        "commands speeds the deployed walker does not step at, so its moves do nothing without an N1 policy",
    ],
    "mature_routes_reopened": "Route 1 (keep the S3 walker, close each move in the coordinator) is reopened: its "
        "rule-out (step spread above 1.5 cm, more than 2 cm of travel in a turn) was applied to confounded robot "
        "samples. In the simulator the walker's own presses from a quiet stand with the head still are repeatable: vx "
        "0.25 for 0.6, 1.0 and 1.5 s ends 4.5, 8.8 and 13.3 cm ahead, sd 0.4 to 0.5 cm, heading sd about 2.3 deg "
        "(moves_read.json fwd06, fwd10, fwd15). The simulator reads the three robot presses low, so the robot's "
        "numbers come from N0R, to which the rows fwd25 for 1.0 s and vtheta 0.3 for 1.2 s are added, read and not "
        "deciding. With the walk stopped 13 to 22 cm short of the ball a turn's travel no longer reaches the ball. "
        "Route 2 (low-speed training) is deferred; if reopened it is a deceleration from an established gait with "
        "speed tracking relative to the command, not a pose reward from a stand. Routes 3 and 4 unchanged.",
    "decision": "change_route",
    "decides_next": "After N0R: route 1 stands if five repeats of the 1.0 s press span 2.0 cm or less on the robot "
                    "(the bite band is about 1.7 cm deep, FETCH-PROBLEMS.json F15); above 3.5 cm route 2 is "
                    "proposed as a new stage. No training on this line before that.",
    "evidence": [
        "near-ball-20261128/n1_verdict.txt",
        "near-ball-20261128/n1_slope.py",
        "near-ball-20261128/moves_read.json",
        "near-ball-20261128/robot-20261128/FINDINGS.md",
        "q0-20261127/approach_stops_20261127.json",
        "FETCH-PROBLEMS.json (F08, F15)",
    ],
}
ROUTE1_NOTE = ("reopened by the N1 route review of 2026-11-28: the robot samples that ruled it out were taken with the "
               "head moving and moves back to back; N0R measures the presses cleanly and decides")


def contract(write):
    """Archive two large fields no check reads, add the N1 route review, reopen route 1. Tested on a copy first."""
    sys.path.insert(0, str(pathlib.Path.home() / "code/claude-config/scripts"))
    import train_contract_check as tcc
    data = json.loads(CONTRACT.read_text(encoding="utf-8"))
    lines = {L["id"]: L for L in data["lines"]}
    stage = lambda lid, sid: next(s for s in lines[lid]["stages"] if s["id"] == sid)
    # 1. room under the 500 kB limit
    s1 = stage("W", "S1")
    if isinstance(s1.get("stability_scorecard"), dict):
        out = ARCHIVE / "W-S1-stability_scorecard-20261128.json"
        if write:
            out.write_text(json.dumps(s1["stability_scorecard"], ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
        s1["stability_scorecard"] = "moved 2026-11-28 to contract-archive/W-S1-stability_scorecard-20261128.json (full text, unchanged)"
    a = stage("Q", "Q0r")["attempts"][0]
    if not isinstance(a.get("preflight_result"), str):
        out = ARCHIVE / "Q-Q0r-attempt1-preflight_result-20261128.json"
        if write:
            out.write_text(json.dumps(a["preflight_result"], ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
        a["preflight_result"] = "moved 2026-11-28 to contract-archive/Q-Q0r-attempt1-preflight_result-20261128.json (full text, unchanged)"
    # 2. the review
    n1 = stage("N", "N1")
    if not n1.get("route_reviews"):
        n1["route_reviews"] = [N1_REVIEW]
    r1 = lines["N"]["mature_routes"][0]
    if r1["verdict"] == "rejected":
        r1["verdict"], r1["note"] = "used", ROUTE1_NOTE
    r2 = lines["N"]["mature_routes"][1]
    if r2["verdict"] == "used":
        r2["verdict"] = "deferred"
        r2["note"] = "tried as N1 and killed (route review of 2026-11-28); reopened only if N0R shows the presses cannot land in the bite band"
    text = json.dumps(data, ensure_ascii=False, indent=1) + "\n"
    size = len(text.encode("utf-8"))
    trial = BW / ".TRAIN-CONTRACT.trial.json"
    trial.write_text(text, encoding="utf-8")
    try:
        code, found, ready = tcc.check(str(trial), register=False)
    finally:
        trial.unlink()
    print("bytes", size, "check code", code, "ready", ready)
    for p in found:
        print("  ", p)
    if write and code == 0 and size < tcc.MAX_BYTES - 1500:
        CONTRACT.write_text(text, encoding="utf-8")
        print("written")
    elif write:
        sys.exit("not written")


if __name__ == "__main__":
    step = sys.argv[1] if len(sys.argv) > 1 else ""
    if step == "problems":
        problems()
    elif step == "hiproll":
        hiproll()
    elif step == "contract":
        contract(write="--write" in sys.argv)
    else:
        sys.exit(__doc__)
