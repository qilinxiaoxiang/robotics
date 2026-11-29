"""Stage N0R of the battery-walk training contract (extensions/battery-walk-20261122/TRAIN-CONTRACT.json): does the
deployed walking policy answer slow commands on the robot the way the simulator read them in N0?

Runs on the A7Z beside walk_wired.py (brain running, walking policy loaded, the robot standing in walk mode at zero command (the S3 walking policy of the set in force)) with an orange
ball on the floor about 12 cm ahead of the toes (20 cm for fwd25). For every move in MOVES, REPEATS times:
  1. the head goes to seepick's look-down pose at the ball (SeePick.look_at, one SeePick.fix_look) and stays there for
     the whole move: every command written carries the head keys (a command without them sends the head home, and that
     turned the trunk 16 to 24 deg in the stops of 2026-11-28, near-ball-20261128/robot-20261128/FINDINGS.md section 3)
  2. once the head is still and the gyro quiet: the ball's place (median of MEASURE_N standing sightings,
     SeePick.measure in its aim mode: head-still rule, own-foot exception) and the IMU heading
  3. the move's command, rewritten every DT for its seconds; then the zero command with the same head pose
  4. POST_S standing, then until the gyro is quiet; the ball and the heading again
  5. body displacement in the start frame from the two ball sightings (displacement()), heading change from the IMU
The verdict of N0R (verdict()) is printed at the end and written with every repeat to --out (JSON) and a tick trace
(JSONL beside it). Nothing here trains, simulates or moves anything but the commands listed in MOVES.

  ~/.venvs/duck-policy/bin/python robot_slow_moves.py              on the A7Z, walk_wired running, robot standing
  ~/.venvs/duck-policy/bin/python robot_slow_moves.py --dry-run    the plan, no motion
  ~/.venvs/duck-policy/bin/python robot_slow_moves.py --only side20
"""
import argparse
import collections
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import approach as ap  # noqa: E402
import ball_track as bt  # noqa: E402
import duck_posture  # noqa: E402
import seepick as sp  # noqa: E402

# --- N0R pass and kill lines (TRAIN-CONTRACT.json, stage N0R "pass" and "kill") ---------------------------------------
SLOW_ROWS = ("slow_fwd", "slow_side", "slow_turn")
SLOW_MOVE_M = 0.015          # (a) a slow move "stood still": displaced under this (hypot) ...
SLOW_TURN_DEG = 10.0         # ... and turned under this
SLOW_PASS_N = 7              # (a) passes with at least this many of the 9 slow repeats standing still
KILL_MOVE_M = 0.03           # kill: a slow repeat displaced this much or more ...
KILL_N = 5                   # ... in at least this many of the 9
ANCHOR_BANDS = {"side20": ("y", 0.019, 0.057),   # (b) vy 0.20 for 2 s ends 1.9 to 5.7 cm to the left (sim 3.8)
                "fwd25": ("x", 0.022, 0.068)}    # (b) vx 0.25 for 0.6 s ends 2.2 to 6.8 cm forward (sim 4.5)
ANCHOR_PASS_N = 2            # (b) each anchor in its band in at least this many of its 3 repeats
SIM_BACK_CM = {"back10": 0.2, "back20": 9.4}     # read, not deciding: the simulator's retreat for these commands

# --- the move list: (name, vx, vy, vtheta, seconds, repeats, deciding) ------------------------------------------------
# head: "look" holds the look-down pose on the ball through the move (the N0R rows); "home" raises the head to the walk
# default before the move and looks down again after it (the press rows: approach.HEAD_FREE_S, a head-down start does
# not step reliably)
Move = collections.namedtuple("Move", "name vx vy vtheta seconds repeats deciding head", defaults=("look",))
MOVES = (Move("slow_fwd", 0.10, 0.0, 0.0, 2.0, 3, True),
         Move("slow_side", 0.0, 0.10, 0.0, 2.0, 3, True),
         Move("slow_turn", 0.0, 0.0, 0.15, 2.0, 3, True),
         Move("side20", 0.0, 0.20, 0.0, 2.0, 3, True),
         Move("fwd25", 0.25, 0.0, 0.0, 0.6, 3, True),
         Move("back10", -0.10, 0.0, 0.0, 2.0, 3, False),
         Move("back20", -0.20, 0.0, 0.0, 2.0, 3, False))
# --- the press rows (--press): read only, never part of the N0R verdict ----------------------------------------------
# The near-ball moves seepick's direct flow makes with the deployed walker (FETCH-PROBLEMS.json F08, F15; the N1 route
# review in TRAIN-CONTRACT.json): one forward press at vx 0.25 from a quiet stand with the head at the walk default, and
# one short turn at 0.3 rad/s. Five repeats of the 1.0 s press carry the review's decision rule (their span 2.0 cm or
# less: the press route stands; over 3.5 cm: slow-step training is proposed). Left and right turns alternate, so the
# ball comes back to the middle without the person. The simulator's reading (moves_read.json, 10 seeds): 0.6 s 4.5 cm,
# 1.0 s 8.8 cm, sd 0.4 to 0.5 cm; it read three logged robot presses low, so it is printed beside, not used.
_TURN_L, _TURN_R = (Move("turnL12", 0.0, 0.0, 0.3, 1.2, 1, False, "home"),
                    Move("turnR12", 0.0, 0.0, -0.3, 1.2, 1, False, "home"))
PRESS_MOVES = (Move("press06h", 0.25, 0.0, 0.0, 0.6, 3, False, "home"),
               Move("press10h", 0.25, 0.0, 0.0, 1.0, 5, False, "home"),
               _TURN_L, _TURN_R, _TURN_L, _TURN_R, _TURN_L, _TURN_R)
PRESS_SIM = {"press06h": ("dx", 4.5), "press10h": ("dx", 8.8), "turnL12": ("dturn_deg", 20.6), "turnR12": ("dturn_deg", -20.6)}
PRESS_EXPECT_M = {"press06h": 0.045, "press10h": 0.088}   # m: where the ball is looked for after a head-home press
PRESS_SPAN_OK_CM, PRESS_SPAN_BAD_CM, PRESS_RULE_ROW = 2.0, 3.5, "press10h"   # the N1 route review's decision rule
ZONE_Y_TURN = 0.10              # m: the side zone for the turn rows: a 20 deg turn leaves a ball 17.5 cm ahead 6 cm to the side,
#                                 and the next, opposite turn brings it back; ZONE_Y would ask for it to be put back each time
HOME_SETTLE_S = 0.6             # s standing with the head at the walk default before a "home" move starts

# --- the routine ------------------------------------------------------------------------------------------------------
BALL_NEAR_X = 0.175             # m, foot frame (origin on the floor under the trunk): where the ball lies for most rows
BALL_FAR_X = 0.255              # m, foot frame: for fwd25, which walks toward it
BALL_X = {"fwd25": BALL_FAR_X, "press06h": BALL_FAR_X, "press10h": BALL_FAR_X}  # rows not named here use BALL_NEAR_X
ZONE_X, ZONE_Y = 0.04, 0.06     # m: before a repeat the ball must lie within this of the row's place (x) and of the
#                                 middle (y); further (the anchors walk it away) the person puts it back first
LOOK_AHEAD = {"back20": 0.045}  # m: the move's head pose looks this much beyond the ball, so a ball the move carries
#                                 away (the simulator retreats 9.4 cm at -0.20) stays in the picture: start and end then
#                                 sit about equally either side of its middle (a look-down picture holds about 10 cm,
#                                 fact camera_floor_view_standing in CURRENT-STATE.json)
# Looking for the ball: first at the expected place, then seepick's standing look sweep from there outward
# (seepick.sweep_looks: looks covering the floor from behind the toes to seepick.SWEEP_FAR_X), see find()
DT = 0.05                       # s: one tick; commands are rewritten every tick, seepick's main-loop rate
CMD_SAFE_S = 2.0                # s: the brain's last commands this long must all be the zero walk command (S3 walking policy)
MEASURE_N = sp.AIM_N            # standing sightings per ball measurement (median)
MEASURE_S = 4.0                 # s allowed for them
SETTLE_MAX_S = 4.0              # s at most waiting for a still head and a quiet gyro before a measurement
POST_S = 2.0                    # s standing after a move before the quiet check
QUIET_MAX_S = 5.0               # s more at most waiting for the quiet gyro after POST_S
FIRST_STATE_S = 1.0             # s at most waiting for the first brain row at start (pickrun 1128-191959 refused with the
#                                 brain running: the tail had read nothing yet when the Enter came at once)
STALE_S = 0.5                   # s without a fresh brain state: stop
PLACE_TRIES = 3                 # placements of the ball the person is asked for before the run gives up
# --self-place (Shawn 2026-11-28 21:07, robot on the floor with nobody to move the ball: "你自己部署和玩吧 ... 别撞墙就行 现在
# 周围一米都没东西 球在地上 ... 可以通过一系列的方法自己做一下localization"): the duck brings itself to the ball instead of the
# ball being put before it. The ball is the landmark: every placing move is one of the walker's robot-tested commands
# (forward at seepick.PRESS_VX, a turn in place at seepick.PRESS_VTH closed on the IMU heading), and the duck never goes
# further from the ball than SELF_AWAY_MAX_M, so it stays inside the clear floor around the ball.
SELF_ZONE = (-0.02, 0.06)       # m: the ball may lie from this much nearer to this much further than the row's place
SELF_TRIES = 8                  # placing moves for one row before the run gives up
SELF_TURN_MIN = math.radians(8)  # rad: a ball off to the side is faced only when its bearing is at least this
SELF_PRESS_GAIN = 0.75          # the simulator's press table read this much short of the robot's logged presses, so a
#                                 placing press is timed for the gap times this (it is measured afterwards either way)
SELF_BACK_AIM = 0.03            # m: stepping away aims this much beyond the row's place
SELF_AWAY_MAX_M = 0.45          # m: no placing move is planned that would leave the ball further than this
SELF_TURN_LIMIT = 1.5           # a placing turn's time limit is this x angle / seepick.PRESS_TURN_REAL + 2 s
# --- the ball track (ball_track.BallTrack): every camera frame during a move and the standing after it --------------
# Robot 2026-11-28 about 21:50: a backward move (vx -0.30, 1.5 s) knocked the ball, it rolled away in front of the
# camera, and the routine, which measured only standing and looked at nothing during the move, said "动完后看不到球".
# Now each tick of a move and of the standing after it reads the detector (SeePick.measure, seepick's walking rules
# while moving, its aim rules while standing), the sighting goes into the track, and when the measurement after the
# move sees no ball, find() looks where the track says the ball rolled to, then along the bearing it left on, and
# only then sweeps.
TRACK_MOVE_PHASE = "goto"       # SeePick.measure's phase on a moving tick: head-still rule, only a box from this frame
TRACK_STAND_PHASE = "aim"       # ... on a standing tick after the move: SlowMoves.measure's own rules
TRACK_LOOK_MAX_R = 0.40         # m: a track look further from the trunk than this is pulled in to this range (the
#                                 look-down pose is made for the floor near the feet; seepick's sweep ends at 0.25)
TRACK_LOOK_SAME_M = 0.05        # m: a track look this near one already in the list is not taken again
BEARING_STEP_M = sp.LOOK_DEPTH_M - sp.SWEEP_OVERLAP_M   # m: spacing of the looks along the leaving bearing (one look's
#                                 stretch minus the overlap, as the sweep)
ROLL_SPEED_M_S = 0.15           # m/s: a track faster than this (by its speed minus two sigma) is the ball rolling by
#                                 itself: the duck's own fastest move here, press10h, moves the ball in the foot frame by
#                                 8.8 cm in 1 s. The repeat's displacement then has no still landmark and is not counted
HEAD_KEYS = ("head_pitch", "head_yaw", "neck_pitch")
HEAD_DOWN_SIGN = {"neck_pitch": -1.0, "head_pitch": 1.0}   # the sign of a joint's move that lowers the head. Only lowering
#                                 is ramped; raising goes out at once. Robot 2026-11-28 r05 and r09 fell forward right after
#                                 the pick's hand-back: the trunk was already 18 deg nose down and the raise was ramped up
#                                 from the drooping neck reading (-0.57), holding the head low; before the ramp (t01, t02b)
#                                 the raise went out at once and neither fell. Shawn: "叼完可以把头抬起来 ... 对保持平衡不利"
HEAD_RATE = 1.1                 # rad/s per head joint: every head command is ramped to its target at most this fast.
#                                 Robot 2026-11-28 pick_map t01/t02b: the first look jumped the neck command 0.35 -> -0.75
#                                 in one tick (the brain's head EMA reaches it in about 0.3 s) and the hand-back jumped
#                                 it back (gyro 2.5 rad/s); Shawn: "往前低头太猛 导致一低头就失去平衡往前走几步找平衡".
#                                 0.35 (about 3 s for the look-down) was calm (r01 gyro 0.28) but "3s也有点太长了": 0.55, about 2 s;
#                                 then "低头变成1s 2s还是慢 除了低头速度 其他都不要限制": 1.1 (the 1.1 rad look-down in 1 s)


class Abort(Exception):
    """Ends the run. write: whether the zero command may still be written (False once the brain left walk mode)."""

    def __init__(self, why, write=True):
        super().__init__(why)
        self.why, self.write = why, write


def displacement(start, end):
    """Body displacement (dx forward, dy left, m) in the START frame and heading change (rad, left +).

    The ball lies still on the floor. b_s is its place in the start frame, b_e in the end frame, and the end frame sits at
    d in the start frame, turned by dpsi = wrap(yaw_end - yaw_start). Then b_e = R(-dpsi) (b_s - d), so
        d = b_s - R(dpsi) b_e,
    the start ball minus the end ball rotated back by the yaw change. approach.rotate(x, y, a) expresses a point in a
    frame turned by a, so R(dpsi) b_e = approach.rotate(b_e, -dpsi)."""
    dpsi = ap.wrap(end["yaw"] - start["yaw"])
    ex, ey = ap.rotate(end["x"], end["y"], -dpsi)
    return start["x"] - ex, start["y"] - ey, dpsi


def press_summary(reps):
    """Per press row (PRESS_MOVES names): the valid repeats' forward and turn readings with median and span, the
    simulator's number beside, and the decision of the N1 route review on PRESS_RULE_ROW. table: (seconds, median m)
    of the forward presses, the calibration seepick's direct flow reads (--press-table)."""
    names = []
    for m in PRESS_MOVES:
        if m.name not in names:
            names.append(m.name)
    rows, table = {}, []
    for name in names:
        rs = [r for r in reps if r["name"] == name]
        if not rs:
            continue
        key, sim = PRESS_SIM[name]
        ok = [r for r in rs if r["valid"]]
        used = ok if key == "dx" else [r for r in rs if r.get("dturn_deg") is not None]   # the turn needs no ball
        vals = [r[key] * (100.0 if key == "dx" else 1.0) for r in used]
        row = dict(run=len(rs), valid=len(used), unit="cm" if key == "dx" else "deg", values=[round(v, 2) for v in vals],
                   sim=sim, seconds=rs[0]["seconds"])
        if vals:
            row.update(median=round(float(np.median(vals)), 2), span=round(max(vals) - min(vals), 2),
                       side_cm=[round(r["dy"] * 100, 2) for r in ok],
                       turn_deg=[round(r["dturn_deg"], 1) for r in ok],
                       fwd_cm=[round(r["dx"] * 100, 2) for r in ok])
            if key == "dx":
                table.append([rs[0]["seconds"], round(float(np.median(vals)) / 100.0, 4)])
        rows[name] = row
    rule = rows.get(PRESS_RULE_ROW)
    decision = None
    if rule and rule["valid"] >= 5:
        decision = ("press route stands" if rule["span"] <= PRESS_SPAN_OK_CM else
                    "propose slow-step training" if rule["span"] > PRESS_SPAN_BAD_CM else "between the two lines")
    return dict(rows=rows, table=sorted(table), rule_row=PRESS_RULE_ROW, decision=decision)


def stand_safe(cmd):
    """The zero walk command: walk mode at zero command runs the set's S3 walking policy (its stand61.onnx slot holds
    the same file; the old stand61 is retired). "stand" (the open-loop stand) is not safe: the duck fell in it."""
    return (isinstance(cmd, dict) and cmd.get("mode") == "walk"
            and all(abs(float(cmd.get(k, 0) or 0)) < 1e-6 for k in ("vx", "vy", "vtheta")))


def verdict(reps):
    """N0R from the repeat records (dicts with name, valid, dx, dy, dturn_deg). Invalid repeats count as not standing
    still and not in band. A run that lacks a deciding row is INCOMPLETE (KILL is still decided on the 9 slow repeats)."""
    by = collections.defaultdict(list)
    for r in reps:
        by[r["name"]].append(r)
    slow = [r for n in SLOW_ROWS for r in by[n]]
    n_slow = sum(m.repeats for m in MOVES if m.name in SLOW_ROWS)
    still = [r for r in slow if r["valid"] and math.hypot(r["dx"], r["dy"]) < SLOW_MOVE_M and abs(r["dturn_deg"]) < SLOW_TURN_DEG]
    crept = [r for r in slow if r["valid"] and math.hypot(r["dx"], r["dy"]) >= KILL_MOVE_M]
    a = len(still) >= SLOW_PASS_N
    want = {m.name: m.repeats for m in MOVES}   # a row that is not in MOVES does not count toward the verdict
    anchors = {}
    for name, (axis, lo, hi) in ANCHOR_BANDS.items():
        if name not in want:
            continue
        rs = by[name]
        inside = [r for r in rs if r["valid"] and lo <= r["d" + axis] <= hi]
        anchors[name] = dict(run=len(rs), in_band=len(inside), ok=len(inside) >= ANCHOR_PASS_N,
                             band_cm=[lo * 100, hi * 100], axis=axis)
    b = all(v["ok"] for v in anchors.values())
    complete = len(slow) == n_slow and all(v["run"] == want[k] for k, v in anchors.items())
    if len(crept) >= KILL_N:
        overall = "KILL"
    elif not complete:
        overall = "INCOMPLETE"
    else:
        overall = "PASS" if a and b else "FAIL"
    back = {n: [round(-r["dx"] * 100, 1) if r["valid"] else None for r in by[n]] for n in SIM_BACK_CM}
    return dict(overall=overall, slow_still=len(still), slow_crept=len(crept), slow_run=len(slow), a=a,
                anchors=anchors, b=b, back_retreat_cm=back, sim_back_cm=dict(SIM_BACK_CM))


class SlowMoves:
    """The routine. pk is a seepick.SeePick used for its camera measurement and head aiming only (never stepped);
    state / state_at / raw_send / now are the brain's (fakes in test_robot_slow_moves.py). recent_cmds() -> the brain's
    commands of the last CMD_SAFE_S as dicts {"mode": row mode, "cmd": command in force} (plus the control file's).
    sleep(dt) waits one tick, ask(prompt) waits for Enter, say(line) prints a line for the person at the robot."""

    def __init__(self, pk, state, raw_send, recent_cmds, now, sleep, ask, say, moves=MOVES, self_place=False, from_here=False,
                 track=True):
        self.pk, self.state, self.raw_send, self.recent_cmds = pk, state, raw_send, recent_cmds
        self.tracking = track          # False: no sightings during moves and no track looks (the routine as before)
        self.track = bt.BallTrack()    # the ball's track in the moving foot frame (constants block "the ball track")
        self.see = None                # SeePick.measure phase for a sighting on every tick, or None: no sighting
        self.found_by = None           # which look of the last find() showed the ball: expected, track, bearing, sweep
        self.rolled = False            # the track saw the ball roll by itself since the current repeat's move began
        self.self_place = self_place   # the duck places itself at the ball; nobody is asked (constants block)
        self.from_here = from_here     # --from-here: every repeat starts with the ball wherever it is seen
        self.placing = []              # the placing moves made, for the result file
        self.now, self.sleep, self.ask, self.say, self.moves = now, sleep, ask, say, tuple(moves)
        self.head = None          # the head pose every command carries
        self.ball = None          # the last measured ball (dict x, y, yaw) or None when it has to be placed
        self.placed_x = None      # where the person was last asked to put it (foot-frame x)
        self.want_ball = None     # (x, y) foot frame of the current placement ask (tests read it)
        self.reps, self.ticks = [], []
        self.fresh_t, self.rock_t = None, -1e9
        self.where = ("setup", 0, "")
        self.sent_any = False
        self.result = None
        self.toe = sp.TOE_X       # m, foot frame: the toe line; run() replaces it with this stance's (seepick.toe_line)
        self.head_sent = None     # the head pose last written (ramped); None after a non-walk command: start from the joints

    # --- commands --------------------------------------------------------------------------------------------------
    def send(self, cmd):
        """Every command is a walk command carrying the head keys; anything else is refused before it is written."""
        head = cmd.get("head") or {}
        if cmd.get("mode") != "walk" or any(k not in head for k in HEAD_KEYS):
            raise ValueError(f"refused a command without the head pose: {cmd}")
        cmd = dict(cmd, head=self.ramp_head(head))
        self.raw_send(cmd)
        self.sent_any = True
        self.ticks.append(dict(t=self.now(), where=list(self.where), sent=cmd))

    def ramp_head(self, target):
        """target moved toward from the last written head: a lowering move by at most HEAD_RATE * DT per joint, a raising
        move and any head_yaw move at once (Shawn: only the look-down speed is limited)."""
        cur = self.head_sent
        if cur is None:
            st = self.state()
            q = (st or {}).get("q") or {}
            cur = {k: float(q[k]) if q.get(k) is not None else float(target[k]) for k in HEAD_KEYS}
        step = HEAD_RATE * DT
        out = dict(target)
        for k in HEAD_KEYS:
            d = float(target[k]) - cur[k]
            down = HEAD_DOWN_SIGN.get(k)
            if down is None or d * down <= 0:
                out[k] = round(float(target[k]), 4)   # raising the head: at once (HEAD_DOWN_SIGN)
            else:
                out[k] = round(cur[k] + max(-step, min(step, d)), 4)
        self.head_sent = {k: out[k] for k in HEAD_KEYS}
        return out

    def head_ramping(self):
        return bool(self.head and self.head_sent and any(abs(float(self.head[k]) - self.head_sent[k]) > 1e-3
                                                         for k in HEAD_KEYS))

    def head_home(self, max_s=4.0):
        """Stand at zero command until the ramped head command has reached self.head (at most max_s). Shawn 2026-11-28:
        "叼完可以把头抬起来 不需要一直低着头 对保持平衡不利" (the run ended with the ramp frozen part way down)."""
        t0 = self.now()
        while self.head_ramping() and self.now() - t0 < max_s:
            self.tick(self.zero_cmd())

    def zero_cmd(self):
        return {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0, "head": dict(self.head)}

    def move_cmd(self, m):
        return {"mode": "walk", "vx": m.vx, "vy": m.vy, "vtheta": m.vtheta, "for_s": ap.CMD_FOR_S, "head": dict(self.head)}

    def stop(self, write=True):
        """The zero command with the head pose in force, written first on every way out (if anything was written)."""
        if write and self.sent_any and self.head:
            if self.head_sent:   # hold the head where the ramp has it; no jump on the way out
                self.head = dict(self.head, **self.head_sent)
            self.raw_send(self.zero_cmd())
            self.ticks.append(dict(t=self.now(), where=list(self.where), sent=self.zero_cmd(), stop=True))

    # --- one tick --------------------------------------------------------------------------------------------------
    def check(self, st):
        now = self.now()
        if st is not None and now - st["t"] <= ap.STATE_MAX_AGE_S:
            self.fresh_t = now
        elif self.fresh_t is None or now - self.fresh_t > STALE_S:
            raise Abort("大脑状态没有更新（walk_wired 日志停了）")
        if st is None:
            return
        if st["mode"] != "walk":
            raise Abort(f"大脑离开了走路模式（现在是 {st['mode']}）", write=False)
        gz = st["gb"][2]
        if gz >= duck_posture.UPRIGHT_GZ:
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, -gz))))
            raise Abort(f"机器人没站直（倾斜 {tilt:.0f}°）")
        g = st.get("gyro")
        if g is not None and math.sqrt(sum(v * v for v in g)) > ap.STILL_GYRO:
            self.rock_t = now

    def tick(self, cmd):
        """One tick: read the state, check it, write cmd, wait DT. Returns the state read."""
        st = self.state()
        self.check(st)
        if self.see and st is not None:
            self.sight(st)
        self.send(cmd)
        if st is not None:
            self.ticks.append(dict(t=self.now(), where=list(self.where), mode=st["mode"], yaw=st.get("yaw"),
                                   gb=list(st["gb"]), gyro=st.get("gyro"),
                                   head_q={k: st["q"].get(k) for k in HEAD_KEYS}))
        self.sleep(DT)
        return st

    # --- the ball track --------------------------------------------------------------------------------------------
    def sight(self, st):
        """One tick's detector reading into the track: SeePick.measure in phase self.see (the same detector, the same
        pixel-to-floor projection and box rules as measure()). Returns the sighting or None."""
        pk = self.pk
        if pk.phase != self.see:
            pk.phase, pk.t_phase = self.see, self.now()
        m = pk.measure(st)
        self.feed(m)
        return m

    def feed(self, m):
        """A SeePick.measure result (dict x, y, t capture time, cut) or None into the track; a sighting is written to
        the trace (key "track") with what the track made of it."""
        if not self.tracking:
            return
        if m is None:
            self.track.update(self.now(), None)
            return
        r = self.track.update(m["t"], (m["x"], m["y"]), cut=bool(m.get("cut")))
        s = self.track.state()
        if r["taken"] and s and s["n"] >= 2 and s["speed"] - 2.0 * s["speed_sd"] > ROLL_SPEED_M_S:
            self.rolled = True
        self.ticks.append(dict(t=self.now(), where=list(self.where), track=dict(
            t_cap=m["t"], x=round(m["x"], 4), y=round(m["y"], 4), cut=bool(m.get("cut")), phase=self.pk.phase,
            taken=r["taken"], why=r["why"], d2=None if r["d2"] is None else round(r["d2"], 2), est=s)))

    def track_hint(self, since):
        """The track's search hint now, when the track has a sighting at or after time `since` (the move's start);
        None otherwise (nothing was seen during the move: the looks are the routine's own)."""
        if not self.tracking or self.track.t is None or self.track.t < since:
            return None
        return self.track.search_hint(self.now())

    def hint_looks(self, hint):
        """Floor points to look at for a track hint, in order: where the track predicts the ball now, then along the
        bearing it left on from where it was last seen, one look's stretch apart. Points are pulled in to
        TRACK_LOOK_MAX_R; a point behind the lowest look's bottom edge cannot be looked at and is left out."""
        if not hint:
            return []
        pts = [("track", hint["x"], hint["y"])]
        if hint.get("bearing_rad") is not None:
            b, (lx, ly) = hint["bearing_rad"], hint["last"]
            for k in range(1, 20):
                px, py = lx + k * BEARING_STEP_M * math.cos(b), ly + k * BEARING_STEP_M * math.sin(b)
                if math.hypot(px, py) > TRACK_LOOK_MAX_R + BEARING_STEP_M:
                    break
                pts.append(("bearing", px, py))
        out = []
        for kind, px, py in pts:
            r = math.hypot(px, py)
            if r > TRACK_LOOK_MAX_R:
                px, py = px * TRACK_LOOK_MAX_R / r, py * TRACK_LOOK_MAX_R / r
            if px < sp.LOWEST_LOOK_X[0]:
                continue
            if any(math.hypot(px - qx, py - qy) < TRACK_LOOK_SAME_M for _, qx, qy in out):
                continue
            out.append((kind, px, py))
        return out

    def head_still(self, st):
        was = self.pk.state_at(self.now() - sp.HEAD_STILL_DT)
        return was is None or all(abs(st["q"][k] - was["q"][k]) <= sp.HEAD_STILL_RAD for k in HEAD_KEYS)

    def quiet(self):
        return self.now() - self.rock_t >= ap.STILL_S

    def stand_until_still(self, min_s, max_s):
        t0 = self.now()
        while True:
            st = self.tick(self.zero_cmd())
            if self.head_ramping():   # the settle starts once the head command has reached its target
                t0 = self.now()
                continue
            el = self.now() - t0
            if st is not None and el >= min_s and self.head_still(st) and self.quiet():
                return True
            if el >= max_s:
                return False

    # --- the ball --------------------------------------------------------------------------------------------------
    def aim(self, x, y=0.0):
        """Seepick's look-down pose at the floor point (x, y), corrected once from the joints as they read. y 0: no head
        yaw (approach.HEAD_YAW_WALK: the "look" moves step with the head straight); a side offset (the "home" rows,
        whose head is raised before the move) turns the head toward the point."""
        st = self.state()
        self.check(st)
        self.pk.head = dict(self.pk.look_at(st, x, y), **({} if y else {"head_yaw": 0.0}))
        self.head = dict(self.pk.head)
        self.stand_until_still(sp.SETTLE_S, sp.SETTLE_S + SETTLE_MAX_S)
        st = self.state()
        self.check(st)
        if self.pk.fix_look(st, x, y):
            self.pk.head = dict(self.pk.head, **({} if y else {"head_yaw": 0.0}))
            self.head = dict(self.pk.head)
            self.stand_until_still(sp.AIM_FIX_SETTLE_S, sp.AIM_FIX_SETTLE_S + SETTLE_MAX_S)

    def measure(self):
        """Median of MEASURE_N standing sightings (seepick's aim-mode measurement) and of the IMU heading over them, or
        None. The head stays as it is."""
        self.stand_until_still(0.0, SETTLE_MAX_S)
        pk = self.pk
        pk.phase, pk.t_phase = "aim", self.now()   # its aim rules: head still, own-foot exception, no box older than this
        meas, yaws, t0 = [], [], self.now()
        while len(meas) < MEASURE_N and self.now() - t0 < MEASURE_S:
            st = self.state()
            self.check(st)
            if st is not None:
                yaws.append(st.get("yaw", 0.0))
                m = pk.measure(st)
                self.feed(m)
                if m is not None:
                    meas.append(m)
            self.send(self.zero_cmd())
            self.sleep(DT)
        if len(meas) < MEASURE_N:
            return None
        y0 = yaws[0]
        yaw = ap.wrap(y0 + float(np.median([ap.wrap(y - y0) for y in yaws])))
        return dict(x=float(np.median([m["x"] for m in meas])), y=float(np.median([m["y"] for m in meas])),
                    yaw=yaw, n=len(meas))

    def find(self, x, y=0.0, hint=None, skip_first=False):
        """Look for the ball at foot-frame (x, y), then (with a track hint) where the track predicts it and along the
        bearing it left on (hint_looks), then through seepick's look sweep from x outward at that side, and measure
        it; None when no look shows it. skip_first: the look at (x, y) was just measured and showed nothing.
        self.found_by says which look showed it."""
        looks = [] if skip_first else [("expected", x, y)]
        looks += self.hint_looks(hint)
        looks += [("sweep", lx, y) for lx in sp.sweep_looks(x, skip_x=x)]
        self.found_by = None
        for kind, lx, ly in looks:
            self.aim(lx, ly)
            b = self.measure()
            if b is not None:
                self.found_by = kind
                return b
        return None

    # --- --self-place: the duck goes to the ball ---------------------------------------------------------------------
    def walk_home(self, vx, vth, seconds=None, angle=None):
        """One placing move with the head at the walk default: forward for seconds, or a turn in place by angle (rad,
        left +) closed on the IMU heading (seepick's press turn: a reading that jumps is not used, and the command ends
        PRESS_TURN_LEAD early or at the time limit). Stands until quiet after it. Returns the heading change (rad)."""
        self.head = {j: ap.DEFAULT_HEAD[j] for j in HEAD_KEYS}
        self.stand_until_still(HOME_SETTLE_S, HOME_SETTLE_S + SETTLE_MAX_S)
        st = self.state()
        last = st.get("yaw") if st is not None else None
        done, t0 = 0.0, self.now()
        limit = seconds if angle is None else abs(angle) / sp.PRESS_TURN_REAL * SELF_TURN_LIMIT + 2.0
        self.see = TRACK_MOVE_PHASE if self.tracking else None
        while self.now() - t0 < limit:
            if angle is not None and abs(angle) - abs(done) <= sp.PRESS_TURN_LEAD:
                break
            st = self.tick({"mode": "walk", "vx": vx, "vy": 0.0, "vtheta": vth, "for_s": ap.CMD_FOR_S,
                            "head": dict(self.head)})
            if st is not None and st.get("yaw") is not None and st.get("ok", True):
                if last is not None and abs(ap.wrap(st["yaw"] - last)) <= sp.PRESS_YAW_JUMP:
                    done += ap.wrap(st["yaw"] - last)
                    last = st["yaw"]
                elif last is None:
                    last = st["yaw"]
        t1 = self.now()
        self.see = TRACK_STAND_PHASE if self.tracking else None
        try:
            while self.now() - t1 < POST_S:
                st = self.tick(self.zero_cmd())
                if st is not None and st.get("yaw") is not None and st.get("ok", True) and last is not None \
                        and abs(ap.wrap(st["yaw"] - last)) <= sp.PRESS_YAW_JUMP:
                    done += ap.wrap(st["yaw"] - last)   # the coast after the command counts
                    last = st["yaw"]
            self.stand_until_still(0.0, QUIET_MAX_S)
        finally:
            self.see = None
        return done

    def zone_x(self, x):
        return (x + SELF_ZONE[0], x + SELF_ZONE[1]) if self.self_place else (x - ZONE_X, x + ZONE_X)

    def place_self(self, x, why, m=None):
        """Bring the duck to where the ball lies at foot-frame x within SELF_ZONE and within the row's side zone:
        face the ball when it is off to the side, a forward press when it is too far, and when it is too near a half
        turn, a forward press and the other half turn the same way (a full turn, so the creep of the turns closes on
        itself). The ball is measured standing after every move. Abort when it is lost or after SELF_TRIES moves."""
        lo, hi = self.zone_x(x)
        side = ZONE_Y_TURN if m is not None and m.vtheta and not (m.vx or m.vy) and m.head == "home" else ZONE_Y
        b = self.ball
        self.say(f"{why}：自己摆位（球要在脚坐标 x {lo * 100:.1f} 到 {hi * 100:.1f} cm，左右 {side * 100:.0f} cm 内）")
        for k in range(SELF_TRIES + 1):
            self.where = ("self_place", k, "look")
            if b is None:
                b = self.find(x)
                if b is None:
                    raise Abort("自己摆位时看不到球")
            if lo <= b["x"] <= hi and abs(b["y"]) <= side:
                self.say(f"摆好了：球在脚尖前 {(b['x'] - self.toe) * 100:.1f} cm，左 {b['y'] * 100:+.1f} cm")
                return b
            if k == SELF_TRIES:
                break
            bearing = math.atan2(b["y"], b["x"])
            rng = math.hypot(b["x"], b["y"])
            self.where = ("self_place", k, "move")
            if abs(b["y"]) > side and abs(bearing) >= SELF_TURN_MIN:
                # always to the left, the long way round for a ball on the right: the right turn in place walks
                # forward (robot 2026-11-28 21:16: a 2.3 s right turn ended with the ball, 19 cm ahead before it,
                # between the toes; Shawn 2026-11-21 "右转会朝前走")
                done = self.walk_home(0.0, sp.PRESS_VTH, angle=bearing if bearing > 0 else 2 * math.pi + bearing)
                ex, ey = ap.rotate(b["x"], b["y"], ap.wrap(done))
                kind, arg = "face", math.degrees(bearing)
            elif b["x"] > hi:
                gap = b["x"] - (x + SELF_ZONE[1] / 2)
                sec = sp.press_seconds(gap * SELF_PRESS_GAIN, sp.PRESS_TABLE_SIM) or sp.PRESS_S[0]
                done = self.walk_home(sp.PRESS_VX, 0.0, seconds=sec)
                ex, ey = ap.rotate(b["x"] - gap, b["y"], done)
                kind, arg = "forward", sec
            else:
                gap = min(x + SELF_BACK_AIM, SELF_AWAY_MAX_M) - b["x"]
                sec = sp.press_seconds(gap * SELF_PRESS_GAIN, sp.PRESS_TABLE_SIM) or sp.PRESS_S[0]
                d1 = self.walk_home(0.0, sp.PRESS_VTH, angle=math.pi)
                self.walk_home(sp.PRESS_VX, 0.0, seconds=sec)
                d2 = self.walk_home(0.0, sp.PRESS_VTH, angle=2 * math.pi - d1)
                ex, ey = ap.rotate(b["x"] + gap, b["y"], ap.wrap(d1 + d2))
                kind, arg = "away", sec
            self.where = ("self_place", k, "find")
            was = b
            b = self.find(max(ex, sp.SWEEP_XS[0]), ey)
            self.placing.append(dict(t=self.now(), row=None if m is None else m.name, kind=kind, arg=arg,
                                     before=[was["x"], was["y"]], expect=[ex, ey],
                                     after=None if b is None else [b["x"], b["y"]]))
            self.say(f"  摆位 {kind} {arg:.2f}: 球 {was['x'] * 100:.1f},{was['y'] * 100:+.1f} → "
                     + ("看不到" if b is None else f"{b['x'] * 100:.1f},{b['y'] * 100:+.1f}") + " cm（脚坐标）")
            if b is None:
                raise Abort(f"自己摆位（{kind}）后看不到球")
        raise Abort(f"自己摆位 {SELF_TRIES} 次后球仍不在位置上")

    def place(self, x, why, warn="", m=None):
        """Ask the person to put the ball at foot-frame (x, 0) and find it; Abort after PLACE_TRIES. With --self-place
        the duck goes to the ball instead (place_self)."""
        if self.from_here:
            b = self.find(x)
            if b is None:
                raise Abort(f"{why}：看不到球（--from-here 不摆位）")
            return b
        if self.self_place:
            self.placed_x = x
            return self.place_self(x, why, m)
        for k in range(PLACE_TRIES):
            self.want_ball = (x, 0.0)
            self.ask(f"{why}{warn}：把球放到脚尖正前方约 {(x - self.toe) * 100:.0f} cm，放好按回车")
            self.track.reset()   # the person moved the ball: the old track says nothing about it
            self.placed_x = x
            b = self.find(x)
            if b is not None:
                self.say(f"看到球了：脚尖前 {(b['x'] - self.toe) * 100:.1f} cm，左 {b['y'] * 100:+.1f} cm")
                return b
            why = f"没看到球（第 {k + 1} 次）"
        raise Abort(f"连续 {PLACE_TRIES} 次放球后都没看到球")

    def in_zone(self, b, x, m=None):
        side = ZONE_Y_TURN if m is not None and m.vtheta and not (m.vx or m.vy) and m.head == "home" else ZONE_Y
        lo, hi = self.zone_x(x)
        return b is not None and lo <= b["x"] <= hi and abs(b["y"]) <= side

    # --- checks before anything moves ------------------------------------------------------------------------------
    def preflight(self):
        """None when the run may start, else the Chinese reason it may not. Nothing moves before this passes."""
        rows = self.recent_cmds()
        if not rows:
            return f"读不到大脑最近 {CMD_SAFE_S:.0f} 秒的命令，不开始"
        bad = [r for r in rows if r.get("mode") not in (None, "walk") or not stand_safe(r.get("cmd"))]
        if bad:
            return f"大脑最近 {CMD_SAFE_S:.0f} 秒的命令不是原地站立（例如 {bad[-1]}），不开始"
        st, t0 = self.state(), self.now()
        while (st is None or self.now() - st["t"] > ap.STATE_MAX_AGE_S) and self.now() - t0 < FIRST_STATE_S:
            self.sleep(DT)   # the log tail opens at the end of the file: the first row arrives a tick later
            st = self.state()
        if st is None or self.now() - st["t"] > ap.STATE_MAX_AGE_S:
            return "大脑状态没有更新（walk_wired 没在跑？），不开始"
        if st["mode"] != "walk":
            return f"大脑不在走路模式（现在是 {st['mode']}），不开始"
        label, nums = duck_posture.classify(st["gb"], [st["q"][n] for n in duck_posture.NAMES])
        if label != "standing":
            return f"机器人没有站着（{label}，倾斜 {nums['tilt_deg']}°），不开始"
        return None

    # --- the moves -------------------------------------------------------------------------------------------------
    def run_rep(self, m, k):
        x = BALL_X.get(m.name, BALL_NEAR_X)
        self.where = (m.name, k, "start")
        if not self.in_zone(self.ball, x, m) and not (self.from_here and self.ball is not None):
            self.ball = self.place(x, f"{m.name} 第{k}次前球不在位置上" if self.ball else f"{m.name} 第{k}次前没看到球", m=m)
        self.aim(self.ball["x"] + LOOK_AHEAD.get(m.name, 0.0), self.ball["y"] if m.head == "home" else 0.0)
        start = self.measure()
        tries = 0
        while start is None:
            tries += 1
            if tries > PLACE_TRIES:
                raise Abort(f"{m.name} 第{k}次开始前一直看不到球")
            self.ball = None
            self.ball = self.place(x, f"{m.name} 第{k}次开始前看不到球", m=m)
            self.aim(self.ball["x"] + LOOK_AHEAD.get(m.name, 0.0))
            start = self.measure()
        if m.head == "home":   # the head is raised at once (only lowering is ramped) and the body stands quiet first
            self.where = (m.name, k, "raise")
            self.head = {j: ap.DEFAULT_HEAD[j] for j in HEAD_KEYS}
            self.stand_until_still(HOME_SETTLE_S, HOME_SETTLE_S + SETTLE_MAX_S)
        self.where = (m.name, k, "move")
        t0 = self.now()
        self.rolled = False
        self.see = TRACK_MOVE_PHASE if self.tracking else None   # every tick of the move reads the detector
        try:
            while self.now() - t0 < m.seconds:
                self.tick(self.move_cmd(m))
            self.where = (m.name, k, "stop")
            self.see = TRACK_STAND_PHASE if self.tracking else None
            t1 = self.now()
            while self.now() - t1 < POST_S:
                self.tick(self.zero_cmd())
            self.stand_until_still(0.0, QUIET_MAX_S)
        finally:
            self.see = None
        self.where = (m.name, k, "end")
        hint = self.track_hint(t0)   # None when the camera saw nothing of the ball since the move began
        if m.head == "home":   # look down again where the ball should now lie, then the sweep from there outward
            st = self.state()   # the place the ball should now lie: the expected step, turned by the IMU's heading change
            dpsi = ap.wrap(st["yaw"] - start["yaw"]) if st is not None and st.get("yaw") is not None else 0.0
            ex, ey = ap.rotate(start["x"] - PRESS_EXPECT_M.get(m.name, 0.0), start["y"], dpsi)
            end = self.find(max(ex, sp.SWEEP_XS[0]), ey, hint=hint)
        else:
            end = self.measure()
            self.found_by = "measure"
            if end is None and self.tracking:   # the look the move held shows nothing: the track's looks, then the sweep
                lx = self.ball["x"] + LOOK_AHEAD.get(m.name, 0.0)
                end = self.find(lx, 0.0, hint=hint, skip_first=True)
        rolled = self.rolled or self.found_by in ("track", "bearing")
        rep = dict(name=m.name, rep=k, cmd=[m.vx, m.vy, m.vtheta], seconds=m.seconds, deciding=m.deciding,
                   head=dict(self.head), head_mode=m.head, start=start, end=end, valid=end is not None and not rolled,
                   track_hint=hint, found_by=self.found_by if end is not None else None, ball_rolled=rolled)
        if end is not None and rolled:
            st = self.state()   # the ball moved by itself: no still landmark for the steps; the turn is the IMU's
            turn = None if st is None or st.get("yaw") is None else math.degrees(ap.wrap(st["yaw"] - start["yaw"]))
            rep.update(dx=None, dy=None, dturn_deg=turn, why="the ball rolled during the move")
            self.reps.append(rep)
            self.ball = end
            self.say(f"{m.name} 第{k}次: 球自己滚走了，又找到了（{self.found_by} 那一看，脚尖前 "
                     f"{(end['x'] - self.toe) * 100:.1f} cm，左 {end['y'] * 100:+.1f} cm），这次不算")
            return
        if end is None:
            st = self.state()   # the turn is the IMU's and is kept; the steps need the ball
            turn = None if st is None or st.get("yaw") is None else math.degrees(ap.wrap(st["yaw"] - start["yaw"]))
            rep.update(dx=None, dy=None, dturn_deg=turn, why="ball not seen after the move")
            self.reps.append(rep)
            self.ball = None
            self.say(f"{m.name} 第{k}次: 动完后看不到球，这次作废")
            return
        dx, dy, dpsi = displacement(start, end)
        rep.update(dx=dx, dy=dy, dturn_deg=math.degrees(dpsi))
        self.reps.append(rep)
        self.ball = end
        self.say(f"{m.name} 第{k}次: 前 {dx * 100:+.1f} cm, 左 {dy * 100:+.1f} cm, 转 {math.degrees(dpsi):+.1f}°, "
                 f"球 {(start['x'] - self.toe) * 100:.1f}→{(end['x'] - self.toe) * 100:.1f} cm")

    def run(self):
        self.result = dict(verdict=None, aborted=None, refused=None, reps=self.reps, self_place=self.self_place,
                           placing=self.placing)
        try:
            why = self.preflight()
            if why:
                self.result["refused"] = why
                self.say(why)
                return self.result
            # every "脚尖前 N cm" told to the person is measured from the toes as they stand now, not from a constant:
            # the foot frame's origin is under the trunk, so the toes' x changes with the stance (0.02 to 0.03 on
            # 2026-11-28, where the fixed 0.055 made every such number 3 cm too small)
            self.toe = sp.toe_line(getattr(self.pk, "kin", None), self.state())
            self.result["toe_x"] = self.toe
            first = self.moves[0]
            x = BALL_X.get(first.name, BALL_NEAR_X)
            self.ball = self.find(x)
            if self.ball is None:
                self.result["refused"] = "站着看不到球，不开始（球应在脚尖正前方约 %d cm）" % round((x - self.toe) * 100)
                self.say(self.result["refused"])
                self.stop()
                return self.result
            self.placed_x = x
            self.say(f"开始：球在脚尖前 {(self.ball['x'] - self.toe) * 100:.1f} cm，左 {self.ball['y'] * 100:+.1f} cm")
            warned_back = False
            for m in self.moves:
                x = BALL_X.get(m.name, BALL_NEAR_X)
                warn = ""
                if m.vx < 0 and not warned_back:
                    warn, warned_back = "（接下来机器人可能会往后退一步）", True
                if (x != self.placed_x or warn) and not (self.self_place and self.in_zone(self.ball, x, m)) \
                        and not (self.from_here and self.ball is not None):
                    self.ball = self.place(x, f"下一项 {m.name}", warn, m=m)
                for _ in range(m.repeats):   # the repeat number counts earlier repeats of the same row
                    self.run_rep(m, 1 + sum(r["name"] == m.name for r in self.reps))
            self.stop()
        except Abort as e:
            self.stop(e.write)
            self.result["aborted"] = e.why
            self.say(f"停止：{e.why}" + ("，已写原地站立命令" if e.write and self.sent_any else "，没有再写命令"))
        except KeyboardInterrupt:
            self.stop()
            self.result["aborted"] = "Ctrl-C"
            self.say("停止：按了 Ctrl-C，已写原地站立命令")
        except Exception as e:   # noqa: BLE001  any fault: the stop first, then the reason
            self.stop()
            self.result["aborted"] = repr(e)
            self.say(f"停止：程序出错（{e!r}），已写原地站立命令")
        v = verdict(self.reps)
        self.result["verdict"] = v
        if any(m.deciding for m in self.moves):
            self.say_verdict(v)
        ps = press_summary(self.reps)
        if ps["rows"]:
            self.result["press"] = ps
            self.say_press(ps)
        return self.result

    def say_verdict(self, v):
        a = v["anchors"]
        self.say(f"慢动作：{v['slow_still']}/{v['slow_run']} 次站住（要 ≥{SLOW_PASS_N}/9），"
                 f"{v['slow_crept']} 次移动 ≥{KILL_MOVE_M * 100:.0f} cm（≥{KILL_N} 次就 KILL）")
        for n, s in a.items():
            self.say(f"{n}：{s['in_band']}/{s['run']} 次在 {s['band_cm'][0]:.1f}–{s['band_cm'][1]:.1f} cm 内（要 ≥{ANCHOR_PASS_N}）")
        for n, vals in v["back_retreat_cm"].items():
            if vals:
                shown = ", ".join("作废" if r is None else f"{r:+.1f}" for r in vals)
                self.say(f"{n} 后退（只记录）：{shown} cm，模拟器 {SIM_BACK_CM[n]} cm")
        self.say(f"N0R 结论：{v['overall']}")

    def say_press(self, ps):
        for n, r in ps["rows"].items():
            if not r["values"]:
                self.say(f"{n}（{r['seconds']} s，只记录）：{r['valid']}/{r['run']} 次有效")
                continue
            shown = ", ".join(f"{v:+.1f}" for v in r["values"])
            self.say(f"{n}（{r['seconds']} s，只记录）：{shown} {r['unit']}，中位 {r['median']:+.1f}，"
                     f"最大最小相差 {r['span']:.1f}，模拟器 {r['sim']:+.1f}（{r['valid']}/{r['run']} 次有效）")
        if ps["decision"]:
            zh = {"press route stands": f"相差 ≤{PRESS_SPAN_OK_CM} cm：按一下的路线成立",
                  "propose slow-step training": f"相差 >{PRESS_SPAN_BAD_CM} cm：按一下落点太散，提出慢走训练",
                  "between the two lines": f"相差在 {PRESS_SPAN_OK_CM} 到 {PRESS_SPAN_BAD_CM} cm 之间：两条线之间，不下结论"}
            self.say(f"{ps['rule_row']} 五次的结论：{zh[ps['decision']]}")

    def trace_rows(self):
        return self.ticks + [dict(r, src="seepick") for r in self.pk.trace]


# --- the robot side ---------------------------------------------------------------------------------------------------
def log_cmds(log_path, cmd_path, span=CMD_SAFE_S, tail_bytes=1_000_000):
    """The brain's commands of the last `span` s from the end of walk_wired's log (its `cmd` field, the command in force
    each tick) plus the control file's content. Reads only the last tail_bytes: never the whole log on the A7Z."""
    with open(log_path, "rb") as f:
        f.seek(0, os.SEEK_END)
        size = f.tell()
        f.seek(max(0, size - tail_bytes))
        data = f.read()
    rows = []
    for ln in data.split(b"\n")[1:]:
        try:
            r = json.loads(ln)
            rows.append(dict(t=float(r["t"]), mode=r.get("mode"), cmd=r.get("cmd")))
        except (ValueError, KeyError, TypeError):
            continue
    if not rows or time.time() - rows[-1]["t"] > 1.0:
        return []   # no fresh row: the check refuses
    out = [r for r in rows if r["t"] >= rows[-1]["t"] - span]
    try:
        with open(cmd_path) as f:
            out.append(dict(t=time.time(), mode=None, cmd=json.load(f), src=cmd_path))
    except FileNotFoundError:
        pass
    except ValueError:
        out.append(dict(t=time.time(), mode=None, cmd=None, src=cmd_path))
    return out


def print_plan(moves, say=print):
    say("计划（次数见各行；球的位置按脚坐标 x 给出，开始后按当时站姿的脚尖线换算成“脚尖前多少厘米”再提示）：")
    for m in moves:
        x = BALL_X.get(m.name, BALL_NEAR_X)
        say(f"  {m.name}: vx {m.vx:+.2f} vy {m.vy:+.2f} vtheta {m.vtheta:+.2f}, {m.seconds} s x {m.repeats}，"
            f"球在脚坐标 x {x * 100:.1f} cm，{'判定' if m.deciding else '只记录'}{'，动之前抬头' if m.head == 'home' else ''}")


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--only", choices=sorted({m.name for m in MOVES + PRESS_MOVES}), default=None, help="run this one row")
    p.add_argument("--press", action="store_true",
                   help="the press rows (PRESS_MOVES: forward presses and short turns with the head at the walk "
                        "default) instead of the N0R rows; read only, no verdict")
    p.add_argument("--dry-run", action="store_true", help="print the plan and exit")
    p.add_argument("--from-here", action="store_true",
                   help="start every repeat with the ball wherever it is seen now (no placing at all)")
    p.add_argument("--self-place", action="store_true",
                   help="nobody moves the ball: the duck goes to it itself (turns in place and forward presses)")
    p.add_argument("--cmd", default="/tmp/duck_cmd.json")
    p.add_argument("--log", default=None, help="walk_wired log (default: the --log of the running walk_wired)")
    p.add_argument("--colour-only", action="store_true", help="the colour filter alone, no learned detector")
    p.add_argument("--out", default=f"/tmp/robot_slow_moves_{time.strftime('%m%d-%H%M%S')}.json")
    a = p.parse_args(argv)
    pool = PRESS_MOVES if a.press or (a.only and a.only not in {m.name for m in MOVES}) else MOVES
    moves = [m for m in pool if a.only in (None, m.name)]
    print_plan(moves)
    if a.dry_run:
        return 0
    from duck_kin import DuckKin
    import orange_target
    lo, hi = sp.COLORS["orange"]
    if a.colour_only:
        detect = lambda f, accept=None: orange_target.detect(f, lo, hi, ap.MIN_AREA, accept=accept)  # noqa: E731
    else:   # as seepick.main: the colour filter proposes, the learned detector decides
        import ball_detect
        import functools
        detect = ball_detect.BallDetect(lo, hi, ap.MIN_AREA,
                                        learned=functools.partial(ball_detect.learned_target.detect, threads=2))
    log_path = a.log or ap.find_log()
    if not log_path:
        sys.exit("找不到 walk_wired 日志：先在手机上启动大脑")
    kin = DuckKin()
    tail = sp.SeeTail(log_path)
    cam = ap.ShmCamera()
    send = ap.send_file(a.cmd)
    pk = sp.SeePick(kin, cam.latest, tail.latest, tail.at, send, detect, make_approach=None, log=lambda s: None)
    ctl = SlowMoves(pk, tail.latest, send, lambda: log_cmds(log_path, a.cmd), time.time, time.sleep,
                    ask=lambda s: input(s + " "), say=lambda s: print(s, flush=True), moves=moves,
                    self_place=a.self_place, from_here=a.from_here)
    try:
        res = ctl.run()
    finally:
        cam.close()
        out = dict(ctl.result or {}, log=log_path, moves=[m._asdict() for m in moves],
                   constants=dict(SLOW_MOVE_M=SLOW_MOVE_M, SLOW_TURN_DEG=SLOW_TURN_DEG, SLOW_PASS_N=SLOW_PASS_N,
                                  KILL_MOVE_M=KILL_MOVE_M, KILL_N=KILL_N, ANCHOR_BANDS=ANCHOR_BANDS,
                                  ANCHOR_PASS_N=ANCHOR_PASS_N, SIM_BACK_CM=SIM_BACK_CM, BALL_NEAR_X=BALL_NEAR_X,
                                  BALL_FAR_X=BALL_FAR_X))
        trace = os.path.splitext(a.out)[0] + ".jsonl"
        with open(a.out, "w") as f:
            json.dump(out, f, indent=1, default=float)
        with open(trace, "w") as f:
            for row in ctl.trace_rows():
                f.write(json.dumps(row, default=float) + "\n")
        print(f"结果 {a.out}，逐拍记录 {trace}", flush=True)
    return 0 if res and res.get("verdict") and not res.get("refused") else 1


if __name__ == "__main__":
    sys.exit(main())
