"""Pick map: where in front of the feet does the deployed seeing pick hold a ball that a person put down by hand?

On 2026-11-28 seven picks held and five missed, but six of the seven holds were started at the nominal place
(0.087, 0) while the ball had been put down by hand and never measured; only one hold has a camera-measured place.
This routine measures where each hand-placed ball really lies and whether the bite held, so that the region in which
the robot may bite directly (Shawn: "框定视野里面的一块区域 从脚尖多远到多远 多左到多右 ... 如果已经在了就直接叼") is
read from data.

Runs on the A7Z beside walk_wired.py (brain running, walking policy loaded, robot standing in walk mode at zero command (the S3 walking policy of the set in force), jaw calibrated).
Per try (default 15, --tries N):
  1. the person puts the ball anywhere in front of the feet that the robot can see, and presses Enter
  2. standing, the head looks at LOOK_XS in turn (robot_slow_moves' aim and measurement: head still, gyro quiet) until
     one look sees the ball; then seepick's own look at the ball (SeePick.look_at / fix_look) and the median of
     MEASURE_N standing sightings: the ball's place in the foot frame
  3. the toe line of this stance: max(DuckKin.toe_front(q, gb)), the front-most sole vertex of the two feet
  4. the pick exactly as seepick starts it for a ball inside its window (SeePick.p_align: attempts, pick_cmd with its y
     handling, enter "pick"), run by SeePick.p_pick until walk_wired hands back to zero command (the
     set's stand61.onnx slot, which holds the same S3 walking policy file as walk61.onnx; the old stand61 is retired)
  5. hold or miss from the jaw angle JAW_READ_S after the beaks meet (the rule of 2026-11-28,
     near-ball-20261128/robot-20261128/bite_skew.py: about 9 to 10 deg with the ball, about -1.2 deg empty)
A ball nearer than the toe line + NEAR_MARGIN_M, or a robot that is not standing (duck_posture.classify), skips the try.
A fall or a brain mode change ends the run (robot_slow_moves rules: nothing is written once the brain left walk mode).
After the last try: counts, the smallest rectangle holding all holds (toe-relative cm and foot-frame m) and the misses
inside it; everything goes to --out (JSON) and a tick trace (JSONL beside it).

  ~/.venvs/duck-policy/bin/python pick_map.py               on the A7Z, walk_wired running, robot standing
  ~/.venvs/duck-policy/bin/python pick_map.py --dry-run     the plan, no motion
  ~/.venvs/duck-policy/bin/python pick_map.py --tries 5
"""
import argparse
import contextlib
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import approach as ap  # noqa: E402
import duck_posture  # noqa: E402
import pick_lease  # noqa: E402
import robot_slow_moves as rsm  # noqa: E402
import seepick as sp  # noqa: E402
from robot_slow_moves import Abort  # noqa: E402,F401  (re-exported: the run's stop exception)

TRIES = 15
LOOK_XS = tuple(sp.sweep_looks(sp.SPOT[0]))   # m, foot frame: the looks tried in turn until one sees the ball:
#                                      seepick's standing look sweep from the bite centre outward (sp.SWEEP_XS, which
#                                      covers the floor from behind the toes to sp.SWEEP_FAR_X; one look is about 10 cm
#                                      deep and 20 cm across, fact camera_floor_view_standing in CURRENT-STATE.json)
NEAR_MARGIN_M = 0.03      # m: a ball nearer than the toe line plus this is not bitten. Robot 2026-11-28 (Q0r lean a5): a
#                           pick moved to x 0.0395, 1 to 1.5 cm ahead of the toes, ended in a backward fall; the nearest
#                           bites without a fall were at x 0.063 (2026-11-01) and 0.070 (2026-11-28), 3.5 cm and more ahead
SIDE_Y_M = 0.06           # m: no bite further to either side (the record reaches y +0.049, empty, no fall)
HOLD_JAW_DEG = 4.0        # deg: jaw opening JAW_READ_S after the beaks meet above this = held. 2026-11-28: holds read 9.1 to
#                           10.1, empty bites -1.2 to -1.3 (out_summary.txt); bite_skew.py line 88 uses the same 4.0
JAW_READ_S = 1.5          # s after the beaks meet
PEAK_WIN_S = 1.8          # s from the pick start: the jaw's opening peak lies in here (bite_skew.py)
PLATEAU_S = 0.1           # s after the peak over which its plateau is taken (5 log ticks at 50 Hz)
FALL_DEG, FALL_AFTER_S = 1.0, 1.0   # the closing starts at the first sample this far below the plateau, this late or later
MEET_FLAT_S, MEET_FLAT_DEG = 0.06, 0.5   # the beaks meet where the jaw then changes less than this over this long
AFTER_HANDBACK_MAX_S = 2.5   # s standing after the hand-back at most, waiting for the meet + JAW_READ_S sample
TAKE_MAX_S = 60.0         # s waiting for a held ball to be taken from the beak after the person pressed Enter
PLACE_TRIES = rsm.PLACE_TRIES   # consecutive not-found or skipped placements before the run gives up
HEAD_KEYS = rsm.HEAD_KEYS
HOME_HEAD = {k: ap.DEFAULT_HEAD[k] for k in HEAD_KEYS}   # the head of the hand-back (walk_wired writes no head keys)
DT = rsm.DT


def toe_line_fn(kin, say=print):
    """(q, gb) -> (toe_x, source): max of DuckKin.toe_front's two feet; seepick.TOE_X with one warning when the method
    is missing."""
    f = getattr(kin, "toe_front", None)
    if callable(f):
        return lambda q, gb: (float(max(f(q, gb))), "toe_front")
    say(f"警告：DuckKin 没有 toe_front，脚尖线用固定值 seepick.TOE_X = {sp.TOE_X:.3f} m")
    return lambda q, gb: (float(sp.TOE_X), "seepick.TOE_X")


def jaw_reading(samples, t0):
    """bite_skew.py's hold rule on (t, jaw_deg) samples from the pick start t0: the opening peak in PEAK_WIN_S, the first
    sample FALL_DEG below its plateau after FALL_AFTER_S, the meet where the jaw then stops falling, and the jaw at the
    sample nearest meet + JAW_READ_S. Returns dict(t_meet, jaw_deg) or None when no meet or no late enough sample."""
    s = [(t, d) for t, d in samples if d is not None]
    if not s:
        return None
    tt = np.array([t for t, _ in s])
    jd = np.array([d for _, d in s], float)
    m = (tt > t0) & (tt < t0 + PEAK_WIN_S)
    if not m.any():
        return None
    ipk = int(np.argmax(np.where(m, jd, -99.0)))
    plateau = float(np.max(jd[(tt >= tt[ipk]) & (tt <= tt[ipk] + PLATEAU_S)]))
    ifall = next((i for i in range(ipk, len(s)) if jd[i] < plateau - FALL_DEG and tt[i] > t0 + FALL_AFTER_S), None)
    if ifall is None:
        return None
    imeet = None
    for i in range(ifall + 1, len(s)):
        j = next((k for k in range(i + 1, len(s)) if tt[k] >= tt[i] + MEET_FLAT_S - 1e-9), None)
        if j is None:
            break
        if abs(jd[j] - jd[i]) < MEET_FLAT_DEG:
            imeet = i
            break
    if imeet is None:
        return None
    t_read = tt[imeet] + JAW_READ_S
    if tt[-1] < t_read - DT / 2:
        return None
    ih = int(np.argmin(abs(tt - t_read)))
    return dict(t_meet=float(tt[imeet] - t0), jaw_deg=float(jd[ih]), t_read=float(tt[ih] - t0))


def side_text(left_cm):
    return f"偏左 {left_cm:.1f} cm" if left_cm >= 0 else f"偏右 {-left_cm:.1f} cm"


def summarize(records):
    """Counts, the smallest rectangle holding every hold (toe-relative cm and foot-frame m) and the misses inside it."""
    picks = [r for r in records if r.get("held") is not None]
    holds = [r for r in picks if r["held"]]
    misses = [r for r in picks if not r["held"]]
    out = dict(picks=len(picks), holds=len(holds), misses=len(misses),
               skipped=sum(1 for r in records if r.get("skipped")),
               failed=sum(1 for r in records if r.get("pick_failed")),
               rect_toe_cm=None, rect_foot_m=None, misses_inside_toe=[], misses_inside_foot=[])
    if not holds:
        return out
    rt = dict(ahead_cm=[min(r["ahead_cm"] for r in holds), max(r["ahead_cm"] for r in holds)],
              left_cm=[min(r["left_cm"] for r in holds), max(r["left_cm"] for r in holds)])
    rf = dict(x=[min(r["x"] for r in holds), max(r["x"] for r in holds)],
              y=[min(r["y"] for r in holds), max(r["y"] for r in holds)])
    out.update(rect_toe_cm=rt, rect_foot_m=rf)
    out["misses_inside_toe"] = [r["try"] for r in misses if rt["ahead_cm"][0] <= r["ahead_cm"] <= rt["ahead_cm"][1]
                                and rt["left_cm"][0] <= r["left_cm"] <= rt["left_cm"][1]]
    out["misses_inside_foot"] = [r["try"] for r in misses if rf["x"][0] <= r["x"] <= rf["x"][1]
                                 and rf["y"][0] <= r["y"] <= rf["y"][1]]
    return out


class PickMap(rsm.SlowMoves):
    """The routine. Built on robot_slow_moves.SlowMoves for its command guard (walk commands always carry the head keys),
    stop, tick, checks, aim and preflight. pk is a seepick.SeePick: its camera measurement, head aiming and its pick
    (pick_cmd, p_pick); state / raw_send / recent_cmds / now / sleep / ask / say as in SlowMoves.
    toe_line(q, gb) -> (toe_x, source) (toe_line_fn)."""

    def __init__(self, pk, state, raw_send, recent_cmds, now, sleep, ask, say, toe_line, tries=TRIES):
        super().__init__(pk, state, raw_send, recent_cmds, now, sleep, ask, say, moves=())
        self.toe_line, self.tries = toe_line, tries
        self.far_x = None  # only set for experiments that explicitly request a maximum foot-frame x
        self.operator_pick = False
        self.skip_ends = False
        self.side_ok = False   # a ball outside the straight bite's beak is skipped (--side bites it sideways). 2026-11-28:
        #                        the 5 picks told a sideways y gave 0 holds and 3 falls (r05, pickrun 191919, 192144)
        self.records = []
        self.picking = False
        pk.send_fn = self.pk_send    # SeePick's own writes (the pick command, its finish) go through the guard

    # --- commands --------------------------------------------------------------------------------------------------
    def send(self, cmd):
        if (self.operator_pick and self.where[-1] == "find" and cmd.get("mode") == "walk"
                and all(not cmd.get(k, 0) for k in ("vx", "vy", "vtheta"))):
            cmd = dict(cmd, find_head_balance=True)
        super().send(cmd)

    def pk_send(self, cmd):
        """SeePick's writes: its seeing-pick command as it is; a walk command gets the head pose in force."""
        if cmd.get("mode") == "seepick":
            self.raw_send(cmd)
            self.head_sent = None   # the pick policy moves the head; the next walk command ramps from the joints
            self.sent_any = True
            self.ticks.append(dict(t=self.now(), where=list(self.where), sent=cmd))
            return
        if cmd.get("mode") == "walk" and not all(k in (cmd.get("head") or {}) for k in HEAD_KEYS):
            cmd = dict(cmd, head=dict(self.head or HOME_HEAD))
        self.send(cmd)

    def check(self, st):
        if not self.picking:
            return super().check(st)
        now = self.now()   # during the pick: walk_wired owns the body; only its mode and the state's age are checked
        if st is not None and now - st["t"] <= ap.STATE_MAX_AGE_S:
            self.fresh_t = now
        elif self.fresh_t is None or now - self.fresh_t > rsm.STALE_S:
            raise Abort("大脑状态没有更新（walk_wired 日志停了）")
        if st is not None and st["mode"] not in ("walk", "seepick"):
            raise Abort(f"大脑离开了走路模式（现在是 {st['mode']}）", write=False)

    # --- the ball --------------------------------------------------------------------------------------------------
    def measure(self):
        """SlowMoves.measure plus the ball's width and the state of the last sighting (q, gb for the toe line)."""
        self.stand_until_still(0.0, rsm.SETTLE_MAX_S)
        pk = self.pk
        pk.phase, pk.t_phase = "aim", self.now()
        meas, yaws, t0, last = [], [], self.now(), None
        while len(meas) < rsm.MEASURE_N and self.now() - t0 < rsm.MEASURE_S:
            st = self.state()
            self.check(st)
            if st is not None:
                yaws.append(st.get("yaw", 0.0))
                m = pk.measure(st)
                if m is not None and not m.get("cut"):
                    meas.append(m)
                    last = st
            self.send(self.zero_cmd())
            self.sleep(DT)
        if len(meas) < rsm.MEASURE_N:
            return None
        y0 = yaws[0]
        return dict(x=float(np.median([m["x"] for m in meas])), y=float(np.median([m["y"] for m in meas])),
                    size=float(np.median([m["size"] for m in meas])),
                    yaw=ap.wrap(y0 + float(np.median([ap.wrap(y - y0) for y in yaws]))), n=len(meas), st=last)

    def aim_at(self, x, y):
        """Seepick's own look at the floor point (x, y) (SeePick.look_at, head yaw included, one fix_look)."""
        st = self.state()
        self.check(st)
        self.pk.head = dict(self.pk.look_at(st, x, y))
        self.head = dict(self.pk.head)
        self.stand_until_still(sp.SETTLE_S, sp.SETTLE_S + rsm.SETTLE_MAX_S)
        st = self.state()
        self.check(st)
        if self.pk.fix_look(st, x, y):
            self.head = dict(self.pk.head)
            self.stand_until_still(sp.AIM_FIX_SETTLE_S, sp.AIM_FIX_SETTLE_S + rsm.SETTLE_MAX_S)

    def find_for_operator(self):
        """Aim at the bite spot first; the first accepted ball locks the gaze for the stationary measurement."""
        pk = self.pk
        pk.phase, pk.t_phase = "aim", self.now()
        for x in [sp.SPOT[0], *sp.sweep_looks(sp.SPOT[0], skip_x=sp.SPOT[0])]:
            st = self.state()
            self.check(st)
            if st is None:
                return None
            self.head = pk.head = dict(pk.look_at(st, x, 0.0))
            settled_at = None
            deadline = self.now() + rsm.SETTLE_MAX_S + rsm.MEASURE_S
            while self.now() < deadline:
                st = self.state()
                self.check(st)
                m = pk.measure(st) if st is not None else None
                # A stationary P scans the floor at the feet. Frames from the descent can show
                # a ball far across the room, which this routine cannot walk to.
                if m is not None and not m.get("cut") and m["x"] <= sp.SWEEP_FAR_X:
                    self.ticks.append(dict(t=self.now(), where=list(self.where), locked_frame=m["frame"],
                                           x=m["x"], y=m["y"]))
                    self.aim_at(m["x"], m["y"])
                    ball = self.measure()
                    return dict(ball, measured_in="operator pick: locked sighting") if ball is not None else None
                self.send(self.zero_cmd())
                if not self.head_ramping():
                    settled_at = self.now() if settled_at is None else settled_at
                    if self.now() - settled_at >= rsm.MEASURE_S:
                        break
                self.sleep(DT)
        return None

    def find_any(self):
        """The ball wherever it lies ahead: LOOK_XS in turn (yaw 0), then seepick's look at it and the final measurement."""
        if self.operator_pick:
            return self.find_for_operator()
        for x in LOOK_XS:
            self.aim(x)
            b = self.measure()
            if b is not None:
                self.aim_at(b["x"], b["y"])
                f = self.measure()
                if f is None:
                    return dict(b, measured_in="search look")
                return dict(f, measured_in="aim at the ball")
        return None

    # --- one try ---------------------------------------------------------------------------------------------------
    def wait_taken(self):
        """A held ball: stand until walk_wired's jaw_holding is off (the person took it). False after TAKE_MAX_S."""
        t0 = self.now()
        while self.now() - t0 < TAKE_MAX_S:
            st = self.tick(self.zero_cmd())
            if st is not None and not st.get("jaw_holding"):
                return True
        return False

    def pick(self, b):
        """The pick as seepick starts it inside its window (SeePick.p_align) and runs it (SeePick.p_pick) until the
        hand-back, then standing until the jaw is read. Returns (handed_back, why, samples, t0, t_back)."""
        pk = self.pk
        pk.obj = dict(x=b["x"], y=b["y"], size=b["size"], t=self.now())
        pk.attempts.append(dict(try_n=len(self.records) + 1, x=round(b["x"], 3), y=round(b["y"], 3),
                                size=round(b["size"], 3)))
        pk.seen_pick, pk.picked_t, pk.pick_late, pk.result = False, None, False, None
        samples, t0 = [], self.now()
        self.picking = True
        try:
            pk.send_fn(pk.pick_cmd())
            pk.cmd_t = t0
            pk.seen_elsewhere = None
            pk.enter("pick", f"pick map: x {b['x']:.3f} y {b['y']:.3f}")
            while pk.phase == "pick":
                st = self.state()
                self.check(st)
                if st is not None:
                    samples.append((self.now(), st.get("jaw_deg")))
                    self.ticks.append(dict(t=self.now(), where=list(self.where), mode=st["mode"], gb=list(st["gb"]),
                                           jaw_deg=st.get("jaw_deg"), sp_phase=st.get("sp_phase")))
                    pk.p_pick(st, self.now())
                self.sleep(DT)
        finally:
            self.picking = False
        if pk.phase != "verify":    # SeePick.finish: no hand-back within PICK_MAX_S (its zero command went out)
            return False, (pk.result or {}).get("why", pk.phase), samples, t0, None
        t_back = self.now()
        self.head = dict(HOME_HEAD)   # walk_wired's hand-back sends the head home; every later command says so
        while self.now() - t_back < AFTER_HANDBACK_MAX_S:
            st = self.tick(self.zero_cmd())
            if st is not None:
                samples.append((self.now(), st.get("jaw_deg")))
            if self.now() - t_back >= sp.VERIFY_S and jaw_reading(samples, t0) is not None:
                break
        self.head_home()   # raise the head to HOME_HEAD before the next ask or the end, ramped
        return True, "", samples, t0, t_back

    def run_try(self, n, after_hold):
        """One counted try n. Returns the record, or None when the ball was not seen (not counted)."""
        self.where = ("try", n, "place")
        lead = "先把嘴里的球取出来，再" if after_hold else ""
        t_ask = self.now()
        self.ask(f"第 {n}/{self.tries} 次：{lead}把球随手放在脚前机器人能看到的地方（远一点近一点、偏左偏右都行），放好按回车")
        st = self.state()
        self.check(st)
        if st is not None and st.get("jaw_holding"):
            self.say("嘴里还叼着球：等你取出来")
            if not self.wait_taken():
                raise Abort(f"{TAKE_MAX_S:.0f} 秒内球没有从嘴里取出")
        self.where = ("try", n, "find")
        b = self.find_any()
        if b is None:
            if self.skip_ends:
                self.say(f"第 {n} 次：扫描没有定位到球")
                return dict(try_n=n, skipped="ball not found in scan", held=None)
            self.say(f"第 {n} 次：没看到球（这次不算），请再放一次")
            return None
        st = b.pop("st") or self.state()
        rec = {"try": n, "x": b["x"]}
        rec.update(y=b["y"], size=b["size"], n_sightings=b["n"], measured_in=b["measured_in"],
                   head=dict(self.head), head_q={k: st["q"].get(k) for k in HEAD_KEYS}, yaw=b["yaw"],
                   times=dict(ask=t_ask, measured=self.now()))
        toe_x, src = self.toe_line(st["q"], st["gb"])
        rec.update(toe_x=toe_x, toe_src=src, ahead_cm=(b["x"] - toe_x) * 100, left_cm=b["y"] * 100)
        where = f"脚尖前 {rec['ahead_cm']:.1f} cm、{side_text(rec['left_cm'])}（x {b['x']:.3f} m，y {b['y']:+.3f} m）"
        now_st = self.state()
        self.check(now_st)
        label, nums = duck_posture.classify(now_st["gb"], [now_st["q"][k] for k in duck_posture.NAMES])
        if label != "standing":
            rec.update(skipped=f"not standing ({label})", held=None)
            self.say(f"第 {n} 次跳过：机器人没有站着（{label}，倾斜 {nums['tilt_deg']}°），{where}")
            return rec
        if not self.operator_pick and b["x"] < toe_x + NEAR_MARGIN_M:
            rec.update(skipped=f"nearer than the toe line + {NEAR_MARGIN_M * 100:.0f} cm", held=None)
            self.say(f"第 {n} 次跳过：球离脚尖太近（要至少 {NEAR_MARGIN_M * 100:.0f} cm），{where}")
            return rec
        if self.far_x is not None and b["x"] > self.far_x:
            rec.update(skipped=f"outside the requested experiment range (x over {self.far_x} m)", held=None)
            self.say(f"第 {n} 次跳过：球超出本次试验指定的最远距离（脚尖前约 {(self.far_x - toe_x) * 100:.1f} cm），{where}")
            return rec
        if not self.operator_pick and abs(b["y"]) > SIDE_Y_M:
            rec.update(skipped=f"outside the lateral range (|y| over {SIDE_Y_M} m)", held=None)
            self.say(f"第 {n} 次跳过：球左右偏移超过 {SIDE_Y_M * 100:.0f} cm，{where}")
            return rec
        if not self.operator_pick and not self.side_ok and sp.bite_send_y(b["y"]) != 0.0:
            lo, hi = sp.BITE_Y - sp.BEAK_HALF_M, sp.BITE_Y + sp.BEAK_HALF_M
            rec.update(skipped=f"outside the straight bite's beak (y {lo:+.3f} to {hi:+.3f} m)", held=None)
            self.say(f"第 {n} 次跳过：球在嘴宽以外（直着叼只盖住偏右 {-lo * 100:.0f} cm 到偏左 {hi * 100:.0f} cm；"
                     f"往旁边叼 5 次摔了 3 次），{where}")
            return rec
        if not self.quiet():
            self.stand_until_still(0.0, rsm.SETTLE_MAX_S)
        self.where = ("try", n, "pick")
        rec["times"]["pick"] = self.now()
        ok, why, samples, t0, t_back = self.pick(b)
        rec["sent_object"] = next((c["sent"]["object"] for c in reversed(self.ticks)
                                   if isinstance(c.get("sent"), dict) and c["sent"].get("mode") == "seepick"), None)
        rec["times"]["handback"] = t_back
        rec["jaw_samples"] = [[round(t - t0, 3), d] for t, d in samples]
        if not ok:
            rec.update(held=None, pick_failed=why)
            self.say(f"第 {n} 次：抓取没有正常结束（{why}），{where}")
            return rec
        r = jaw_reading(samples, t0)
        st = self.state()
        rec["jaw_holding_brain"] = bool(st and st.get("jaw_holding"))
        if r is None:
            # no meet found: the jaw over VERIFY_S after the hand-back (median), named as such in the record
            late = [d for t, d in samples if d is not None and t >= t_back + sp.VERIFY_S - DT]
            jaw = float(np.median(late)) if late else None
            rec.update(jaw_deg=jaw, jaw_method="after the hand-back (no meet found)", t_meet=None)
        else:
            rec.update(jaw_deg=r["jaw_deg"], jaw_method=f"{JAW_READ_S} s after the beaks met", t_meet=r["t_meet"])
        rec["held"] = rec["jaw_deg"] is not None and rec["jaw_deg"] > HOLD_JAW_DEG
        self.pk.frame_event("result", held=rec["held"], jaw_deg=rec["jaw_deg"], map_try=n)   # FrameLog; never raises
        jaw_txt = "读不到" if rec["jaw_deg"] is None else f"{rec['jaw_deg']:.1f}°"
        self.say(f"第 {n} 次：{where}，{'叼住' if rec['held'] else '咬空'}（下巴 {jaw_txt}，"
                 f"{'相遇后 1.5 秒' if r else '交还后'}，门限 {HOLD_JAW_DEG}°）")
        return rec

    # --- checks before anything moves ------------------------------------------------------------------------------
    def preflight(self):
        why = super().preflight()
        if why:
            return why
        st = self.state()
        if st.get("jaw_deg") is None:
            return "读不到下巴角度（下巴没校准？walk_wired 日志里没有 jaw_deg），不开始"
        return None

    def run(self):
        self.result = dict(summary=None, aborted=None, refused=None, records=self.records)
        try:
            why = self.preflight()
            if why:
                self.result["refused"] = why
                self.say(why)
                return self.result
            n, misses_in_row, after_hold = 1, 0, False
            while n <= self.tries:
                rec = self.run_try(n, after_hold)
                if rec is None or rec.get("skipped"):
                    misses_in_row += 1
                    if rec is not None:
                        self.records.append(rec)
                        if self.skip_ends:   # pickrun: one look, one decision; a skip ends the run with its reason
                            break
                    if misses_in_row >= PLACE_TRIES:
                        raise Abort(f"连续 {PLACE_TRIES} 次没看到球或跳过")
                    continue
                misses_in_row = 0
                self.records.append(rec)
                after_hold = bool(rec.get("held"))
                n += 1
            if after_hold:
                self.say("最后一次叼住了：请把球从嘴里取出来")
            self.head = dict(HOME_HEAD)
            self.head_home()
            self.stop()
        except Abort as e:
            self.stop(e.write)
            self.result["aborted"] = e.why
            self.say(f"停止：{e.why}" + ("，已写原地站立命令" if e.write and self.sent_any else "，没有再写命令"))
        except KeyboardInterrupt:
            self.stop()
            self.result["aborted"] = "Ctrl-C"
            self.say("停止：按了 Ctrl-C，已写原地站立命令")
        except pick_lease.LeaseLost as e:   # a page's Stop, Torque off or Take over: its command stays, none is written
            self.result["aborted"] = str(e)
            self.say(f"停止：手机页面接管了控制（{e}），没有再写命令")
        except Exception as e:   # noqa: BLE001  any fault: the stop first, then the reason
            self.stop(not self.picking)
            self.result["aborted"] = repr(e)
            self.say(f"停止：程序出错（{e!r}）" + ("，没有再写命令" if self.picking else "，已写原地站立命令"))
        s = summarize(self.records)
        self.result["summary"] = s
        self.say_summary(s)
        return self.result

    def say_summary(self, s):
        self.say(f"汇总：抓了 {s['picks']} 次，叼住 {s['holds']} 次，咬空 {s['misses']} 次，"
                 f"跳过 {s['skipped']} 次，没正常结束 {s['failed']} 次")
        if s["rect_toe_cm"] is None:
            self.say("没有叼住的，画不出区域")
            return
        rt, rf = s["rect_toe_cm"], s["rect_foot_m"]
        self.say(f"所有叼住的都在：脚尖前 {rt['ahead_cm'][0]:.1f} 到 {rt['ahead_cm'][1]:.1f} cm，"
                 f"左右 {rt['left_cm'][0]:+.1f} 到 {rt['left_cm'][1]:+.1f} cm（左为正）")
        self.say(f"  脚坐标：x {rf['x'][0]:.3f} 到 {rf['x'][1]:.3f} m，y {rf['y'][0]:+.3f} 到 {rf['y'][1]:+.3f} m")
        inside = s["misses_inside_toe"]
        self.say("  区域里的咬空：" + ("没有" if not inside else "、".join(f"第 {t} 次" for t in inside)))


# --- the robot side ---------------------------------------------------------------------------------------------------
def print_plan(tries, say=print):
    say(f"计划：{tries} 次。每次你把球随手放在脚前（远近左右都行）按回车；机器人站着看 "
        f"{', '.join(f'{x:.2f}' for x in LOOK_XS)} m 处找球、量位置，然后直接叼一次（和 seepick 窗口内的叼法一样），")
    say(f"  看下巴在两喙相遇后 {JAW_READ_S} 秒的角度：大于 {HOLD_JAW_DEG}° 算叼住。叼住后请把球从嘴里取出来。")
    say(f"  球离脚尖不到 {NEAR_MARGIN_M * 100:.0f} cm 或机器人没站着：这次跳过。摔倒或大脑换模式：整轮停止。")


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--tries", type=int, default=TRIES)
    p.add_argument("--dry-run", action="store_true", help="print the plan and exit")
    p.add_argument("--far-x", type=float, help="optional maximum x in metres in the foot frame, for experiments")
    p.add_argument("--skip-ends", action="store_true", help="a skipped ball ends the run (no new ask)")
    p.add_argument("--operator-pick", action="store_true", help="attempt one user-requested bite at the measured ball")
    p.add_argument("--side", action="store_true", help="bite a ball outside the beak sideways (fell 3 of 5)")
    p.add_argument("--cmd", default="/tmp/duck_cmd.json")
    p.add_argument("--log", default=None, help="walk_wired log (default: the --log of the running walk_wired)")
    p.add_argument("--colour-only", action="store_true", help="the colour filter alone, no learned detector")
    p.add_argument("--handback-early", action="store_true",
                   help="seepick --handback-early: an empty bite hands back once the trunk is quiet after the rise")
    p.add_argument("--no-lease", action="store_true", help="seepick --no-lease: write without the pick-test lease")
    p.add_argument("--out", default=f"/tmp/pick_map_{time.strftime('%m%d-%H%M%S')}.json")
    sp.add_frames_args(p)   # seepick's FrameLog: the picture behind every sighting, the bite and the result
    a = p.parse_args(argv)
    print_plan(a.tries)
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
    say = lambda s: print(s, flush=True)  # noqa: E731
    lease = pick_lease.PickLease(a.cmd, log=say)
    send = ap.send_file(a.cmd) if a.no_lease else lease.guard(ap.send_file(a.cmd))   # under the pick-test lease
    frames = sp.frames_from_args(a, "pick_map")
    pk = sp.SeePick(kin, cam.latest, tail.latest, tail.at, send, detect, make_approach=None, log=lambda s: None,
                    handback_early=a.handback_early, frames=frames, fusion=True)
    ctl = PickMap(pk, tail.latest, send, lambda: rsm.log_cmds(log_path, a.cmd), time.time, time.sleep,
                  ask=lambda s: input(s + " "), say=say, toe_line=toe_line_fn(kin, say), tries=a.tries)
    ctl.operator_pick = a.operator_pick
    ctl.far_x, ctl.side_ok, ctl.skip_ends = a.far_x, a.side, a.skip_ends
    res = None
    try:
        # held from before the preflight to the end (the asks included: its thread renews it while input() waits);
        # released on every exit, SIGTERM from pickrun's timeout and SIGHUP from a dropped ssh included
        with (contextlib.nullcontext() if a.no_lease else lease):
            res = ctl.run()
    finally:
        cam.close()
        if frames is not None:
            frames.close()
            print(frames.summary(), flush=True)
        out = dict(ctl.result or {}, log=log_path, tries=a.tries, frames_dir=str(getattr(frames, "dir", "")) or None,
                   constants=dict(LOOK_XS=LOOK_XS, NEAR_MARGIN_M=NEAR_MARGIN_M, HOLD_JAW_DEG=HOLD_JAW_DEG,
                                  JAW_READ_S=JAW_READ_S, PICK_SEND_Y=sp.PICK_SEND_Y, BITE_Y=sp.BITE_Y,
                                  PICK_WIN=sp.PICK_WIN, TOE_X=sp.TOE_X, FAR_X_M=a.far_x))
        trace = os.path.splitext(a.out)[0] + ".jsonl"
        with open(a.out, "w") as f:
            json.dump(out, f, indent=1, default=float)
        with open(trace, "w") as f:
            for row in ctl.trace_rows():
                f.write(json.dumps(row, default=float) + "\n")
        print(f"结果 {a.out}，逐拍记录 {trace}", flush=True)
    return 0 if res and res.get("summary") and not res.get("refused") and not res.get("aborted") else 1


if __name__ == "__main__":
    sys.exit(main())
