#!/usr/bin/env python3
"""R15 hand-over: after fetch_home.py --go-home the duck stands facing its caller with the ball in its beak; it keeps
holding until the person takes the ball, then opens the jaw, waits, and closes it again (Shawn 2026-11-03:
"回到叫它的人面前，等人从嘴里取走").

  python3 handover.py [--max-s 60] [--open-s 3] [--cmd /tmp/duck_cmd.json] [--log <walk_wired log>]

Trigger (proposed by agent, Shawn to confirm): a tug on the ball, read from the jaw servo ID15 in the brain log rows
(walk_wired writes jaw_deg, jaw_tick, jaw_cur_ma, jaw_goal, jaw_holding every 20 ms tick). While the grip holds the
ball the jaw sits still: in the seven held stretches on the Mac (2026-11-01, 11-06, 11-28 robot logs, 2 to 97 s each)
jaw_deg stayed within 1.0 deg of its median (8.7 to 11.0 deg, by ball seat) and 99 % of tick-to-tick steps were at most
0.1 deg. Every hold in those logs that ended under a grip command ended with the ball pulled out by hand between runs:
the jaw left its seat by more than 1.5 deg within one or two ticks and reached the closed stop (-1.3 deg) in about
0.15 s. No log shows a person pulling against the grip without the ball coming out, so a pry-open (the jaw pushed
wider) is untested and counted the same way. So: the held opening is measured over BASELINE_S after the start; a tug
is TUG_ROWS consecutive fresh rows with the opening more than TUG_DEG from that baseline, either way. Present current
is logged but not used: held it spans -68 to -145 mA (the 150 mA limit), so a pull cannot be told from it.

A servo read drop is not a tug: walk_wired keeps the last jaw tick when ID15 misses a sync read (3.6 % of ticks miss,
CURRENT-STATE servo_read_drop_fraction), so a dropped read repeats the old value; a row with no jaw reading counts
neither way, and a single odd row resets the count.

On a tug the jaw goes to jaw_ctl's "open" (OPEN_DEG, the pose caps of jaw_limits apply in walk_wired), stays open
OPEN_S, then goes to REST_DEG (2 deg, the closed rest that does not hum against the stop). Without a tug within --max-s
the duck keeps holding: nothing is written, the jaw stays on "grip", the ball is never dropped on its own.

It writes only the command that was in the control file at the start (fetch_home's zero-speed stand with its head
pose) plus a "jaw" key. It ends without writing more when the control file holds somebody else's command (the app's
Stop or drive, another program), the brain leaves walk mode or turns torque off, or the brain state goes stale; if the
jaw was open at that moment it adds {"jaw": REST_DEG} to whatever command is in force so the jaw ends closed and the
other command's motion is untouched. Before a tug it never writes, so the jaw stays closed on the ball.
The last line printed is the JSON result: ok, reason (taken / timeout_holding / no_ball / stopped / ...), baseline,
the tug row.
"""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

CMD_FILE = "/tmp/duck_cmd.json"
BASELINE_S = 0.5       # s of held rows that set the seat opening
TUG_DEG = 1.5          # deg from the seat that counts (held spread <= 1.0 deg in every recorded hold)
TUG_ROWS = 3           # consecutive fresh rows beyond TUG_DEG (60 ms at 50 Hz); pulls out reached it in 2 to 3 ticks
OPEN_S = 3.0           # s the jaw stays open for the person to take the ball
REST_DEG = 2.0         # jaw_ctl's closed rest (a goal on the closed stop hums)
OPEN_CMD = "open"      # jaw_ctl "open" shortcut: OPEN_DEG, lowered by the pose caps
MAX_S = 60.0
STATE_MAX_AGE_S = 0.5  # approach.STATE_MAX_AGE_S
CLOSE_CONFIRM_S = 1.0  # s to see the brain take the close goal before ending anyway


def strip(cmd):
    return {k: v for k, v in cmd.items() if k not in ("quack",)} if isinstance(cmd, dict) else cmd


def base_of(cmd):
    """The stand command to keep: zero speeds and the head pose of the command in force; None if it walks."""
    if cmd is None:
        return {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}
    if not isinstance(cmd, dict) or cmd.get("mode") != "walk":
        return None
    if any(abs(float(cmd.get(k) or 0.0)) > 1e-3 for k in ("vx", "vy", "vtheta")) and cmd.get("for_s") is None:
        return None
    out = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}
    if cmd.get("head"):
        out["head"] = dict(cmd["head"])
    return out


def row_state(row):
    return dict(t=float(row["t"]), mode=row.get("mode"), torque=row.get("torque"), jaw_deg=row.get("jaw_deg"),
                jaw_tick=row.get("jaw_tick"), jaw_cur_ma=row.get("jaw_cur_ma"), jaw_goal=row.get("jaw_goal"),
                jaw_holding=bool(row.get("jaw_holding")), cmd=row.get("cmd"))


class HandOver:
    """Controller; brain rows, control-file writes and reads and the clock are injected (robot, tests).

    rows() -> list of new row_state dicts since the last call (oldest first); send(cmd) writes the control file;
    read_cmd() -> the control file's command or None."""

    def __init__(self, rows, send, read_cmd, now=time.time, log=print, max_s=MAX_S, open_s=OPEN_S,
                 tug_deg=TUG_DEG, tug_rows=TUG_ROWS, baseline_s=BASELINE_S):
        self.rows_fn, self.send_fn, self.read_cmd, self.now, self.log = rows, send, read_cmd, now, log
        self.max_s, self.open_s, self.tug_deg, self.tug_rows, self.baseline_s = max_s, open_s, tug_deg, tug_rows, baseline_s
        self.t0 = now()
        self.phase = "start"
        self.base = None        # the stand command kept
        self.ours = None        # the last command in the file that is ours (adopted at the start, then written)
        self.seat = []          # opening samples for the baseline
        self.baseline = None
        self.n_out = 0
        self.tug = None
        self.t_open = self.t_close = None
        self.last = None        # newest row
        self.result = None

    def _write(self, cmd):
        self.send_fn(cmd)
        self.ours = cmd

    def _foreign(self, file_cmd):
        return file_cmd is not None and self.ours is not None and strip(file_cmd) != strip(self.ours)

    def _end(self, ok, reason, **kw):
        jaw_open = self.phase == "open"
        if jaw_open:   # leave the jaw closed under whatever command is in force; its motion is not ours to change
            cur = self.read_cmd()
            cmd = dict(cur) if isinstance(cur, dict) else dict(self.base or {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0})
            cmd["jaw"] = REST_DEG
            self._write(cmd)
        self.phase = "done"
        self.result = dict(ok=ok, reason=reason, baseline_deg=self.baseline, tug=self.tug,
                           closed_after_open=jaw_open or self.t_close is not None,
                           secs=round(self.now() - self.t0, 2), **kw)
        self.log(f"handover: {reason}")
        return self.result

    def step(self):
        if self.phase == "done":
            return self.result
        now = self.now()
        new = self.rows_fn() or []
        if new:
            self.last = new[-1]
        st = self.last
        if st is None or now - st["t"] > STATE_MAX_AGE_S:
            if now - self.t0 > STATE_MAX_AGE_S or self.phase != "start":
                return self._end(False, "brain state stale")
            return None
        if st["mode"] != "walk" or st["torque"] is False:
            return self._end(False, f"brain left walk (mode {st['mode']}, torque {st['torque']})")
        file_cmd = self.read_cmd()
        if self.phase == "start":
            if st["jaw_goal"] != "grip" or not st["jaw_holding"]:
                return self._end(False, "no_ball", jaw_goal=st["jaw_goal"], jaw_deg=st["jaw_deg"])
            self.base = base_of(file_cmd)
            if self.base is None:
                return self._end(False, "not standing", cmd=file_cmd)
            self.ours = file_cmd if file_cmd is not None else None
            self.phase, self.t_phase = "seat", now
            self.log(f"handover: holding at {st['jaw_deg']} deg; waiting up to {self.max_s:g} s for a tug")
        if self._foreign(file_cmd):
            return self._end(False, "stopped", by=file_cmd)
        if self.phase in ("seat", "wait"):
            if now - self.t0 > self.max_s:
                return self._end(False, "timeout_holding", jaw_deg=st["jaw_deg"])
            for r in new:
                if r["jaw_goal"] != "grip":   # someone else moved the jaw
                    return self._end(False, "stopped", by=f"jaw goal {r['jaw_goal']!r}")
                d = r["jaw_deg"]
                if d is None:                  # no jaw reading: counts neither way
                    continue
                if self.phase == "seat":
                    if r["jaw_holding"]:
                        self.seat.append(d)
                    # the seat is set after baseline_s of rows, or at once when the ball starts to leave
                    if self.seat and (r["t"] - self.t_phase >= self.baseline_s or not r["jaw_holding"]):
                        s = sorted(self.seat)
                        self.baseline = s[len(s) // 2]
                        self.phase = "wait"
                        self.log(f"handover: seat {self.baseline} deg from {len(s)} rows")
                    if self.phase == "seat":
                        continue
                if abs(d - self.baseline) > self.tug_deg:
                    self.n_out += 1
                    if self.n_out >= self.tug_rows:
                        self.tug = dict(t=r["t"], jaw_deg=d, jaw_cur_ma=r.get("jaw_cur_ma"),
                                        dev_deg=round(d - self.baseline, 2))
                        cmd = dict(self.base, jaw=OPEN_CMD)
                        self._write(cmd)
                        self.phase, self.t_open = "open", now
                        self.log(f"handover: tug ({self.tug['dev_deg']:+.1f} deg from the seat): jaw open")
                        return None
                else:
                    self.n_out = 0
            return None
        if self.phase == "open":
            if now - self.t_open >= self.open_s:
                self._write(dict(self.base, jaw=REST_DEG))
                self.phase, self.t_close = "closing", now
            return None
        if self.phase == "closing":
            if st["jaw_goal"] == REST_DEG or now - self.t_close >= CLOSE_CONFIRM_S:
                return self._end(True, "taken", jaw_deg=st["jaw_deg"])
        return None


# --- robot side --------------------------------------------------------------------------------------------------
class Rows:
    """New brain-log rows from the end of the file at start."""

    def __init__(self, path):
        self.f = open(path, "rb")
        self.f.seek(0, os.SEEK_END)
        size = self.f.tell()
        self.f.seek(max(0, size - 4096))   # the newest row now, so the start check has a state
        self.f.readline()
        self.buf = b""

    def __call__(self):
        out = []
        chunk = self.f.read()
        if not chunk:
            return out
        self.buf += chunk
        *lines, self.buf = self.buf.split(b"\n")
        for ln in lines:
            try:
                out.append(row_state(json.loads(ln)))
            except (ValueError, KeyError, TypeError):
                continue
        return out


def read_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def send_file(path):
    def send(cmd):
        tmp = path + ".handover.tmp"
        with open(tmp, "w") as f:
            json.dump(cmd, f)
        os.replace(tmp, path)
    return send


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--max-s", type=float, default=MAX_S, help="s to wait for a tug; then it keeps holding and exits")
    ap.add_argument("--open-s", type=float, default=OPEN_S, help="s the jaw stays open after a tug")
    ap.add_argument("--tug-deg", type=float, default=TUG_DEG)
    ap.add_argument("--cmd", default=CMD_FILE)
    ap.add_argument("--log", default=None, help="walk_wired log (default: the running walk_wired's)")
    a = ap.parse_args(argv)
    log_path = a.log
    if not log_path:
        import approach as apc   # read only: find_log
        log_path = apc.find_log()
    if not log_path:
        sys.exit("no walk_wired log found: start the brain from the app first")
    ctl = HandOver(Rows(log_path), send_file(a.cmd), lambda: read_json(a.cmd), log=lambda s: print(s, flush=True),
                   max_s=a.max_s, open_s=a.open_s, tug_deg=a.tug_deg)
    import signal   # a parent's kill (voice_actor's stop) ends it like Ctrl-C: an open jaw is closed first
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        while ctl.phase != "done":
            ctl.step()
            time.sleep(0.02)
    except KeyboardInterrupt:
        ctl._end(False, "interrupted")
    print(json.dumps(ctl.result))


if __name__ == "__main__":
    main()
