#!/usr/bin/env python3
"""arm_aim: Shawn aims the MicroDuck's ball pick with the OMX-AI leader arm; the deployed seepick61 policy does the bend,
the balance and the jaw.

    python3 arm_aim.py --fake-arm --dry-run        # no hardware, commands printed
    python3 arm_aim.py --dry-run                   # real leader (read only), commands printed, nothing written
    python3 arm_aim.py                             # real leader, commands written to the A7Z's control file

Run it with the omx-local venv (dynamixel_sdk, pyserial): ~/code/robotics/omx-local/.venv/bin/python arm_aim.py ...

What it does, 20 times a second:
  1. Reads the leader's six present positions (address 132, IDs 1-6). Nothing is written to the leader: its torque stays
     as it is (off), and the script refuses to start when the leader reports torque on.
  2. The pose at start is the zero, meaning the ball at AIM_ZERO (x 0.085, y 0). Base yaw moves the aim sideways
     (Y_M_PER_DEG), shoulder plus elbow move it forward and back (X_M_PER_DEG), clamped to AIM_X and AIM_Y.
  3. A squeeze of the gripper trigger past SQUEEZE_DEG for SQUEEZE_TICKS ticks starts one pick: the same command
     seepick.SeePick.pick_cmd writes, {"mode": "seepick", "phase": 1.0, "object": {"x", "y", "size", "t"}}. Only one
     pick per run. Before the squeeze nothing at all is written.
  4. While the pick runs the object is rewritten every STREAM_PERIOD_S with a fresh t, following the arm, until
     STREAM_END_S after the start. Then nothing more is written: walk_wired.py hands back to walk mode at phase 0.9
     (3.6 s) by rewriting the file itself, and a seepick command after that would start a second pick from phase 0
     (seepick.p_pick stops at sp_phase 0.85 for the same reason). No release and no jaw command: the policy's mouth
     timeline drives the jaw and the fetch ends holding.

What reaches the robot (the object sent, as opposed to the aim shown) is clamped to the pick window seepick61 was trained
on, SEND_X and SEND_Y: a sighting outside it moved a pick's object to x 0.0395 on 2026-11-28 and the duck fell
(seepick.p_pick). The readout marks an aim outside that window with "clip".

How the command reaches the robot: the same writer as the phone remote page. One ssh session to the A7Z runs
microduck-simulator/desktop/duck-command.py (passed as base64 on the command line, as app/a7z-bridge.mjs does), which
writes walk_wired's control file atomically and holds the driver lease (client "arm-aim"); a request refused because
another page drives stops this script. Before the squeeze is honoured the command in force must be walk mode.

Every tick goes to /tmp/arm_aim_<stamp>.jsonl (arm degrees, aim, sent object, phase, answers).
"""
import argparse
import base64
import json
import os
import pathlib
import queue
import subprocess
import sys
import threading
import time

HERE = pathlib.Path(__file__).resolve().parent
DUCK_COMMAND = HERE.parents[2] / "microduck-simulator/desktop/duck-command.py"

# --- leader arm (omx-local/check_hardware.py, follow_all.py) ------------------------------------------------------------
LEADER_SERIAL = "0899F43F5157375037202020FF112D0A"
LEADER_BAUD = 1_000_000
NAMES = ("base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "gripper")   # IDs 1..6
ADDR_POSITION, ADDR_TORQUE = 132, 64
DEG_PER_TICK = 360.0 / 4096.0

# --- mapping --------------------------------------------------------------------------------------------------------
HZ = 20.0
AIM_ZERO = (0.085, 0.0)          # m, foot frame: the aim when the arm is at its start pose
AIM_X = (0.045, 0.12)            # m: the aim's forward range
AIM_Y = (-0.045, 0.045)          # m: the aim's side range (+ = the duck's left)
Y_M_PER_DEG = (AIM_Y[1] - AIM_Y[0]) / 30.0     # about 30 deg of base yaw sweeps the whole side range (0.003 m/deg)
X_M_PER_DEG = (AIM_X[1] - AIM_X[0]) / 30.0     # about 30 deg of reach sweeps the whole forward range (0.0025 m/deg)
BASE_SIGN = 1.0                  # base turned counter-clockwise seen from above (Dynamixel +) -> aim to the left. Not
#                                  checked on the leader yet: --flip-y reverses it if the readout moves the wrong way
REACH_SIGNS = {"shoulder": 1.0, "elbow": 1.0}   # reach = shoulder + elbow change, deg; a forward lean of the arm should
#                                  read +. Not checked on the leader yet: --flip-x reverses both
SQUEEZE_DEG = 15.0               # deg the trigger moves from its start pose (either direction: the leader's trigger sign
#                                  is reversed against the follower, follow_all.py) to count as a squeeze
SQUEEZE_TICKS = 2                # successive ticks past SQUEEZE_DEG (0.1 s): one noisy read starts nothing

# --- what is sent (walk_brain.py seepick, seepick.py) ----------------------------------------------------------------
SEND_X = (0.057, 0.105)          # m: the pick window seepick61 was trained on (walk_brain header, seepick.PICK_FAR_X)
SEND_Y = (-0.03, 0.03)           # m
OBJ_SIZE = 0.012                 # m: the ball's width as given to the policy
STREAM_PERIOD_S = 0.1            # s: seepick.CMD_PERIOD, the pick command is rewritten at least this often
STREAM_END_S = 3.0               # s after the start: last rewrite (phase <= 0.75 of the 4 s SP_PERIOD; the brain's phase
#                                  starts at or after our write, so this is phase 0.75 at most; seepick stops at 0.85)
CLIENT = {"id": "arm-aim", "name": "arm aim (OMX leader)"}
SSH_OPTS = ["-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4", "-o", "ServerAliveInterval=2",
            "-o", "ServerAliveCountMax=2", "-o", "LogLevel=ERROR"]   # app/a7z-bridge.mjs SSH_OPTS, plus quiet


def clamp(v, lo, hi):
    return min(max(v, lo), hi)


def wrap_ticks(d):
    return (d + 2048) % 4096 - 2048


def aim_from(delta, flip_x=False, flip_y=False):
    """Arm change from the start pose (deg per joint) -> (aim x, aim y, reach deg, squeeze deg). The aim is clamped to
    AIM_X / AIM_Y."""
    reach = sum(REACH_SIGNS[n] * delta[n] for n in REACH_SIGNS) * (-1.0 if flip_x else 1.0)
    yaw = BASE_SIGN * delta["base"] * (-1.0 if flip_y else 1.0)
    x = clamp(AIM_ZERO[0] + X_M_PER_DEG * reach, *AIM_X)
    y = clamp(AIM_ZERO[1] + Y_M_PER_DEG * yaw, *AIM_Y)
    return x, y, reach, abs(delta["gripper"])


def send_object(x, y, t):
    """The object as the robot gets it: clamped to the trained pick window."""
    sx, sy = clamp(x, *SEND_X), clamp(y, *SEND_Y)
    return {"x": round(sx, 4), "y": round(sy, 4), "size": OBJ_SIZE, "t": round(t, 3)}, (sx, sy) != (x, y)


def pick_cmd(obj):
    return {"mode": "seepick", "phase": 1.0, "object": obj}


class Aimer:
    """The aim and the one-shot pick, free of I/O. step(now, delta) -> (command or None, readout dict)."""

    def __init__(self, flip_x=False, flip_y=False, stream=False):
        # stream=False (default): the aim at the squeeze is held for the whole pick (fresh t only), as seepick.py's
        # PICK_TRACK = False does, because both mid-bow object moves on 2026-11-28 missed and one fell.
        # stream=True follows the arm during the bow, the condition that missed; only on purpose (--stream).
        self.flip_x, self.flip_y, self.stream = flip_x, flip_y, stream
        self.frozen = None
        self.phase = "aim"            # aim -> pick -> done
        self.squeeze_n = 0
        self.t_start = None
        self.t_sent = -1e9
        self.refused = None           # why a squeeze was not honoured (robot not in walk mode)

    def step(self, now, delta, robot_ready=True):
        x, y, reach, sq = aim_from(delta, self.flip_x, self.flip_y)
        if self.phase != "aim" and not self.stream and self.frozen is not None:
            obj, clipped = send_object(*self.frozen, now)
        else:
            obj, clipped = send_object(x, y, now)
        cmd = None
        if self.phase == "aim":
            self.squeeze_n = self.squeeze_n + 1 if sq >= SQUEEZE_DEG else 0
            if self.squeeze_n >= SQUEEZE_TICKS:
                ok, why = robot_ready() if callable(robot_ready) else (robot_ready, "robot not ready")
                if ok:
                    self.phase, self.t_start, self.t_sent, cmd = "pick", now, now, pick_cmd(obj)
                    self.frozen = (x, y)
                    self.refused = None
                else:
                    self.refused = why
                    self.squeeze_n = -10 ** 9   # one refusal per squeeze: release the trigger (resets to 0) to try again
        elif self.phase == "pick":
            if now - self.t_start >= STREAM_END_S:
                self.phase = "done"
            elif now - self.t_sent >= STREAM_PERIOD_S - 1e-6:
                cmd, self.t_sent = pick_cmd(obj), now
        pick_s = None if self.t_start is None else round(now - self.t_start, 2)
        return cmd, dict(x=round(x, 4), y=round(y, 4), reach_deg=round(reach, 1), squeeze_deg=round(sq, 1),
                         sent=obj, clipped=clipped, phase=self.phase, pick_s=pick_s, refused=self.refused)


# --- arms -------------------------------------------------------------------------------------------------------------
class FakeArm:
    """Scripted leader: rest, base left 10 deg, reach +6 deg, squeeze at 3 s, aim drifts 1.5 deg forward during the pick."""

    def __init__(self, clock=time.monotonic):
        self.clock, self.t0 = clock, clock()

    def read_deg(self):
        t = self.clock() - self.t0
        ramp = lambda a, b: clamp((t - a) / (b - a), 0.0, 1.0)
        return {"base": 10.0 * ramp(0.5, 1.5), "shoulder": 3.0 * ramp(1.5, 2.5) + 1.5 * ramp(3.5, 4.5),
                "elbow": 3.0 * ramp(1.5, 2.5), "wrist_pitch": 0.0, "wrist_roll": 0.0,
                "gripper": 25.0 * ramp(3.0, 3.1)}

    def close(self):
        pass


class LeaderArm:
    """The OMX-AI leader, read only (no register is ever written)."""

    def __init__(self):
        from serial.tools import list_ports
        from dynamixel_sdk import PacketHandler, PortHandler
        dev = next((p.device for p in list_ports.comports() if p.serial_number == LEADER_SERIAL), None)
        if dev is None:
            raise SystemExit(f"leader arm (USB serial {LEADER_SERIAL}) is not plugged into this Mac")
        self.port, self.pk = PortHandler(dev), PacketHandler(2.0)
        if not (self.port.openPort() and self.port.setBaudRate(LEADER_BAUD)):
            raise SystemExit(f"cannot open {dev}")
        on = [n for n in NAMES if self._read(n, ADDR_TORQUE, 1)]
        if on:
            self.port.closePort()
            raise SystemExit(f"leader torque is on for {on}; this tool only reads a limp leader")
        self.start = {n: self._read(n, ADDR_POSITION, 4) for n in NAMES}
        self.raw = dict(self.start)

    def _read(self, name, addr, size):
        v, c, e = getattr(self.pk, f"read{size}ByteTxRx")(self.port, NAMES.index(name) + 1, addr)
        if c or (e & 0x7F):
            raise RuntimeError(f"leader {name} address {addr}: comm={c} error={e}")
        return v

    def read_deg(self):
        self.raw = {n: self._read(n, ADDR_POSITION, 4) for n in NAMES}
        return {n: wrap_ticks(self.raw[n] - self.start[n]) * DEG_PER_TICK for n in NAMES}

    def close(self):
        self.port.closePort()


# --- writers ----------------------------------------------------------------------------------------------------------
class DryWriter:
    def __init__(self, out=print):
        self.out = out

    def ready(self):
        return True, ""

    def send(self, cmd):
        self.out("\nDRY " + json.dumps(cmd))
        return {"ok": True, "dry": True}

    def close(self):
        pass


class RobotWriter:
    """duck-command.py on the A7Z over one ssh session, the phone remote's writer (app/a7z-bridge.mjs)."""

    def __init__(self, host="a7z"):
        code = base64.b64encode(DUCK_COMMAND.read_bytes()).decode()
        remote = f"exec python3 -u -c 'import sys,base64;exec(base64.b64decode(sys.argv[1]))' {code}"
        self.proc = subprocess.Popen(["ssh", *SSH_OPTS, host, remote], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE, text=True, bufsize=1)
        self.answers, self.n = queue.Queue(), 0
        threading.Thread(target=self._pump, daemon=True).start()
        hello = self._wait(lambda a: a.get("ready"), 15.0)
        if hello is None:
            raise SystemExit("the A7Z command writer did not answer: " + (self.proc.stderr.read() if self.proc.poll()
                                                                          is not None else "timeout"))
        self.hello = hello

    def _pump(self):
        for line in self.proc.stdout:
            try:
                self.answers.put(json.loads(line))
            except ValueError:
                pass

    def _wait(self, match, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                a = self.answers.get(timeout=max(0.01, end - time.monotonic()))
            except queue.Empty:
                break
            if match(a):
                return a
        return None

    def _req(self, req, timeout):
        self.n += 1
        n = self.n
        self.proc.stdin.write(json.dumps(dict(req, n=n)) + "\n")
        self.proc.stdin.flush()
        return self._wait(lambda a: a.get("n") == n, timeout)

    def ready(self):
        a = self._req({"op": "read"}, 2.0)
        cur = (a or {}).get("current") or {}
        if a is None:
            return False, "the A7Z did not answer a read"
        if cur.get("mode") != "walk":
            return False, f"the command in force is {cur.get('mode')!r}, not walk mode: stand the duck first"
        return True, ""

    def send(self, cmd):
        a = self._req({"op": "set", "cmd": cmd, "client": CLIENT}, 1.0)
        if a is None:
            raise RuntimeError("the A7Z did not answer a write within 1 s")
        if not a.get("ok"):
            raise RuntimeError(f"write refused: {a.get('error')}")
        return a

    def close(self):
        try:
            self._req({"op": "release", "id": CLIENT["id"]}, 1.0)
            self.proc.stdin.close()
        except (OSError, ValueError):
            pass
        self.proc.terminate()


# --- loop -------------------------------------------------------------------------------------------------------------
def readout(r):
    s = r["sent"]
    clip = " clip" if r["clipped"] else ""
    tail = f" {r['pick_s']:.1f}s" if r["pick_s"] is not None else ""
    ref = f"  REFUSED: {r['refused']}" if r["refused"] else ""
    return (f"aim x {r['x'] * 100:5.1f} y {r['y'] * 100:+5.1f} cm | sent x {s['x'] * 100:5.1f} y {s['y'] * 100:+5.1f}"
            f"{clip} | reach {r['reach_deg']:+5.1f} squeeze {r['squeeze_deg']:4.1f} | {r['phase']}{tail}{ref}")


def run(arm, writer, aimer, seconds=None, log_path=None, clock=time.monotonic, wall=time.time, sleep=time.sleep,
        out=sys.stdout):
    log = open(log_path, "a") if log_path else None
    t0, k = clock(), 0
    tty = out.isatty() if hasattr(out, "isatty") else False
    try:
        while seconds is None or clock() - t0 < seconds:
            tick = clock()
            delta = arm.read_deg()
            now = wall()
            cmd, r = aimer.step(now, delta, robot_ready=writer.ready)
            ans = writer.send(cmd) if cmd is not None else None
            line = readout(r)
            out.write(("\r" + line + " " * 4) if tty else (line + "\n"))
            out.flush()
            if log:
                log.write(json.dumps(dict(t=round(now, 3), arm={n: round(v, 2) for n, v in delta.items()},
                                          **r, cmd=cmd, answer=ans)) + "\n")
            k += 1
            sleep(max(0.0, t0 + k / HZ - clock()))
    finally:
        if log:
            log.close()
    return aimer


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true", help="print the commands instead of writing them")
    ap.add_argument("--fake-arm", action="store_true", help="scripted arm angles, no hardware")
    ap.add_argument("--seconds", type=float, default=None, help="stop after this long (default: Ctrl+C)")
    ap.add_argument("--stream", action="store_true",
                    help="keep following the arm during the bow (default: hold the aim from the squeeze)")
    ap.add_argument("--flip-x", action="store_true", help="reverse the reach direction")
    ap.add_argument("--flip-y", action="store_true", help="reverse the base direction")
    ap.add_argument("--host", default="a7z")
    ap.add_argument("--log", default=f"/tmp/arm_aim_{time.strftime('%m%d-%H%M%S')}.jsonl")
    a = ap.parse_args(argv)
    arm = FakeArm() if a.fake_arm else LeaderArm()
    writer = DryWriter() if a.dry_run else RobotWriter(a.host)
    print(f"arm_aim: zero = x {AIM_ZERO[0]} y {AIM_ZERO[1]}; squeeze the trigger to start one pick. "
          f"{'DRY RUN, nothing written' if a.dry_run else 'writing to ' + a.host}. log {a.log}", flush=True)
    try:
        run(arm, writer, Aimer(a.flip_x, a.flip_y, a.stream), a.seconds, a.log)
    except KeyboardInterrupt:
        pass   # no command on the way out: a mode change written into the bend is what seepick.p_pick refuses too
    finally:
        print("", flush=True)
        writer.close()
        arm.close()


if __name__ == "__main__":
    main()
