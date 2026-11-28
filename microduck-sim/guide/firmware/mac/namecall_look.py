#!/usr/bin/env python3
"""One name-call look for Voice Mochi (R18): when voice_actor.py has heard "Mochi" and quacked, this runs namecall.py's
own look once (head up toward the caller, face finder, attention, drift home) if the duck stands idle, and does
nothing if it is busy. The quack stays voice_actor's; this program never plays one.

  python3 namecall_look.py [--lag SAMPLES --peak P]      # A7Z, started by voice_actor.py on an "ack"

Idle and busy are namecall.BrainGate.idle_why_not (the --follow-brain rule): idle is the walking policy at zero command,
no timed burst, no head pose another program wrote, no approach.py / seepick.py / pick_loop.py / ... running, nobody
else holding the phone app's driver lease, and no speed in the brain's rows of the last 3 s. Anything else, or anything
unreadable, is busy. While the look runs the same checks repeat every tick (the process list every 0.5 s); a task that
starts takes the head back at once and this program exits without writing again. SIGTERM (voice_actor before a fetch or
a stop) ends the look and leaves the plain zero-command walk, so the policy's own head pose returns.

Direction: Voice Mochi hears the call on the two ears only (ch0 left, ch1 right). ear_pair_lag() turns the wake's
stereo audio into the left-right GCC-PHAT lag that namecall.respond already reads as the side (12 of 12 sides on
camera-confirmed calls): with a clear lag the first look goes to bearing_prior.json's look angle on that side, without
one it goes straight ahead and up, and the face finder centres the caller either way. There is no front/back from two
ears; a caller behind is looked for in front first, as namecall does.

Head yaw is capped at --yaw-cap (default 0.6 rad): the S3 walking set has no robot record of head commands (2026-11-27
note: S3 trained with head yaw to about +-0.6 rad), against namecall's 1.40 on walk61.

Prints one JSON line when it decides ({"look": true|false, "why": ...}) and one when it ends ({"end": ...}).
"""
import argparse
import json
import os
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

LOOK_YAW_CAP = 0.6
LOOK_MAX_S = 25.0


def ear_pair_lag(stereo, noise_share=0.3, snr_db=3.0):
    """(lag, peak) of the left ear against the right over the last seconds of stereo audio around the wake (n x 2 at
    48 kHz, ch0 left, ch1 right), on namecall.CallLocaliser's own STFT, band and lag grid, so lag and peak read like the
    live "left-right" pair namecall.respond takes the side from (positive lag = the left ear later = the caller on the
    right; SIDE_LAG_MIN, SIDE_LAG_MIN_PEAK). Without namecall's onset the noise is the quietest noise_share of the
    frames, and the bins weigh by their SNR over it (the localiser's "soft" weight)."""
    import numpy as np
    import namecall as nc
    loc = nc.CallLocaliser(channels={"left": 0, "right": 1, "back": 0})
    x = np.asarray(stereo, np.float32)
    x = x - x.mean(axis=0)
    F = loc.stft(x)                                                     # (frames, 2, bins)
    if len(F) < 8:
        return None, 0.0
    power = (np.abs(F) ** 2).min(axis=1)                                 # both ears
    level = power.sum(axis=1)
    quiet = level <= np.quantile(level, noise_share)
    npsd = power[quiet].mean(axis=0) + 1e-14
    w = np.clip(10 * np.log10(power / npsd[None] + 1e-12) - snr_db, 0.0, 15.0) / 15.0
    total = float(w.sum())
    if total <= 0:
        return None, 0.0
    g = F[:, 0] * np.conj(F[:, 1])
    g = g / (np.abs(g) + 1e-30)
    acc = (g * w).sum(axis=0).astype(np.complex64) / total
    r = (loc.lag_mat @ acc).real
    k = int(np.argmax(r))
    return round(float(loc.lags[k]), 2), round(float(r[k]), 3)


def emit(**rec):
    rec["t"] = round(time.time(), 3)
    print(json.dumps(rec), flush=True)


class Stop(Exception):
    pass


def run_look(lag=None, peak=None, cmd=None, brain_logs=None, yaw_cap=LOOK_YAW_CAP, max_s=LOOK_MAX_S, face=True,
             now=time.time, sleep=time.sleep, procs=None, log_path=None, tick_s=0.02):
    """The look, once. Returns the end record. procs: a callable for the task-process scan (tests)."""
    import namecall as nc
    argv = ["--follow-brain", "--no-sound", "--no-person", "--no-keepalive"]
    if cmd:
        argv += ["--cmd", cmd]
    if brain_logs:
        argv += ["--brain-logs", brain_logs]
    a = nc.parse_args(argv)
    log = nc.Log(log_path, echo=False)
    n = nc.NameCall(a, log, now=now)
    n.head.yaw_cap = min(float(yaw_cap), nc.YAW_CAP)
    scan = procs or (lambda: nc.procs_named(nc.TASK_SCRIPTS))
    running = scan()
    ok, st = n.gate_ok()
    why = None if ok else (st or {}).get("why") or "no brain"
    if ok and st and st.get("mode") == "stand":
        why = "brain in stand mode (open-loop stand carries no head move)"
    if why is None:
        why = n.gate.idle_why_not(st, own=None, procs=running)
    if why:
        emit(look=False, why=f"busy, quack only: {why}")
        return dict(end="busy", why=why)
    det = dict(t=now(), keyword="MOCHI", source="voice_actor", az_rad=0.0, az_deg=0.0)
    if lag is not None:
        det["pairs"] = {"left-right": dict(lag=float(lag), peak=float(1.0 if peak is None else peak))}
    if face and not getattr(a, "no_face", False):
        try:
            from facefind import FaceFinder
            n.finder = FaceFinder(person=False, on_demand=True).start()
        except Exception as e:       # no camera daemon or models: the look holds the heard direction
            n.finder = None
            log.write("warn", why=f"face finder not started: {e!r}")
    rec = n.respond(det, now())
    emit(look=True, side=rec.get("side"), side_lag=rec.get("side_lag"), target_yaw=rec.get("target_yaw"),
         yaw_cap=n.head.yaw_cap)
    t0 = now()
    next_scan = t0 + 0.5
    end, taken = "done", False
    try:
        while True:
            t = now()
            if t >= next_scan:
                running, next_scan = scan(), t + 0.5
                ok, st = n.gate_ok()
                if not ok:
                    end, taken = f"brain left rest: {st.get('why') if st else 'no brain'}", True
                    break
            busy = n.gate.busy_now(None, own=n._own_cmd(), procs=running)
            if busy:
                end, taken = f"busy: {busy}", True
                break
            if not n.motion_tick(t):
                end, taken = "control file taken by another program", True
                break
            if not n.head.active and n.attend_until is None and n.turn is None:
                break
            if t - t0 > max_s:
                end = "time cap"
                break
            sleep(tick_s)
    except Stop:
        end = "stopped (SIGTERM)"
    finally:
        if n.finder is not None:
            try:
                n.finder.stop()
            except Exception:
                pass
        if not taken and n.writer is not None:
            cur = nc.read_cmd_file(n.writer.path)
            if n.writer.mine is not None and nc.without_quack(cur) == nc.without_quack(n.writer.mine):
                n.writer.write(None)   # the plain zero-command walk: the policy's own head pose comes back
    out = dict(end=end, s=round(now() - t0, 2), writes=n.writer.writes if n.writer else 0)
    emit(**out)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--lag", type=float, default=None, help="left-right ear lag of the call, 48 kHz samples (ear_pair_lag)")
    ap.add_argument("--peak", type=float, default=None, help="its GCC-PHAT peak")
    ap.add_argument("--cmd", default=None)
    ap.add_argument("--brain-logs", default=None)
    ap.add_argument("--yaw-cap", type=float, default=LOOK_YAW_CAP)
    ap.add_argument("--max-s", type=float, default=LOOK_MAX_S)
    ap.add_argument("--no-face", action="store_true")
    ap.add_argument("--log", default=os.path.expanduser(time.strftime("~/duck-logs/namecall_look_%m%d-%H%M%S.jsonl")))
    a = ap.parse_args(argv)

    def term(*_):
        raise Stop()
    signal.signal(signal.SIGTERM, term)
    run_look(lag=a.lag, peak=a.peak, cmd=a.cmd, brain_logs=a.brain_logs, yaw_cap=a.yaw_cap, max_s=a.max_s,
             face=not a.no_face, log_path=a.log)


if __name__ == "__main__":
    main()
