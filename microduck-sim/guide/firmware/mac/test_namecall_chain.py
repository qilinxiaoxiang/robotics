"""namecall.py off the robot: head path (take -> walk_brain head command), control-file writer, brain gate, lock probe,
and the whole sound-to-command chain on a synthetic 4-channel scene.

  pet/.venv/bin/python -m pytest microduck-sim/guide/firmware/mac/test_namecall_chain.py -q
"""
import fcntl
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import namecall as nc  # noqa: E402
from pet.express.duck import HEAD_JOINTS, HEAD_RANGE, ema  # noqa: E402

FS, B = nc.FS, nc.BLOCK


def args(**kw):
    base = dict(threshold_db=12.0, rise_db=6.0, refractory=2.5, floor_tau=3.0, swap_ears=False, no_head=False, seed=3,
                smooth=False, idle=False, no_sound=True, bank_dir="/tmp/namecall_test_bank", sounds=None, mute=True,
                cmd="/tmp/namecall_test_cmd.json", dry=False, no_gate=True, brain_logs="/nonexistent/*.jsonl", pitch=0.2,
                once=0, default_head_file=None)
    base.update(kw)
    return type("A", (), base)()


# --- head path

def test_take_runs_under_head_range_and_lands_near_the_caller():
    hp = nc.HeadPath(seed=1, default=dict(nc.DEFAULT_HEAD))
    perf = hp.start(0.0, 0.8, 0.2)
    assert perf.take in ("quick_snap", "curious_turn", "double_take", "groggy", "glance")
    rows, events = [], []
    t = 0.0
    while True:
        head, ev, active = hp.tick(t)
        events += ev
        if head is None:
            break
        rows.append([head[j] - nc.DEFAULT_HEAD[j] for j in HEAD_JOINTS])
        t += 0.02
        if not active:
            break
    r = np.array(rows)
    assert len(r) > 50 and (np.abs(r) <= np.asarray(HEAD_RANGE) + 1e-9).all()      # trained head command range
    c = ema(r)                                                                     # what walk_brain's EMA produces
    k = int(round((perf.arrival or 1.0) / 0.02))
    assert abs(c[min(k + 10, len(c) - 1), 2] - 0.8) < 0.25 or np.abs(c[:, 2] - 0.8).min() < 0.15   # yaw reached the caller
    assert abs(c[-1, 2]) < 0.3 and (r[-1] == 0).all()        # content_idle drifted home and the last command is the default
    calls = [e for e in events if e.get("kind") == "call"]
    if calls:
        assert all(0.7 < e["pitch"] < 1.4 for e in calls)
        assert calls[0]["t_abs"] >= (perf.arrival or 0) * 0.5


def test_response_looks_up_to_a_standing_face():
    """The default gaze pitch sends head_pitch to its look-up cap (negative = up on this robot, approach.py;
    face-view-20261029: -0.75 absolute puts a standing face in frame from 1-2 m). The first robot name-call of
    2026-10-30 pitched the head DOWN (card signs inverted)."""
    for seed in range(4):
        hp = nc.HeadPath(seed=seed, default=dict(nc.DEFAULT_HEAD))
        perf = hp.start(0.0, 0.5)
        rows, t = [], 0.0
        while True:
            head, ev, active = hp.tick(t)
            if head is None:
                break
            rows.append([head[j] - nc.DEFAULT_HEAD[j] for j in HEAD_JOINTS])
            t += 0.02
            if not active:
                break
        c = ema(np.array(rows))
        k = int(round((perf.arrival or 1.0) / 0.02))
        at_arrival = c[min(k + 10, len(c) - 1)]
        assert at_arrival[1] < -0.7, (perf.take, at_arrival)       # head_pitch well up (cap -1.10)
        assert (c[:, 1] > 0.1).sum() == 0, perf.take                 # never a look DOWN on the way
        assert at_arrival[0] >= -0.05, (perf.take, at_arrival)      # the neck does not drop the head


def test_playback_keepalive_starts_before_capture_and_stops():
    import subprocess as sp
    started = []

    class Fake:
        def __init__(self, cmd, **kw):
            started.append(cmd)
            self.killed = False
            self.returncode = None
            self.stderr = sp.PIPE

        def poll(self):
            return 0 if self.killed else None

        def kill(self):
            self.killed = True
            self.returncode = -9

        def wait(self, timeout=None):
            return self.returncode

    ka = nc.PlaybackKeepAlive(popen=Fake).start(settle_s=0.0)
    assert ka.alive and started == [list(nc.KEEPALIVE_CMD)]
    assert started[0][0] == "aplay" and "/dev/zero" in started[0] and "-D" not in started[0]   # the ALSA default (dmix + softvol)
    ka.stop()
    assert not ka.alive

    def failing(cmd, **kw):
        raise FileNotFoundError("aplay")

    kb = nc.PlaybackKeepAlive(popen=failing).start(settle_s=0.0)
    assert not kb.alive and "aplay" in kb.err     # the program goes on without it


def test_calls_from_behind_turn_as_far_as_the_cap():
    hp = nc.HeadPath(seed=2, default=dict(nc.DEFAULT_HEAD))
    hp.start(0.0, math.radians(150), 0.2)
    assert hp.last["behind"] and abs(hp.last["yaw"] - nc.YAW_CAP) < 1e-9
    hp2 = nc.HeadPath(seed=2, default=dict(nc.DEFAULT_HEAD))
    hp2.start(0.0, math.radians(-150), 0.2)
    assert abs(hp2.last["yaw"] + nc.YAW_CAP) < 1e-9


def test_no_repeat_take_and_smooth_mode_never_exceeds_the_take():
    hp = nc.HeadPath(seed=5, default=dict(nc.DEFAULT_HEAD), preinverse=False)
    takes = []
    t = 0.0
    for i in range(6):
        perf = hp.start(t, 0.7 * (1 if i % 2 == 0 else -1), 0.2)
        takes.append(perf.take)
        t_end = hp.active_until
        peak = 0.0
        while t < t_end:
            head, _, _ = hp.tick(t)
            if head is not None:
                peak = max(peak, abs(head["head_yaw"]))
            t += 0.02
        assert peak <= 1.4 + 1e-6
        t += 1.0
    assert all(a != b for a, b in zip(takes, takes[1:]))


def test_want_head_is_absolute_model_rad():
    hp = nc.HeadPath(seed=1, default={"neck_pitch": 0.349, "head_pitch": 0.349, "head_yaw": 0.0, "head_roll": 0.0})
    hp.start(0.0, 0.5, 0.2)
    head, _, _ = hp.tick(1.0)
    assert set(head) == set(HEAD_JOINTS)
    assert abs(head["head_pitch"] - 0.349) < 1.2 and abs(head["head_yaw"]) < 1.41


# --- control file

def test_writer_writes_zero_walk_and_yields_to_other_writers(tmp_path):
    p = str(tmp_path / "cmd.json")
    w = nc.CmdWriter(p)
    assert w.write({"head_yaw": 0.3})
    cmd = json.load(open(p))
    assert cmd["mode"] == "walk" and cmd["vx"] == 0 and cmd["vy"] == 0 and cmd["vtheta"] == 0
    assert cmd["head"] == {"head_yaw": 0.3}
    assert w.write({"head_yaw": 0.4})                       # its own last command: fine
    json.dump({"mode": "walk", "vx": 0.25, "vy": 0, "vtheta": 0}, open(p, "w"))
    assert not w.write({"head_yaw": 0.5})                   # someone started a walk: yield
    assert json.load(open(p))["vx"] == 0.25
    json.dump({"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0, "quack": 3}, open(p, "w"))
    # a quack merged into the zero walk (voice_actor's name quack, R18): claimable, and the counter is kept so the brain
    # neither loses nor repeats that quack (before 2026-11-28 the writer yielded and the look never followed the ack)
    assert w.write({"head_yaw": 0.5}) and json.load(open(p))["quack"] == 3
    json.dump({"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}, open(p, "w"))
    assert w.write({"head_yaw": 0.5})                       # a plain zero walk: claimable
    json.dump({"mode": "off"}, open(p, "w"))
    assert not w.write(None)


# --- brain gate

def brain_log(path, mode, cmd, age=0.0, **extra):
    row = dict(t=time.time() - age, mode=mode, cmd=cmd, torque=True, q=[0] * 14, **extra)
    with open(path, "a") as f:
        f.write(json.dumps(row) + "\n")


def test_gate_accepts_walk_zero_and_stand_only(tmp_path):
    log = str(tmp_path / "duck_wired_log_x.jsonl")
    g = nc.BrainGate(str(tmp_path / "duck_wired_log_*.jsonl"), str(tmp_path / "cmd.json"))
    assert not g.state()["ok"] and "no brain tick log" in g.state()["why"]
    brain_log(log, "monitor", {"mode": "monitor"})
    assert not g.state()["ok"] and "monitor" in g.state()["why"]
    brain_log(log, "walk", {"mode": "walk", "vx": 0.25, "vy": 0, "vtheta": 0})
    assert not g.state()["ok"] and "walking" in g.state()["why"]
    brain_log(log, "walk", {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0})
    assert g.state()["ok"] and g.state()["mode"] == "walk"
    brain_log(log, "stand", {"mode": "stand"})
    assert g.state()["ok"] and g.state()["mode"] == "stand"
    brain_log(log, "sit", {"mode": "sit"})
    assert not g.state()["ok"]
    brain_log(log, "sit", {"mode": "sit"}, sit_phase="down")
    assert not g.state()["ok"] and "down" in g.state()["why"]
    brain_log(log, "walk", {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}, age=3.0)
    assert not g.state()["ok"] and "stale" in g.state()["why"]
    # a torn last line is skipped, the previous complete one counts
    brain_log(log, "walk", {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0})
    with open(log, "a") as f:
        f.write('{"t": 1, "mode": "wal')
    assert g.state()["ok"]


def test_seated_answer_writes_sit_with_a_slow_tilted_head_and_never_a_walk(tmp_path):
    """R12 (Shawn 2026-11-01: 坐着的时候也能响应我们的呼唤 ... 只要坐着歪头就行了): a finished seat passes the gate,
    the writer takes over the sit command and keeps it a sit command, the head turns at most SIT_HEAD_RATE and tilts
    toward the caller's side, and no body turn is planned."""
    log, p = str(tmp_path / "duck_wired_log_s.jsonl"), str(tmp_path / "cmd.json")
    json.dump({"mode": "sit"}, open(p, "w"))
    brain_log(log, "sit", {"mode": "sit"}, sit_phase="seated")
    a = args(cmd=p, no_gate=False, brain_logs=str(tmp_path / "duck_wired_log_*.jsonl"), no_turn=False)
    n = nc.NameCall(a, nc.Log(None))
    ok, st = n.gate_ok()
    assert ok and st["seated"] and n.seated and n.writer.seated and n.head.seated
    n.head.start(0.0, 1.5, 0.2, hold=True)
    rows, t = [], 0.0
    while t < 4.0:
        head, _, _ = n.head.tick(t)
        assert n.writer.write(head)
        cmd = json.load(open(p))
        assert cmd["mode"] == "sit" and set(cmd) == {"mode", "head"}
        rows.append([head[j] - nc.DEFAULT_HEAD[j] for j in HEAD_JOINTS])
        t += 0.02
    r = np.array(rows)
    assert (np.abs(np.diff(r, axis=0)) <= nc.SIT_HEAD_RATE * 0.02 + 1e-9).all()     # no jerk from the seat
    assert r[-1, 2] > nc.YAW_CAP - 0.1 and r[-1, 3] > 0.2                           # turned to the left and tilted
    assert (np.abs(r) <= np.asarray(HEAD_RANGE) + 1e-9).all()
    assert not n.writer.write(None, vtheta=0.3) or json.load(open(p)) == {"mode": "sit"}   # a turn request stays a sit
    json.dump({"mode": "walk", "vx": 0.2, "vy": 0, "vtheta": 0}, open(p, "w"))
    assert not n.writer.write(head)                                                 # someone stood it up: yield


def test_full_glance_reaches_the_trained_yaw_without_a_body_share():
    """R11 / D-038: a caller at 90 deg gets the head at YAW_CAP (1.40), not the 0.6 left over when the library's
    ORIENT share past its 1.2 orient_threshold counter-rotates the head for a body turn that never comes."""
    hp = nc.HeadPath(seed=4, default=dict(nc.DEFAULT_HEAD))
    hp.start(0.0, math.pi / 2, 0.2, hold=True)
    rows, t = [], 0.0
    while t < 3.0:
        head, _, _ = hp.tick(t)
        rows.append([head[j] - nc.DEFAULT_HEAD[j] for j in HEAD_JOINTS])
        t += 0.02
    c = ema(np.array(rows))
    assert abs(c[-1, 2] - nc.YAW_CAP) < 0.05 and (np.abs(np.array(rows)) <= np.asarray(HEAD_RANGE) + 1e-9).all()


def test_gate_follows_the_newest_log(tmp_path):
    a, b = str(tmp_path / "duck_wired_log_a.jsonl"), str(tmp_path / "duck_wired_log_b.jsonl")
    brain_log(a, "walk", {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0})
    g = nc.BrainGate(str(tmp_path / "duck_wired_log_*.jsonl"))
    assert g.state()["ok"]
    time.sleep(0.02)
    brain_log(b, "monitor", {"mode": "monitor"})
    os.utime(b, None)
    assert not g.state()["ok"] and g.state()["log"] == b


def test_lock_probe_sees_a_holder_and_never_keeps_the_lock(tmp_path):
    p = str(tmp_path / "duck-hw.lock")
    assert nc.lock_free(p)
    assert nc.lock_free(p)                      # the probe released it
    f = open(p, "a")
    fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    assert not nc.lock_free(p)                  # a brain holds it
    fcntl.flock(f, fcntl.LOCK_UN)
    assert nc.lock_free(p)


# --- the chain on a synthetic scene

def scene(calls, dur, seed=0, el=35.0):
    """White noise at 20 dB SNR with calls from the given azimuths, the caller standing (elevation el, the call
    localiser's default prior)."""
    rng = np.random.default_rng(seed)
    n = int(dur * FS)
    sig = nc.synth_call(seed=seed)
    rms = float(np.sqrt(np.mean(sig ** 2)))
    x = rng.standard_normal((n, 4)).astype(np.float32) * rms * 10 ** (-20 / 20)
    x[:, 3] = 0
    for t, az in calls:
        y, _ = nc.render_scene(sig, math.radians(az), pre_s=0.0, post_s=0.0, snr_db=200, seed=seed, el_rad=math.radians(el))
        i = int(t * FS)
        x[i:i + len(y)] += y[: n - i]
    return x


def blocks(x):
    for i in range(0, len(x) - B + 1, B):
        yield i / FS, x[i:i + B]


def test_chain_sound_to_commands(tmp_path):
    cmd = str(tmp_path / "cmd.json")
    a = args(cmd=cmd, log=None)
    log = nc.Log(str(tmp_path / "nc.jsonl"), echo=False)
    n = nc.NameCall(a, log, now=lambda: 0.0)
    n.head.default = dict(nc.DEFAULT_HEAD)
    rows = []
    # the scene renders bearings in the resting head frame, so the second call waits until the attention phase
    # (ATTEND_S after the first) has let the head drift home; a call during the hold is heard in the turned frame
    dets = n.run_blocks(blocks(scene([(1.5, 60), (15.5, -45)], 19.0)), head_rows=rows)
    assert [round(d["t"], 1) for d in dets] == [1.5, 15.5]
    assert abs(dets[0]["az_deg"] - 60) < 4 and abs(dets[1]["az_deg"] + 45) < 4
    assert dets[0]["decided_t"] - dets[0]["t"] < nc.CALL_WINDOW_S + 0.1    # the call localiser hears the whole call first
    assert dets[0]["el_deg"] == 35.0 and dets[0]["bins"] > 50
    assert dets[0]["take"] != dets[1]["take"]
    assert all(abs(h["head_yaw"]) <= 1.4 + 1e-6 for _, h, _ in rows)
    first = [(t, h) for t, h, _ in rows if 1.5 <= t < 15.5]
    assert first and max(h["head_yaw"] for _, h in first) > 0.5          # turned left toward +60
    held = [h["head_yaw"] for t, h, _ in rows if 5.0 <= t < 11.0]
    assert held and min(held) > 0.7                                         # and stayed there through the attention
    second = [(t, h) for t, h, _ in rows if t >= 15.5]
    assert second and min(h["head_yaw"] for _, h in second) < -0.4         # then right toward -45
    assert json.load(open(cmd))["mode"] == "walk"
    kinds = [json.loads(l)["kind"] for l in open(str(tmp_path / "nc.jsonl"))]
    assert kinds.count("call") == 2
    assert n.writer.writes > 100


def test_chain_no_head_mode_writes_nothing(tmp_path):
    cmd = str(tmp_path / "cmd.json")
    n = nc.NameCall(args(cmd=cmd, no_head=True), nc.Log(None, echo=False), now=lambda: 0.0)
    dets = n.run_blocks(blocks(scene([(1.0, -90)], 4.0)))
    assert len(dets) == 1 and abs(dets[0]["az_deg"] + 90) < 4
    assert not os.path.exists(cmd)


def test_boot_audio_only_answers_without_brain_or_motor_writes(tmp_path):
    a = nc.parse_args(["--audio-only", "--any-voice", "--no-sound", "--cmd", str(tmp_path / "cmd")])
    assert a.no_head and a.no_face and not a.no_gate
    n = nc.NameCall(a, nc.Log(None, echo=False))
    assert n.head is None and n.writer is None and n.gate_ok() == (True, None)
    played = []
    class Bank:
        def play(self, event):
            played.append(event)
            return "quack.wav"
    n.bank = Bank()
    n.respond(dict(az_rad=None, az_deg=None, keyword="mochi"), 10.0)
    n.motion_tick(10.4)
    assert len(played) == 1
    assert not (tmp_path / "cmd").exists()


def test_audio_only_rejects_motion_options():
    import pytest
    for flag in ("--turn", "--idle"):
        with pytest.raises(SystemExit):
            nc.parse_args(["--audio-only", flag])


def test_short_localiser_and_energy_detector_decide_at_the_onset(tmp_path):
    """--localiser short --detector energy: the 64 ms GCC at the onset (the sim evidence of NAMECALL.md 1-5)."""
    cmd = str(tmp_path / "cmd.json")
    n = nc.NameCall(args(cmd=cmd, no_head=True, localiser="short", detector="energy"), nc.Log(None, echo=False), now=lambda: 0.0)
    assert isinstance(n.loc, nc.Localiser) and isinstance(n.det, nc.OnsetDetector)
    dets = n.run_blocks(blocks(scene([(1.0, 40)], 4.0, el=0.0)))
    assert len(dets) == 1 and abs(dets[0]["az_deg"] - 40) < 4
    assert dets[0]["decided_t"] - dets[0]["t"] < 0.1


def test_wav_replay_through_main(tmp_path):
    import wave
    x = scene([(1.0, 30)], 3.0)
    p = str(tmp_path / "scene.wav")
    with wave.open(p, "w") as w:
        w.setnchannels(4), w.setsampwidth(4), w.setframerate(FS)
        w.writeframes((np.clip(x, -1, 1) * (2 ** 23 - 1)).astype("<i4").__lshift__(8).astype("<i4").tobytes())
    log = str(tmp_path / "log.jsonl")
    assert nc.main(["--wav", p, "--no-head", "--log", log, "--quiet"]) == 0
    rows = [json.loads(l) for l in open(log)]
    calls = [r for r in rows if r["kind"] == "call"]
    assert len(calls) == 1 and abs(calls[0]["az_deg"] - 30) < 4


def test_turn_plan_only_for_callers_beyond_the_head():
    assert nc.NameCall.plan_turn(0.2) is None                         # the head shows it
    p = nc.NameCall.plan_turn(2.09)                                   # 120 deg behind-left (robot 2026-10-30)
    assert p["sign"] == 1.0 and 9.5 < p["dur_s"] < 11.5
    assert nc.NameCall.plan_turn(-3.0)["sign"] == -1.0 and nc.NameCall.plan_turn(-3.0)["dur_s"] <= nc.TURN_S[1]
    assert nc.NameCall.plan_turn(0.4)["dur_s"] == nc.TURN_S[0]


def test_every_response_quacks_and_a_caller_behind_gets_a_body_turn(tmp_path):
    """The take library drops the call on habituated or glancing takes (vocal_events); namecall adds its own, and a
    caller heard behind gets the front-half search first (no camera here, so it is spent after FACE_WAIT_S), then the
    body turns toward the back on that side, the head tracking the caller in the turning frame (Shawn 2026-10-30:
    turn head and body together, not head, centre, then body)."""
    cmd = str(tmp_path / "cmd.json")
    a = args(cmd=cmd, no_sound=False, mute=True, seed=5, pitch=nc.LOOK_PITCH)
    a.no_turn = False
    n = nc.NameCall(a, nc.Log(None, echo=False))
    quacks, turns, writes = [], [], []
    n.log.write = lambda kind, **rec: (quacks.append(rec) if kind == "quack" else turns.append(dict(rec, kind=kind)) if kind in ("turn", "turn_done") else None)
    real_write = n.writer.write
    def spy(head=None, vtheta=0.0, for_s=None):
        writes.append((vtheta, None if head is None else head["head_yaw"], None if head is None else head["head_pitch"]))
        return real_write(head, vtheta, for_s)
    n.writer.write = spy
    t = 0.0
    for i in range(12):   # twelve calls from behind-left, 30 s apart (take, 10.5 s turn, 10 s attention, ease home)
        det = dict(t=t, az_rad=2.09, az_deg=120.0, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5)
        writes.clear()
        n.respond(det, t)
        t_end = t + 30.0
        while t < t_end:
            n.motion_tick(t)
            t += 0.02
        turning = [w for w in writes if w[0]]
        assert turning and all(w[0] == 0.3 for w in turning)                       # body turns left at vtheta 0.3
        yaws = [w[1] for w in turning]
        assert yaws[0] > 1.0 and yaws[-1] < 0.5 and all(b <= a_ + 1e-9 for a_, b in zip(yaws, yaws[1:]))   # head unwinds
        assert all(w[2] < -0.3 for w in turning)                                    # looking up throughout
        k = max(i for i, w in enumerate(writes) if w[0])
        held = writes[k + 1:k + 1 + 450]                                            # the next 9 s: attention
        assert held and all(w[0] == 0 for w in held)
        assert all(abs(w[1] - yaws[-1]) < 0.25 and w[2] < -0.3 for w in held)     # gaze stays on the caller, up
        assert writes[-1][0] == 0 and abs(writes[-1][1]) < 1e-6                     # 30 s on: at rest, head home
    assert len(quacks) == 12, len(quacks)                                            # one quack per call, never dropped
    assert sum(1 for r in turns if r["kind"] == "turn") == 12 and sum(1 for r in turns if r["kind"] == "turn_done") == 12
    last = json.load(open(cmd))
    assert nc.zero_walk(last) and "for_s" not in last
    a2 = args(cmd=cmd, seed=5)
    a2.no_turn = True
    n2 = nc.NameCall(a2, nc.Log(None, echo=False))
    n2.respond(dict(t=0.0, az_rad=0.5, az_deg=29.0, bins=100, e_db=-30.0, floor_db=-48.0), 0.0)
    assert n2.turn is None


def test_a_name_without_a_bearing_quacks_and_keeps_the_head_where_it_looks(tmp_path):
    """No bearing (the localiser found no voice bins): one quack, no take, no turn; during attention it extends the
    attention instead of moving the head."""
    a = args(cmd=str(tmp_path / "c.json"), no_sound=False, mute=True, seed=5)
    a.no_turn = False
    n = nc.NameCall(a, nc.Log(None, echo=False))
    r = n.respond(dict(t=0.0, az_rad=None, az_deg=None, no_direction=True), 0.0)
    assert not n.head.busy and n.turn is None and n.attend_until is None
    assert len(n.quack_due) == 1 and r["quack_own_at"] == 0.3
    n.respond(dict(t=1.0, az_rad=0.4, az_deg=23.0, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5), 1.0)
    t = 1.0
    while n.head.busy:
        n.motion_tick(t)
        t += 0.02
    until, yaw = n.attend_until, n.head.last["yaw"]
    n.respond(dict(t=t, az_rad=None, az_deg=None, no_direction=True), t + 2.0)
    assert n.attend_until > until and not n.head.busy and n.head.last["yaw"] == yaw


def test_quack_skipped_only_when_the_caller_really_repeats(tmp_path):
    """Novelty x0.75 per call, 40 s recovery: calls 30 s apart are always answered; eight calls 2 s apart lose
    the quack from about the fifth on (Shawn 2026-10-30: skip only when he has repeated it over and over)."""
    def run(gap_s, n_calls, seed=7):
        a = args(cmd=str(tmp_path / "c.json"), no_sound=False, mute=True, seed=seed)
        a.no_turn = True
        n = nc.NameCall(a, nc.Log(None, echo=False))
        quacks = []
        n.log.write = lambda kind, **rec: quacks.append(rec) if kind == "quack" else None
        t, recs = 0.0, []
        for i in range(n_calls):
            recs.append(n.respond(dict(t=t, az_rad=0.4, az_deg=23.0, bins=100, e_db=-30.0, floor_db=-48.0), t))
            t_end = t + gap_s
            while t < t_end:
                n.motion_tick(t)
                t += 0.02
        return quacks, recs
    q, r = run(30.0, 8)
    assert len(q) == 8, [x["params"]["novelty"] for x in r]
    q, r = run(2.0, 8)
    skipped = [x for x in r if "quack_skipped" in x]
    assert 4 <= len(q) < 8 and skipped and all(x["quack_skipped"]["novelty"] < nc.QUACK_NOVELTY_MIN for x in skipped)


# --- attention: hold, face lock, scan, gyro turn, margin gate (2026-10-30 home test)

class FakeFinder:
    """facefind.FaceFinder double: a face fixed in the world at (yaw, pitch up) from t_face on, reported as the offset
    from the current gaze the camera would see (4 Hz frames); None = no face ever."""

    def __init__(self, gaze, world=None, t_face=0.0):
        self.gaze, self.world, self.t_face = gaze, world, t_face
        self.rate_hz, self.det_size = 4.0, 640

    def latest(self, now=None, stale_s=1.0):
        t_frame = math.floor(now / 0.25) * 0.25
        if self.world is None or t_frame < self.t_face:
            return None
        gy, gp = self.gaze(now)
        return dict(t=t_frame, yaw_err=gy - self.world[0], pitch_err=self.world[1] - gp, size=0.1, score=0.9)

    def stats(self):
        return dict(frames=0)


def attention_run(tmp_path, az=0.6, finder=None, until=16.0, seed=3, **kw):
    a = args(cmd=str(tmp_path / "c.json"), seed=seed, pitch=nc.LOOK_PITCH, **kw)
    a.no_turn = True
    n = nc.NameCall(a, nc.Log(None, echo=False))
    if finder is not None:
        n.finder = finder(n.head.gaze) if callable(finder) else finder
    recs, writes, clock = [], [], [0.0]
    n.log.write = lambda kind, **rec: recs.append((kind, rec))
    real = n.writer.write
    def spy(head=None, vtheta=0.0, for_s=None):
        writes.append((clock[0], None if head is None else head["head_yaw"], None if head is None else head["head_pitch"]))
        return real(head, vtheta, for_s)
    n.writer.write = spy
    n.respond(dict(t=0.0, az_rad=az, az_deg=round(math.degrees(az)), bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5), 0.0)
    t = 0.0
    while t < until:
        clock[0] = t
        n.motion_tick(t)
        t += 0.02
    return n, recs, writes


def test_attention_holds_the_gaze_on_the_caller_then_drifts_home(tmp_path):
    """After the take the head stays on the caller, looking up, for ATTEND_S (Shawn 2026-10-30: look at me and wait,
    do not turn back and stand), then drifts home; with no camera nothing scans."""
    n, recs, writes = attention_run(tmp_path)
    at = lambda s: next(w for w in writes if abs(w[0] - s) < 0.011)
    for s in (4.0, 6.0, 9.5):
        w = at(s)
        assert abs(w[1] - 0.6) < 0.15 and w[2] < -0.5, (s, w)            # on the caller (yaw 0.6), camera up
    assert n.attend_until is None and [k for k, _ in recs if k == "attend_done"] == ["attend_done"]
    assert not [k for k, _ in recs if k == "scan"]
    assert abs(writes[-1][1]) < 1e-6 and abs(writes[-1][2] - n.head.default["head_pitch"]) < 1e-6   # home at 16 s


def test_a_face_in_view_is_centred_and_followed(tmp_path, monkeypatch):
    """A face 0.2 rad left of the heard bearing and lower than the look-up pitch: the gaze converges on it within a
    couple of seconds (FACE_GAIN per 4 Hz frame), the sighting is logged once and extends the attention."""
    monkeypatch.setattr(nc, "EYE_CONTACT_S", (30.0, 30.0))   # tracking quality, not the contact length
    n, recs, writes = attention_run(tmp_path, finder=lambda gaze: FakeFinder(gaze, world=(0.8, 0.5), t_face=2.5), until=9.0)
    yaw, pitch = n.head.gaze(9.0)
    assert abs(yaw - 0.8) < 0.05 and abs(pitch - 0.5) < 0.05, (yaw, pitch)
    faces = [r for k, r in recs if k == "face"]
    assert len(faces) == 1 and faces[0]["yaw_err_deg"] < -5 and faces[0]["pitch_err_deg"] < -20
    assert n.attend_until is not None and n.attend_until <= 2.5 + 2.0 + 30.0                     # contact capped from the lock
    assert not [k for k, _ in recs if k == "scan"]


def test_eye_contact_ends_while_the_face_is_still_in_view(tmp_path):
    """A face that stays in view gets EYE_CONTACT_S of eye contact per call, then the head drifts home (Shawn
    2026-10-30: it kept staring at him; a pet looks for 5-10 s, then looks away). A new call looks again."""
    n, recs, writes = attention_run(tmp_path, finder=lambda gaze: FakeFinder(gaze, world=(0.8, 0.5), t_face=1.0), until=30.0)
    lock = next(r for k, r in recs if k == "face")
    done = [k for k, _ in recs if k == "attend_done"]
    assert done == ["attend_done"] and n.attend_until is None
    home = next(w[0] for w in writes if w[0] > 2.0 and abs(w[1]) < 1e-6)
    assert nc.EYE_CONTACT_S[0] <= home - 1.0 <= nc.EYE_CONTACT_S[1] + 3.0, home        # drifted home after the contact
    assert abs(writes[-1][1]) < 1e-6                                                       # still home at 30 s, face in view
    n.respond(dict(t=30.0, az_rad=0.6, az_deg=34, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5), 30.0)
    assert n.contact_until is None


def test_no_face_in_view_sweeps_once_around_the_bearing(tmp_path):
    """With a camera but no face the head waits FACE_WAIT_S, sweeps SCAN_OFFSETS around the heard bearing at the pitch
    cap (within YAW_CAP), returns to the bearing and waits; the detector is deafened only as each step starts."""
    n, recs, writes = attention_run(tmp_path, finder=lambda gaze: FakeFinder(gaze, world=None), until=16.0)
    scans = [r for k, r in recs if k == "scan"]
    assert len(scans) == 1 and abs(scans[0]["around_deg"] - math.degrees(0.6)) < 10 and scans[0]["steps"] == len(nc.SCAN_OFFSETS)
    yaws = [w[1] for w in writes if 3.5 < w[0] < 9.5]
    assert max(yaws) > 1.1 and min(yaws) < -0.4                              # swept both ways
    assert all(w[2] < -0.5 for w in writes if 3.5 < w[0] < 9.5)               # pitch stays at the cap
    assert abs(writes[-1][1]) < 1e-6                                          # 16 s: attention over, home


def test_body_turn_stops_on_the_gyro_not_the_clock(tmp_path):
    """The brain's tick log says how far the body really turned: at 0.4 rad/s (the home floor) a caller at 120 deg is
    within TURN_KEEP after 4.5 s, not the 10.5 s the planning rate would wait (2026-10-30: a timed turn went 273 deg)."""
    cmd, log_path = str(tmp_path / "c.json"), str(tmp_path / "brain.jsonl")
    a = args(cmd=cmd, seed=5, pitch=nc.LOOK_PITCH)
    a.no_turn = False
    n = nc.NameCall(a, nc.Log(None, echo=False))
    n.gyro = nc.GyroTurn(log_path)
    recs = []
    n.log.write = lambda kind, **rec: recs.append((kind, rec))
    f = open(log_path, "a")
    def row(t, gz):
        f.write(json.dumps(dict(t=t, mode="walk", gyro_body=[0.0, 0.0, gz], cmd=nc.WALK_ZERO)) + "\n")
        f.flush()
    row(0.0, 0.0)
    n.respond(dict(t=0.0, az_rad=2.09, az_deg=120.0, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5), 0.0)
    t = 0.0
    while t < 20.0:
        cur = nc.read_cmd_file(cmd) or {}
        row(t, 0.4 if cur.get("vtheta") else 0.0)       # the body turns left at 0.4 rad/s while the command says so
        n.motion_tick(t)
        t += 0.02
    turn = next(r for k, r in recs if k == "turn")
    done = next(r for k, r in recs if k == "turn_done")
    assert turn["dur_s"] > 10 and done["by"] == "gyro" and 4.0 < done["s"] < 5.5, (turn, done)
    assert abs(done["turned_deg"] - math.degrees(2.09 - nc.TURN_KEEP)) < 6
    assert n.attend_until is not None or any(k == "attend_done" for k, _ in recs)   # attention followed the turn


def test_no_body_turn_at_the_take_front_first(tmp_path):
    """Front first (Shawn 2026-10-30 17:30; replaces the margin gate): a call heard at -103 deg aims the head at the
    front-half mirror on the right (-77 deg), never turns the body at the take, and plans a back turn to the right
    for later whatever the margin says; the margin and the behind flag are only logged."""
    a = args(cmd=str(tmp_path / "c.json"), seed=5, pitch=nc.LOOK_PITCH)
    a.no_turn = False
    n = nc.NameCall(a, nc.Log(None, echo=False))
    for margin in (0.01, 0.6):
        r = n.respond(dict(t=0.0, az_rad=-1.8, az_deg=-103.0, bins=100, e_db=-30.0, floor_db=-48.0, margin=margin), 0.0)
        assert n.turn is None and "turn_skipped" not in r and r["margin"] == margin and r["behind_heard"]
        assert r["side"] == -1 and abs(r["az_front_rad"] + (math.pi - 1.8)) < 1e-3
        assert abs(r["target_yaw"] + min(nc.YAW_CAP, math.pi - 1.8)) < 1e-3         # front half, capped at YAW_CAP
        assert n.back_turn["sign"] == -1.0 and abs(n.back_turn["az_rad"] + 1.8) < 1e-3


def test_a_back_turn_that_finds_nobody_turns_on_until_the_camera_sees_someone(tmp_path):
    """2026-10-30 21:03:09: every side cue read right, Shawn stood on the left; the duck turned right, scanned, found
    nobody and gave up. With a camera the back turn's failed search is followed by one more turn the same way (the
    time cap), and any turn stops as soon as a face or a person comes into view; without a camera nothing changes
    (test_every_response_quacks_... keeps its one turn per call)."""
    a = args(cmd=str(tmp_path / "c.json"), seed=5, pitch=nc.LOOK_PITCH)
    a.no_turn = False
    n = nc.NameCall(a, nc.Log(None, echo=False))
    n.finder = FakeFinder(n.head.gaze, world=(0.0, 0.5), t_face=34.0)     # nobody in view until 34 s
    recs = []
    n.log.write = lambda kind, **rec: recs.append((kind, dict(rec)))
    n.respond(dict(t=0.0, az_rad=-0.57, az_deg=-32.6, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.05), 0.0)
    t = 0.0
    while t < 60.0:
        n.motion_tick(t)
        t += 0.02
    turns = [r for k, r in recs if k == "turn"]
    dones = [r for k, r in recs if k == "turn_done"]
    assert len(turns) == 2 and len(dones) == 2, (turns, dones)
    assert turns[0]["vtheta"] == -0.3 and turns[1]["vtheta"] == -0.3            # the same way round, never back
    assert abs(turns[1]["az_deg"] + 180.0) < 0.1 and dones[1]["more"] and not dones[0]["more"]
    assert dones[0]["by"] == "time" and dones[1]["by"] == "seen" and dones[1]["s"] < turns[1]["dur_s"] - 1.0
    assert [k for k, _ in recs if k == "face"]                                   # and the face is then tracked
    # the same call with the face in view from the start: no body turn at all
    n2 = nc.NameCall(a, nc.Log(None, echo=False))
    n2.finder = FakeFinder(n2.head.gaze, world=(-0.5, 0.5), t_face=0.0)
    recs2 = []
    n2.log.write = lambda kind, **rec: recs2.append(kind)
    n2.respond(dict(t=0.0, az_rad=-0.57, az_deg=-32.6, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.05), 0.0)
    t = 0.0
    while t < 30.0:
        n2.motion_tick(t)
        t += 0.02
    assert "turn" not in recs2 and "face" in recs2


def test_the_name_is_the_default_trigger_on_the_robot():
    assert nc.parse_args([]).name == "mochi"
    assert nc.parse_args(["--any-voice"]).name is None
    assert nc.parse_args(["--wav", "x.wav"]).name is None                   # replays and the replay tool stay any-voice
    assert nc.parse_args(["--wav", "x.wav", "--name", "mochi"]).name == "mochi"


def test_life_log_stop_does_not_crash_namecall(tmp_path):
    """2026-10-30 18:35: the life log stopped on a nearly full card and its on_stop note crashed namecall
    (Log.write got 'why' twice); the stop must only log a warning."""
    src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "namecall.py")).read()
    line = [l for l in src.splitlines() if "life log stopped" in l][0]
    assert "**st)" not in line
    log = nc.Log(None, echo=False)
    st = dict(why="disk nearly full", used_mb=1.0, free_gb=1.7)
    log.write("warn", why=f"life log stopped: {st['why']}", **{k: v for k, v in st.items() if k != "why"})


class LaggedWorld:
    """A face fixed in the world, seen through the real delays of the 2026-10-30 18:53 live test: the head reaches the
    commanded gaze HEAD_LAG_S later, a frame is captured every FRAME_S and its result arrives DET_S after capture,
    offset measured from where the head really was at capture. Also stands in for HeadHistory (at(t): the real gaze)."""
    HEAD_LAG_S, FRAME_S, DET_S = 0.25, 0.22, 0.45

    def __init__(self, gaze, world):
        self.gaze, self.world = gaze, world
        self.hist = []                   # (t, commanded yaw, pitch)
        self.rate_hz, self.det_size = 4.0, 640

    def record(self, now):
        self.hist.append((now,) + tuple(self.gaze(now)))

    def at(self, t):
        t -= self.HEAD_LAG_S
        past = [h for h in self.hist if h[0] <= t]
        return (past[-1][1], past[-1][2]) if past else (self.hist[0][1], self.hist[0][2]) if self.hist else None

    def latest(self, now=None, stale_s=1.0):
        t_frame = math.floor((now - self.DET_S) / self.FRAME_S) * self.FRAME_S
        real = self.at(t_frame) if t_frame > 0 else None
        if real is None:
            return None
        return dict(t=t_frame, yaw_err=real[0] - self.world[0], pitch_err=self.world[1] - real[1], size=0.1, score=0.9)

    def update(self):
        pass

    def stats(self):
        return dict(frames=0)


def test_face_tracking_does_not_swing_with_the_real_delays(tmp_path, monkeypatch):
    """2026-10-30 18:53: the head swung +-0.35 rad with a 2.2 s period for 40 s around Shawn's face (offset added to
    the commanded gaze, behind about 0.5 s of delay). With the gaze measured at the frame's capture time it settles
    on the face and stays there."""
    monkeypatch.setattr(nc, "EYE_CONTACT_S", (30.0, 30.0))   # tracking quality, not the contact length
    a = args(cmd=str(tmp_path / "c.json"), seed=3, pitch=nc.LOOK_PITCH)
    a.no_turn = True
    n = nc.NameCall(a, nc.Log(None, echo=False))
    w = LaggedWorld(n.head.gaze, world=(0.2, 0.9))
    n.finder, n.head_hist = w, w
    n.log.write = lambda kind, **rec: None
    n.respond(dict(t=0.0, az_rad=0.6, az_deg=34, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5), 0.0)
    t, yaws = 0.0, []
    while t < 14.0:
        w.record(t)
        n.motion_tick(t)
        if t > 9.0:
            yaws.append(w.at(t)[0])
        t += 0.02
    yaws = np.array(yaws)
    assert abs(yaws.mean() - 0.2) < 0.04 and yaws.max() - yaws.min() < 0.06, (yaws.mean(), yaws.min(), yaws.max())


def test_the_first_look_goes_to_the_heard_side_by_the_learned_bearing(tmp_path):
    """2026-10-30 19:48, 15 camera-confirmed calls: the heard side was right every time, the heard magnitude never
    (readings of 100-176 deg from callers 13-51 deg in front). With bearing_prior.json the take aims side * look_deg
    and the raw bearing stays in the record; without the file the folded bearing is used as before."""
    prior = tmp_path / "bearing_prior.json"
    prior.write_text(json.dumps(dict(look_deg=35.0, n=15, side_correct=15)))
    for az, want in ((2.4, 0.611), (-0.5, -0.611), (1.0, 0.611)):
        a = args(cmd=str(tmp_path / "c.json"), seed=3, pitch=nc.LOOK_PITCH, bearing_prior=str(prior))
        a.no_turn = True
        n = nc.NameCall(a, nc.Log(None, echo=False))
        rec = n.respond(dict(t=0.0, az_rad=az, az_deg=round(math.degrees(az)), bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5), 0.0)
        assert abs(rec["target_yaw"] - want) < 0.02 and abs(rec["az_look_deg"] - math.degrees(want)) < 0.1, (az, rec["target_yaw"])
        assert abs(rec["az_rest_rad"] - az) < 1e-6                       # the heard bearing is kept for fit_bearing.py
    a = args(cmd=str(tmp_path / "c.json"), seed=3, pitch=nc.LOOK_PITCH)
    a.no_turn = True
    rec = nc.NameCall(a, nc.Log(None, echo=False)).respond(dict(t=0.0, az_rad=1.0, az_deg=57, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5), 0.0)
    assert "az_look_deg" not in rec and abs(rec["target_yaw"] - 1.0) < 0.05


def test_the_ear_pair_delay_decides_the_side_over_the_srp(tmp_path):
    """2026-10-31 20:20:28: Shawn on the left (camera 127 deg), the SRP read -26.8 deg (right), the ear pair's own lag
    -11.25 samples (left ear first). Since 2026-10-30 21:00 the lag sign gave the side on 12 of 12 confirmed calls,
    the SRP on 5 of 12: the lag decides, then the level difference, then the SRP."""
    prior = tmp_path / "bearing_prior.json"
    prior.write_text(json.dumps(dict(look_deg=61.5, n=12, side_correct=5)))
    a = args(cmd=str(tmp_path / "c.json"), seed=3, pitch=nc.LOOK_PITCH, bearing_prior=str(prior))
    a.no_turn = True
    for lag, ild, srp_az, want_side in ((-11.25, 4.07, -0.4685, 1), (10.5, -0.29, 0.9, -1), (0.5, 4.07, -0.4685, 1),
                                        (0.5, 0.9, -0.4685, -1)):
        n = nc.NameCall(a, nc.Log(None, echo=False))
        det = dict(t=0.0, az_rad=srp_az, az_deg=round(math.degrees(srp_az), 1), bins=100, e_db=-30.0, floor_db=-48.0,
                   margin=0.5, pairs={"left-right": {"lag": lag, "peak": 0.6}},
                   ild_db={"2500": {"LR": ild, "EB": 0.0, "snr": 9.0}})
        rec = n.respond(det, 0.0)
        assert rec["side"] == want_side, (lag, ild, rec["side"], rec["side_lag"], rec["side_ild"])
        assert abs(rec["az_look_deg"] - want_side * 61.5) < 0.1


def test_a_weak_ear_pair_lag_does_not_decide_the_side(tmp_path):
    # 2026-11-02 14:06:32: Shawn on the left, lag +5.5 at peak 0.229 turned the duck right; SRP and raw level read left
    a = args(cmd=str(tmp_path / "c.json"), seed=3, pitch=nc.LOOK_PITCH)
    a.no_turn = True
    n = nc.NameCall(a, nc.Log(None, echo=False))
    det = dict(t=0.0, az_rad=1.745, az_deg=100.0, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5,
               pairs={"left-right": {"lag": 5.5, "peak": 0.229}}, ild_db={"2500": {"LR": 6.49, "EB": 2.34, "snr": -1.1}})
    rec = n.respond(det, 0.0)
    assert rec["side_lag"] == 0 and rec["side"] == 1


def test_a_new_call_during_the_body_turn_stops_it_and_re_aims(tmp_path):
    """Shawn 2026-10-31 20:2x: calling again while the duck turned to search was ignored. A call answered during the
    body turn ends the turn (turn_done by "call") and the head takes the new call from where the body now points."""
    a = args(cmd=str(tmp_path / "c.json"), seed=5, pitch=nc.LOOK_PITCH)
    a.no_turn = False
    n = nc.NameCall(a, nc.Log(None, echo=False))
    n.finder = FakeFinder(n.head.gaze, world=None)
    recs = []
    n.log.write = lambda kind, **rec: recs.append((kind, dict(rec)))
    n.respond(dict(t=0.0, az_rad=1.0, az_deg=57.3, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5), 0.0)
    t = 0.0
    while n.turn_until is None and t < 30.0:
        n.motion_tick(t)
        t += 0.02
    assert n.turn_until is not None, "no body turn started"
    for _ in range(100):
        n.motion_tick(t)
        t += 0.02
    rec = n.respond(dict(t=t, az_rad=-0.8, az_deg=-45.8, bins=100, e_db=-30.0, floor_db=-48.0, margin=0.5), t)
    assert n.turn_until is None
    dones = [r for k, r in recs if k == "turn_done"]
    assert dones and dones[-1]["by"] == "call"
    # the heard bearing is in the head frame; the head was turned on the first caller, so the body bearing adds it
    assert abs(rec["az_rest_rad"] - (-0.8 + rec["head_yaw_now"])) < 1e-3 and abs(rec["head_yaw_now"]) > 0.3
    assert abs(rec["target_yaw"] - rec["az_rest_rad"]) < 0.05


def test_a_caller_surely_behind_turns_the_body_at_once(tmp_path):
    """2026-10-31: the pair-lag fit tells front from back (11 of 12 confirmed calls). A call fitted behind with a clear
    front/back margin turns the body right after the head take, toward the caller, without the front search first;
    an unsure one (margin 0, a caller near 90 deg) keeps front-first."""
    a = args(cmd=str(tmp_path / "c.json"), seed=5, pitch=nc.LOOK_PITCH)
    a.no_turn = False
    for fb, az, want_turn in ((12.08, -2.234, True), (0.0, 2.234, False)):
        n = nc.NameCall(a, nc.Log(None, echo=False))
        n.finder = FakeFinder(n.head.gaze, world=None)
        recs = []
        n.log.write = lambda kind, **rec: recs.append((kind, dict(rec)))
        rec = n.respond(dict(t=0.0, az_rad=az, az_deg=round(math.degrees(az), 1), bins=100, e_db=-30.0, floor_db=-48.0,
                             margin=0.5, fb_margin=fb, pairs={"left-right": {"lag": 10.5 if az < 0 else -10.5, "peak": 0.4}}), 0.0)
        assert rec["behind_sure"] is want_turn
        t, first_turn = 0.0, None
        while t < 4.0:
            n.motion_tick(t)
            if first_turn is None and any(k == "turn" for k, _ in recs):
                first_turn = t
            t += 0.02
        if want_turn:
            assert first_turn is not None and first_turn < 2.5, first_turn
            turn = [r for k, r in recs if k == "turn"][0]
            assert turn["vtheta"] < 0 and abs(turn["az_deg"] + 128.0) < 1.0
            assert rec["target_yaw"] < -1.0                  # the head swings right as far as it goes
        else:
            assert first_turn is None                        # front first: the head searches before any body turn


class ScriptedCapture:
    """Live capture double: hands run_live the scene's blocks in order, runs a hook on each block's time (to change
    the brain's tick log mid-run), then ends the capture."""

    def __init__(self, x, clock, hook):
        self.items = list(blocks(x))
        self.clock, self.hook = clock, hook
        self.proc, self.err, self.n, self.gaps = None, None, 0, 0

    def stop(self):
        pass

    class _Q:
        def __init__(self, cap):
            self.cap = cap

        def get(self, timeout=None):
            cap = self.cap
            if not cap.items:
                return None
            t, b = cap.items.pop(0)
            cap.clock[0] = t
            cap.n += 1
            cap.hook(t)
            return t, b

    @property
    def q(self):
        return self._Q(self)


def test_follow_brain_answers_while_driven_with_a_quack_then_with_the_head_and_never_exits(tmp_path):
    """2026-11-12: one listener for the whole boot. While the app drives the duck (walk with a speed) a call is
    answered with a quack and the control file is not touched; once the brain rests the next call turns the head;
    the brain going away and coming back never ends the program."""
    log, cmd = str(tmp_path / "duck_wired_log_f.jsonl"), str(tmp_path / "cmd.json")
    a = args(cmd=cmd, no_gate=False, brain_logs=str(tmp_path / "duck_wired_log_*.jsonl"), follow_brain=True,
             no_sound=False, mute=True, no_turn=True)
    clock = [0.0]
    n = nc.NameCall(a, nc.Log(str(tmp_path / "nc.jsonl"), echo=False), now=lambda: clock[0])
    n.head.default = dict(nc.DEFAULT_HEAD)
    played = []

    class Bank:
        files = ["q.wav"]

        def play(self, event):
            played.append(event)
            return "q.wav"

        def playing(self):
            return False
    n.bank = Bank()

    n.gate.now = lambda: 1e9 + clock[0]                                     # the brain clock runs on the scene clock

    def tick(row):
        with open(log, "a") as f:
            f.write(json.dumps(dict(t=1e9 + clock[0], mode=row["mode"], cmd=row, torque=True, q=[0] * 14)) + "\n")

    def hook(t):
        if t < 6.0:
            row = {"mode": "walk", "vx": 0.25, "vy": 0, "vtheta": 0}          # the app drives
            json.dump(row, open(cmd, "w"))
            tick(row)
        elif t < 8.0:
            pass                                                              # brain log goes stale: no exit
        else:
            if t < 8.05:
                json.dump({"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}, open(cmd, "w"))
            tick({"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0})
    hook(0.0)
    cap = ScriptedCapture(scene([(1.5, 60), (15.5, -45)], 19.0), clock, hook)
    try:
        n.run_live(cap)
    except SystemExit as e:
        assert "capture ended" in str(e)                                     # only the end of audio ends it
    calls = [json.loads(l) for l in open(str(tmp_path / "nc.jsonl")) if json.loads(l)["kind"] == "call"]
    assert len(calls) == 2
    assert calls[0]["answer"] == "quack" and "walking" in calls[0]["head_why"]
    assert "take" in calls[1] and calls[1]["take"]
    assert len(played) >= 2
    assert json.load(open(cmd)).get("head") is not None                      # the head answered the second call


def test_follow_brain_treats_stand_mode_as_quack_only(tmp_path):
    log = str(tmp_path / "duck_wired_log_s.jsonl")
    brain_log(log, "stand", {"mode": "stand"})
    a = args(cmd=str(tmp_path / "cmd.json"), no_gate=False, brain_logs=str(tmp_path / "duck_wired_log_*.jsonl"),
             follow_brain=True)
    n = nc.NameCall(a, nc.Log(None, echo=False))
    ok0, st0 = n.gate_ok()
    assert ok0, st0                             # the plain gate still accepts stand for hand-run tests
    ok, st = n.head_ready()
    assert not ok and "stand" in st["why"]


def _r18(tmp_path, monkeypatch, row_cmd, file_cmd, procs=(), mode="walk", **extra):
    """A follow-brain NameCall over a fake brain: one tick row, one control file, a fake process list."""
    log, cmd = str(tmp_path / "duck_wired_log_r.jsonl"), str(tmp_path / "cmd.json")
    brain_log(log, mode, row_cmd, **extra)
    if file_cmd is not None:
        with open(cmd, "w") as f:
            f.write(file_cmd if isinstance(file_cmd, str) else json.dumps(file_cmd))
    monkeypatch.setattr(nc, "procs_named", lambda names=None: list(procs))
    a = args(cmd=cmd, no_gate=False, brain_logs=str(tmp_path / "duck_wired_log_*.jsonl"), follow_brain=True)
    return nc.NameCall(a, nc.Log(None, echo=False)), log, cmd


ZERO = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}


def test_r18_idle_standing_call_turns_the_head(tmp_path, monkeypatch):
    """R18 (Shawn 2026-11-28: 最初站着的时候 叫他一声 它能看着主人): resting on the walking policy, nothing else running."""
    n, _, _ = _r18(tmp_path, monkeypatch, ZERO, ZERO)
    ok, st = n.head_ready()
    assert ok, st


def test_r18_walking_call_is_quack_only(tmp_path, monkeypatch):
    walk = dict(ZERO, vx=0.25, for_s=0.6)
    n, _, _ = _r18(tmp_path, monkeypatch, walk, walk)
    ok, st = n.head_ready()
    assert not ok and "walking" in st["why"]


def test_r18_approach_running_at_zero_speed_with_its_own_head_is_quack_only(tmp_path, monkeypatch):
    """approach.py (also voice_actor's fetch) stands still between passes with the head on the ball: zero speed, its own
    head key. Neither the process nor the foreign head may let the name take the head."""
    look = dict(ZERO, head={"head_pitch": 0.9, "head_yaw": 0.1})
    n, _, _ = _r18(tmp_path, monkeypatch, look, look, procs=["approach.py"])
    ok, st = n.head_ready()
    assert not ok and "approach.py" in st["why"]
    n2, _, _ = _r18(tmp_path, monkeypatch, look, look, procs=[])        # the head key alone is enough
    ok, st = n2.head_ready()
    assert not ok and "head" in st["why"]


def test_r18_pick_in_progress_is_quack_only(tmp_path, monkeypatch):
    n, _, _ = _r18(tmp_path, monkeypatch, {"mode": "seepick"}, {"mode": "seepick"}, mode="seepick", sp_phase=0.4)
    ok, st = n.head_ready()
    assert not ok and "seepick" in st["why"]
    n2, _, _ = _r18(tmp_path, monkeypatch, ZERO, ZERO, procs=["pick_loop.py", "seepick.py"])   # between picks
    ok, st = n2.head_ready()
    assert not ok and "pick_loop.py" in st["why"]


def test_r18_unsure_or_just_stopped_is_quack_only_then_idle_after_quiet(tmp_path, monkeypatch):
    n, log, cmd = _r18(tmp_path, monkeypatch, ZERO, "{not json")
    ok, st = n.head_ready()
    assert not ok and "unsure" in st["why"]
    clock = [1e9]
    n.gate.now = lambda: clock[0]
    with open(cmd, "w") as f:
        json.dump(dict(ZERO, vtheta=0.3), f)
    assert not n.head_ready()[0]                                        # turning
    with open(cmd, "w") as f:
        json.dump(ZERO, f)
    clock[0] += 1.0
    ok, st = n.head_ready()
    assert not ok and "busy" in st["why"]                               # stopped 1 s ago: still busy
    clock[0] += nc.IDLE_QUIET_S
    brain_log(log, "walk", ZERO, age=-(clock[0] - time.time()))          # a fresh row on the fake clock
    assert n.head_ready()[0]


def test_r18_own_head_pose_is_not_a_task_and_a_task_start_ends_the_take(tmp_path, monkeypatch):
    n, _, cmd = _r18(tmp_path, monkeypatch, ZERO, ZERO)
    n.head.default = dict(nc.DEFAULT_HEAD)
    n.head.start(0.0, 0.8, 0.2, hold=True)
    head, _, _ = n.head.tick(0.0)
    assert n.writer.write(head)
    assert n.head_ready()[0]                                            # our own head command does not block us
    st = n.gate.state()
    assert n.gate.note_busy(st, own=n._own_cmd()) is None
    with open(cmd, "w") as f:                                           # approach.py takes the head
        json.dump(dict(ZERO, head={"head_pitch": 0.9}), f)
    busy = n.gate.note_busy(n.gate.state(), own=n._own_cmd())
    assert busy and n.drop_take(busy) and not n.head.active


def test_follow_brain_rejects_conflicting_flags():
    import pytest
    for extra in (["--audio-only"], ["--no-gate"], ["--turn"], ["--idle"]):
        with pytest.raises(SystemExit):
            nc.parse_args(["--follow-brain", *extra])
    assert nc.parse_args(["--follow-brain"]).follow_brain


# ----------------------------------------------------------------- R18 bridge: Voice Mochi's "ack" -> namecall_look.py

class _Scene:
    """A fake brain for namecall_look.run_look: a scene clock, a tick row per sleep, a control file, a process list."""

    def __init__(self, tmp_path, cmd0, row_cmd=None, procs=(), quat=None):
        self.log = str(tmp_path / "duck_wired_log_v.jsonl")
        self.cmd = str(tmp_path / "cmd.json")
        self.caller = str(tmp_path / "duck_caller.json")
        self.faces = str(tmp_path / "caller_faces.sqlite")   # R19 b face store, never the real ~/duck-state one
        self.quat = quat          # raw BNO085 quaternion in every tick row (R19 world heading), None = no quat
        self.t = time.time()
        self.procs = list(procs)
        self.events = []          # (at_s, fn) run from sleep()
        self.t0 = self.t
        self.row_cmd = row_cmd or dict(ZERO)
        with open(self.cmd, "w") as f:
            json.dump(cmd0, f)
        for i in range(5):
            self.row(self.t - 1.0 + 0.2 * i)

    def row(self, t=None):
        r = dict(t=self.t if t is None else t, mode="walk", cmd=self.row_cmd, torque=True)
        if self.quat is not None:
            r["quat"] = list(self.quat)
        with open(self.log, "a") as f:
            f.write(json.dumps(r) + "\n")

    def now(self):
        return self.t

    def sleep(self, dt):
        self.t += dt
        self.row()
        for ev in list(self.events):
            if self.t - self.t0 >= ev[0]:
                self.events.remove(ev)
                ev[1]()

    def run(self, **kw):
        import namecall_look as nl
        kw.setdefault("caller_path", self.caller)
        kw.setdefault("faces_path", self.faces)
        return nl.run_look(cmd=self.cmd, brain_logs=self.log.replace("_v.jsonl", "_*.jsonl"), face=False, now=self.now,
                           sleep=self.sleep, procs=lambda: list(self.procs), **kw)

    def read(self):
        return json.load(open(self.cmd))


def test_r18_voice_ack_idle_looks_keeps_the_quack_and_ends_on_the_plain_zero_walk(tmp_path, capsys):
    """voice_actor quacked (quack counter merged into the zero walk); the duck is idle: namecall's look runs, every
    head write keeps the quack counter, and the end leaves the zero-command walk without a head key."""
    s = _Scene(tmp_path, dict(ZERO, quack=7))
    seen = []
    s.events = [(t, (lambda: seen.append(s.read()))) for t in (0.5, 1.5, 3.0)]
    out = s.run()
    first = json.loads(capsys.readouterr().out.splitlines()[0])
    assert first["look"] is True and out["end"] == "done" and out["writes"] > 50
    assert all(c.get("quack") == 7 and "head" in c for c in seen)
    yaws = [c["head"]["head_yaw"] for c in seen]
    assert all(abs(y) <= 0.6 + 1e-6 for y in yaws)                     # S3 cap
    assert s.read() == dict(ZERO, quack=7)                              # back to the plain zero walk


def test_r18_voice_ack_side_from_the_ear_lag_turns_toward_the_caller(tmp_path, capsys):
    import namecall_look as nl
    rng = np.random.default_rng(1)
    src = np.concatenate([np.zeros(FS), rng.standard_normal(FS // 2) * np.hanning(FS // 2)])   # room, then the call
    left, right = src, np.concatenate([np.zeros(8), src[:-8]])          # the right ear hears it 8 samples later: left
    floor = 1e-3 * rng.standard_normal((len(src), 2))
    lag, peak = nl.ear_pair_lag(np.stack([left, right], axis=1) + floor)
    assert abs(lag + 8) < 0.5 and peak > nc.SIDE_LAG_MIN_PEAK
    lag0, peak0 = nl.ear_pair_lag(floor)                                # room noise only: no usable side
    assert peak0 < nc.SIDE_LAG_MIN_PEAK
    s = _Scene(tmp_path, dict(ZERO))
    seen = []
    s.events = [(1.5, lambda: seen.append(s.read()))]
    s.run(lag=lag, peak=peak)
    first = json.loads(capsys.readouterr().out.splitlines()[0])
    assert first["side"] == 1 and seen[0]["head"]["head_yaw"] > nc.DEFAULT_HEAD["head_yaw"] + 0.2


def test_r18_voice_ack_busy_is_quack_only_and_never_writes(tmp_path, capsys):
    walking = dict(ZERO, vx=0.25, for_s=0.6)
    for cmd0, row, procs, word in ((walking, walking, (), "for_s"),
                                    (dict(ZERO, head={"head_pitch": 0.9}), ZERO, ("approach.py",), "approach.py"),
                                    (dict(ZERO), ZERO, ("seepick.py", "pick_loop.py"), "pick_loop.py")):
        d = tmp_path / word.replace(".", "_")
        d.mkdir()
        s = _Scene(d, cmd0, row_cmd=row, procs=procs)
        out = s.run()
        first = json.loads(capsys.readouterr().out.splitlines()[0])
        assert first["look"] is False and word in first["why"] and out["end"] == "busy"
        assert s.read() == cmd0


def test_r18_voice_ack_waits_for_rest_after_a_walk(tmp_path, capsys):
    """The fetch just ended: the brain walked 1 s ago, the command is back at zero. Quack only."""
    s = _Scene(tmp_path, dict(ZERO))
    with open(s.log, "a") as f:
        f.write(json.dumps(dict(t=s.t - 1.0, mode="walk", cmd=dict(ZERO, vx=0.25), torque=True)) + "\n")
        f.write(json.dumps(dict(t=s.t, mode="walk", cmd=dict(ZERO), torque=True)) + "\n")
    out = s.run()
    assert out["end"] == "busy" and "moving" in out["why"]


def test_r18_voice_ack_task_or_app_starting_mid_look_takes_the_head_back(tmp_path, capsys):
    approach = dict(ZERO, head={"head_pitch": 0.9, "head_yaw": 0.0})
    s = _Scene(tmp_path, dict(ZERO))

    def start_approach():
        with open(s.cmd, "w") as f:
            json.dump(approach, f)
    s.events = [(1.0, start_approach)]
    out = s.run()
    assert out["end"].startswith("busy") and s.read() == approach       # never written over, no head-home write
    d = tmp_path / "app"
    d.mkdir()
    s2 = _Scene(d, dict(ZERO))

    def app_takes_lease():
        with open(s2.cmd + ".driver", "w") as f:
            json.dump({"id": "page-1", "name": "phone", "last": time.monotonic()}, f)
    s2.events = [(1.0, app_takes_lease)]
    out = s2.run()
    assert out["end"].startswith("busy") and "phone" in out["end"]


def test_r18_voice_ack_sigterm_before_a_fetch_leaves_the_zero_walk(tmp_path, capsys):
    import namecall_look as nl
    s = _Scene(tmp_path, dict(ZERO))

    def term():
        raise nl.Stop()
    s.events = [(1.0, term)]
    out = s.run()
    assert out["end"].startswith("stopped") and s.read() == dict(ZERO)


# ----------------------------------------------------------------- R19: remember where the caller stands (and the face)

def _raw_quat_for_body_yaw(target):
    """A raw BNO085 quaternion (rotation about z) whose walk_brain body heading is closest to target."""
    from walk_brain import body_quat, yaw_of
    best = None
    for a in np.linspace(-math.pi, math.pi, 3601):
        q = (math.cos(a / 2), 0.0, 0.0, math.sin(a / 2))
        err = abs((yaw_of(body_quat(q)) - target + math.pi) % (2 * math.pi) - math.pi)
        if best is None or err < best[0]:
            best = (err, q)
    return best[1]


class _EmbFinder(FakeFinder):
    """FakeFinder whose sightings carry an embedding, as facefind's do after want_embedding()."""

    def __init__(self, gaze, world=None, t_face=0.0, emb=None):
        super().__init__(gaze, world, t_face)
        self.wanted = 0
        self.emb = emb

    def want_embedding(self, n=1):
        self.wanted = n

    def latest(self, now=None, stale_s=1.0):
        r = super().latest(now, stale_s)
        if r is not None and self.wanted:
            r["embedding"] = list(self.emb) if self.emb is not None else [1.0 / math.sqrt(512)] * 512
        return r


def test_r19_face_lock_writes_the_caller_with_world_bearing_imu_yaw_plus_head_yaw(tmp_path, capsys):
    """Idle look, a face 0.5 rad left of the nose, the IMU heading 2.9 rad: the first face lock writes the caller with
    bearing = wrap(imu_yaw + head_yaw) (2.9 + 0.5 wraps to -2.88), the pitch, a range, the side and the embedding."""
    import namecall_look as nl
    from walk_brain import body_quat, yaw_of
    q = _raw_quat_for_body_yaw(2.9)
    imu = yaw_of(body_quat(q))
    s = _Scene(tmp_path, dict(ZERO), quat=q)
    t_face = s.t + 0.5
    out = s.run(finder=lambda n: _EmbFinder(n.head.gaze, world=(0.5, 0.9), t_face=t_face), lag=-8.0, peak=0.5)
    assert out["caller"] is True and out["caller_writes"] == 1
    rec = json.load(open(s.caller))
    assert abs(rec["imu_yaw"] - imu) < 1e-3 and abs(imu - 2.9) < 0.01
    assert abs(rec["head_yaw"] - 0.5) < 0.02
    want = (rec["imu_yaw"] + rec["head_yaw"] + math.pi) % (2 * math.pi) - math.pi
    assert abs(rec["bearing"] - want) < 1e-3 and rec["bearing"] < -2.8         # wrapped into +-pi
    assert abs(rec["head_pitch"] - 0.9) < 0.02 and rec["range_m"] > 0 and rec["range_cue"] == "box_h"
    assert rec["side"] == 1 and rec["lag"] == -8.0 and len(rec["embedding"]) == 512
    assert t_face <= rec["t"] <= s.t
    # read 5 s after the lock: the look's own length follows namecall's wall-clock-seeded Expressor (10 to 15 s)
    r = nl.read_caller(10.0, path=s.caller, now=lambda: rec["t"] + 5.0)
    assert r is not None and r["bearing"] == rec["bearing"] and 0 <= r["age_s"] <= 10.0
    assert nl.read_caller(1.0, path=s.caller, now=lambda: s.t + 60.0) is None   # too old for the caller
    assert nl.read_caller(None, path=str(tmp_path / "none.json")) is None
    assert not [p for p in os.listdir(tmp_path) if ".tmp" in p]                 # tmp file renamed, none left


def test_r19_no_face_lock_round_has_no_caller_and_busy_writes_nothing(tmp_path, capsys):
    """R21: a look without a face lock replaces the previous round's caller with its own round record (caller false),
    so read_caller gives None however fresh; an old record without round still reads. Busy: no round, no record."""
    import namecall_look as nl
    s = _Scene(tmp_path, dict(ZERO), quat=_raw_quat_for_body_yaw(0.0))
    old = dict(t=s.t - 1.0, bearing=1.0, head_yaw=1.0, range_m=1.5)            # written before rounds existed
    with open(s.caller, "w") as f:
        json.dump(old, f)
    assert nl.read_caller(60.0, path=s.caller, now=s.now)["bearing"] == 1.0    # backward compatible
    out = s.run(finder=lambda n: FakeFinder(n.head.gaze, world=None))      # nobody in view
    assert out["caller"] is False and out["caller_writes"] == 0 and out["round"]
    rec = json.load(open(s.caller))
    assert rec["caller"] is False and rec["round"] == out["round"] and "bearing" not in rec
    assert nl.read_caller(None, path=s.caller, now=s.now) is None              # no caller this round
    assert nl.read_round(s.caller)["round"] == out["round"]
    d = tmp_path / "busy"
    d.mkdir()
    s2 = _Scene(d, dict(ZERO), procs=("approach.py",))
    out = s2.run(finder=lambda n: FakeFinder(n.head.gaze, world=(0.0, 0.9)))
    assert out["end"] == "busy" and not os.path.exists(s2.caller)            # busy: no look, no record


def test_r19_range_from_face_size_within_30_percent_at_1_and_2_m():
    """A synthetic adult face (IPD 66 mm, SCRFD box 200 x 160 mm: not the assumed sizes) projected with the calibrated
    focal length at 1 m and 2 m, straight on and seen 40 deg from below (box height x cos 40), through
    FaceFinder.analyse and face_range_m: within 30 %. The embedding comes once after want_embedding(1)."""
    import facefind
    import namecall_look as nl
    fx = nl.focal_px()
    assert abs(fx - 534.18) < 1.0                                               # u20cam_intrinsics.json (calibration)

    class Pipe:
        min_ipd_px = 0.0

        def __init__(self):
            self.box = None

        def detect(self, img, max_num=0):
            (x1, y1, x2, y2), kps = self.box
            return np.array([[x1, y1, x2, y2, 0.9]], np.float32), np.array([kps], np.float32)

        def embed_aligned(self, crops):
            v = np.ones((len(crops), 512), np.float32)
            return v / np.linalg.norm(v, axis=1, keepdims=True)

    pipe = Pipe()
    ff = facefind.FaceFinder(pipeline=pipe, person=False, now=lambda: 0.0)
    ff.want_embedding(1)
    img = np.zeros((360, 640, 3), np.uint8)
    embedded = 0
    for d in (1.0, 2.0):
        for view_up_deg in (0.0, 40.0):
            h_px = fx * 0.20 * math.cos(math.radians(view_up_deg)) / d
            w_px, ipd_px = fx * 0.16 / d, fx * 0.066 / d
            cx, cy = 320.0, 180.0
            kps = [(cx - ipd_px / 2, cy - 0.1 * h_px), (cx + ipd_px / 2, cy - 0.1 * h_px), (cx, cy),
                   (cx - 0.3 * w_px, cy + 0.25 * h_px), (cx + 0.3 * w_px, cy + 0.25 * h_px)]
            pipe.box = ((cx - w_px / 2, cy - h_px / 2, cx + w_px / 2, cy + h_px / 2), kps)
            res = ff.analyse(img, 0.0)
            assert abs(res["ipd"] * facefind.F_PX - ipd_px) < 0.05 and "_kps" not in res["faces"][0]
            embedded += "embedding" in res
            rng, cue = nl.face_range_m(res)
            assert abs(rng - d) / d < 0.30, (d, view_up_deg, rng, cue)
            box_only = nl.face_range_m(dict(size=res["size"]))[0]
            if view_up_deg == 0.0:
                assert abs(box_only - d) / d < 0.30
    assert embedded == 1 and ff.embed_left == 0


def _unit(v):
    v = np.asarray(v, np.float64)
    return v / np.linalg.norm(v)


def _near(v, cos, rng):
    """A unit vector at cosine `cos` from unit v (a perturbed sample of the same face)."""
    r = rng.standard_normal(v.shape)
    r = _unit(r - (r @ v) * v)
    return cos * v + math.sqrt(1 - cos * cos) * r


def test_r19b_same_face_is_the_same_caller_across_a_restart_and_a_new_face_is_new(tmp_path):
    """Synthetic ArcFace-like embeddings: Shawn's face, then his face again at cosine 0.55 to 0.8 (another look) after
    the store was closed and reopened (a brain restart or reboot: the file is all that survives), and a stranger
    (random, cosine near 0): Shawn is the same person every time and the owner candidate, the stranger is new and not."""
    import caller_faces as cf
    rng = np.random.default_rng(19)
    path = str(tmp_path / "duck-state" / "caller_faces.sqlite")
    shawn = _unit(rng.standard_normal(512))
    first = cf.observe_once(shawn, t=1000.0, path=path)
    assert first["match"] == "new" and first["score"] is None and first["owner_candidate"] is True
    assert os.path.exists(path) and first["match_cos"] == 0.40
    seen = []
    for k, c in enumerate((0.8, 0.6, 0.55, 0.7, 0.65)):
        r = cf.observe_once(_near(shawn, c, rng), t=2000.0 + k, path=path)     # one process per look
        seen.append(r)
        assert r["match"] == "same" and r["person"] == first["person"] and r["owner_candidate"] is True, r
        assert r["score"] >= 0.40
    other = _unit(rng.standard_normal(512))
    o = cf.observe_once(other, t=3000.0, path=path)
    assert o["match"] == "new" and o["person"] != first["person"] and o["owner_candidate"] is False
    assert o["score"] < 0.2
    again = cf.observe_once(_near(other, 0.7, rng), t=3001.0, path=path)
    assert again["match"] == "same" and again["person"] == o["person"] and again["owner_candidate"] is False
    back = cf.observe_once(_near(shawn, 0.6, rng), t=4000.0, path=path)
    assert back["person"] == first["person"] and back["match"] == "same" and back["people"] == 2
    with cf.CallerFaces(path) as store:                                         # kept on disk, assigned
        n = store.mem.db.execute("SELECT person_id, COUNT(*) FROM samples GROUP BY person_id").fetchall()
        assert dict(n) == {first["person"]: 7, o["person"]: 2}
        assert store.owner_candidate() == first["person"]


def test_r19b_a_real_face_and_its_augmented_copies_are_one_caller_other_faces_are_new(tmp_path):
    """The InsightFace sample photo (pet/identity/samples/t1.jpg, 6 people) through the duck's own pipeline
    (pet.identity.face.FacePipeline, buffalo_sc): face A stored, the store reopened, A flipped / darkened / blurred /
    halved / JPEG q30 is the same caller every time; every other face in the photo is a new person."""
    import pytest
    cv2 = pytest.importorskip("cv2")
    import caller_faces as cf
    img_path = os.path.join(cf.ROOT, "pet", "identity", "samples", "t1.jpg")
    if not os.path.exists(img_path) or not os.path.isdir(os.path.join(cf.ROOT, "pet", "identity", "models", "buffalo_sc")):
        pytest.skip("pet/identity sample image or buffalo_sc models not fetched (fetch_models.sh)")
    from pet.identity.face import FacePipeline
    import caller_faces as cf
    pipe = FacePipeline()
    img = cv2.imread(img_path)

    def faces(im):
        fs = pipe.analyze(im)
        return sorted(fs, key=lambda f: float(f.bbox[0]))

    base = faces(img)
    assert len(base) == 6
    path = str(tmp_path / "caller_faces.sqlite")
    a = cf.observe_once(base[0].embedding, t=1.0, path=path)
    assert a["match"] == "new" and a["owner_candidate"]
    augs = {"flip": lambda im: cv2.flip(im, 1),
            "dark": lambda im: (im * 0.5).astype(np.uint8),
            "blur": lambda im: cv2.GaussianBlur(im, (5, 5), 1.5),
            "half": lambda im: cv2.resize(im, None, fx=0.5, fy=0.5),
            "jpeg30": lambda im: cv2.imdecode(cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 30])[1], 1)}
    for k, (name, f) in enumerate(augs.items()):
        fs = faces(f(img))
        if name == "flip":
            fs = fs[::-1]
        r = cf.observe_once(fs[0].embedding, t=10.0 + k, path=path)
        assert r["match"] == "same" and r["person"] == a["person"], (name, r)
    for k, f in enumerate(base[1:]):
        r = cf.observe_once(f.embedding, t=100.0 + k, path=path)
        assert r["match"] == "new" and not r["owner_candidate"], (k, r)
        assert r["score"] < 0.40
    assert cf.observe_once(base[0].embedding, t=200.0, path=path)["person"] == a["person"]


def test_r19b_each_look_writes_who_into_the_caller_record_and_log_and_survives_restart(tmp_path, capsys):
    """Through run_look: the first look's face is new and the owner candidate; a second look (a new process, same
    store file) with a perturbed copy says same person; a third look with another face says new. who goes into
    /tmp/duck_caller.json, the end record and the namecall log's caller row (without the embedding)."""
    rng = np.random.default_rng(7)
    shawn = _unit(rng.standard_normal(512))
    faces = str(tmp_path / "home" / "duck-state" / "caller_faces.sqlite")
    outs = []
    for k, emb in enumerate((shawn, _near(shawn, 0.6, rng), _unit(rng.standard_normal(512)))):
        d = tmp_path / f"look{k}"
        d.mkdir()
        s = _Scene(d, dict(ZERO), quat=_raw_quat_for_body_yaw(0.0))
        logp = str(d / "look.jsonl")
        out = s.run(finder=lambda n, e=emb, t=s.t + 0.5: _EmbFinder(n.head.gaze, world=(0.3, 0.9), t_face=t, emb=e),
                    faces_path=faces, log_path=logp)
        rec = json.load(open(s.caller))
        assert rec["who"] == out["who"] and "embedding" in rec
        rows = [json.loads(x) for x in open(logp) if '"caller"' in x]
        row = [r for r in rows if r.get("kind") == "caller"][-1]
        assert row["who"]["match"] == out["who"]["match"] and row["embedding"] is True
        outs.append(out["who"])
    assert outs[0]["match"] == "new" and outs[0]["owner_candidate"] is True
    assert outs[1]["match"] == "same" and outs[1]["person"] == outs[0]["person"] and outs[1]["score"] >= 0.40
    assert outs[2]["match"] == "new" and outs[2]["person"] != outs[0]["person"] and not outs[2]["owner_candidate"]


def test_r19b_a_broken_store_never_stops_the_look(tmp_path, capsys):
    s = _Scene(tmp_path, dict(ZERO), quat=_raw_quat_for_body_yaw(0.0))
    bad = tmp_path / "not_a_dir"
    bad.write_text("x")
    out = s.run(finder=lambda n: _EmbFinder(n.head.gaze, world=(0.0, 0.9), t_face=s.t + 0.5),
                faces_path=str(bad / "faces.sqlite"))
    assert out["caller"] is True and "error" in out["who"]
    assert "embedding" in json.load(open(s.caller))


class _CrowdFinder(FakeFinder):
    """Several faces fixed in the world: [(yaw, pitch, size, embedding)], reported like facefind after
    want_embedding(1): top level = the largest face (what the head attends to), faces = all, each with its embedding."""

    def __init__(self, gaze, people, t_face=0.0):
        big = max(people, key=lambda p: p[2])
        super().__init__(gaze, world=(big[0], big[1]), t_face=t_face)
        self.people, self.wanted = people, 0

    def want_embedding(self, n=1):
        self.wanted = n

    def latest(self, now=None, stale_s=1.0):
        r = super().latest(now, stale_s)
        if r is None:
            return None
        gy, gp = self.gaze(now)
        faces = sorted((dict(yaw_err=gy - y, pitch_err=p - gp, size=sz, score=0.9) for y, p, sz, _ in self.people),
                       key=lambda f: -f["size"])
        by_size = sorted(self.people, key=lambda q: -q[2])
        if self.wanted:
            for f, q in zip(faces, by_size):
                f["embedding"] = list(q[3])
            r["embedding"] = faces[0]["embedding"]
        r.update(faces=faces, size=faces[0]["size"])
        return r


def _round(tmp_path, k, faces, finder, **kw):
    d = tmp_path / f"round{k}"
    d.mkdir()
    s = _Scene(d, dict(ZERO), quat=_raw_quat_for_body_yaw(0.0))
    s.caller = str(tmp_path / "duck_caller.json")                              # one caller file across rounds
    out = s.run(finder=lambda n, t=s.t + 0.5: finder(n, t), faces_path=faces, **kw)
    return out, json.load(open(s.caller)), s


def test_r21_two_people_alternating_rounds_each_round_names_its_own_caller(tmp_path, capsys):
    """Shawn, then a guest, then Shawn, then the guest (one alone in view each round, from different spots): every
    round has its own id, its caller is that round's person (p1, p2, p1, p2; new, new, same, same), the owner candidate
    stays Shawn, and a fifth round with nobody in view has no caller instead of the guest."""
    import namecall_look as nl
    rng = np.random.default_rng(21)
    shawn, guest = _unit(rng.standard_normal(512)), _unit(rng.standard_normal(512))
    faces = str(tmp_path / "caller_faces.sqlite")
    plan = [(shawn, 0.4), (guest, -0.3), (shawn, -0.2), (guest, 0.5)]
    got = []
    for k, (who, yaw) in enumerate(plan):
        emb = _near(who, 0.65, rng) if k >= 2 else who
        out, rec, s = _round(tmp_path, k, faces, lambda n, t, e=emb, y=yaw: _EmbFinder(n.head.gaze, world=(y, 0.9),
                                                                                     t_face=t, emb=e))
        assert rec["round"] == out["round"] and rec["caller"] is True and rec["caller_choice"] == "only"
        assert nl.read_caller(None, path=s.caller, now=s.now, round_id=out["round"])["who"] == rec["who"]
        got.append((out["round"], rec["who"]["person"], rec["who"]["match"], rec["who"]["owner_candidate"]))
    assert len({g[0] for g in got}) == 4
    p1, p2 = got[0][1], got[1][1]
    assert p1 != p2 and [g[1] for g in got] == [p1, p2, p1, p2]
    assert [g[2] for g in got] == ["new", "new", "same", "same"]
    assert [g[3] for g in got] == [True, False, True, False]
    out, rec, s = _round(tmp_path, 9, faces, lambda n, t: FakeFinder(n.head.gaze, world=None))
    assert rec["caller"] is False and rec["round"] == out["round"] != got[-1][0]
    assert nl.read_caller(None, path=s.caller, now=s.now) is None                 # not the guest of round 4
    assert nl.read_caller(None, path=s.caller, now=s.now, round_id=got[-1][0]) is None


def test_r21_two_faces_in_view_the_ears_side_picks_the_caller_not_the_largest(tmp_path, capsys):
    """Shawn (small, 0.4 rad left) and a guest (large, 0.3 rad right) both in view. A call heard on the left (lag -8,
    side_lag +1) records Shawn's bearing and face; heard on the right, the guest; with no ear side the round records
    caller_unsure and the face is matched but not added to the store."""
    import caller_faces as cf
    rng = np.random.default_rng(5)
    shawn, guest = _unit(rng.standard_normal(512)), _unit(rng.standard_normal(512))
    faces = str(tmp_path / "caller_faces.sqlite")
    crowd = [(0.4, 0.9, 0.06, shawn), (-0.3, 0.9, 0.12, guest)]
    out, rec, _ = _round(tmp_path, 0, faces, lambda n, t: _CrowdFinder(n.head.gaze, crowd, t), lag=-8.0, peak=0.5)
    assert rec["side_lag"] == 1 and rec["caller_choice"] == "side" and not rec["caller_unsure"]
    assert abs(rec["head_yaw"] - 0.4) < 0.05 and rec["n_faces"] == 2
    assert abs(float(np.dot(rec["embedding"], shawn)) - 1.0) < 1e-3 and rec["who"]["match"] == "new"
    pid_shawn = rec["who"]["person"]
    out, rec, _ = _round(tmp_path, 1, faces, lambda n, t: _CrowdFinder(n.head.gaze, crowd, t), lag=8.0, peak=0.5)
    assert rec["side_lag"] == -1 and rec["caller_choice"] == "side" and abs(rec["head_yaw"] + 0.3) < 0.05
    assert rec["who"]["person"] != pid_shawn and abs(float(np.dot(rec["embedding"], guest)) - 1.0) < 1e-3
    with cf.CallerFaces(faces) as st:
        n_before = st.mem.db.execute("SELECT COUNT(*) FROM samples").fetchone()[0]
    out, rec, _ = _round(tmp_path, 2, faces, lambda n, t: _CrowdFinder(n.head.gaze, crowd, t))
    assert rec["caller_unsure"] is True and rec["caller_choice"].startswith("unsure") and out["caller_unsure"] is True
    assert rec["who"]["stored"] is False and rec["who"]["match"] == "same"        # the largest (guest) is known
    with cf.CallerFaces(faces) as st:
        assert st.mem.db.execute("SELECT COUNT(*) FROM samples").fetchone()[0] == n_before


def test_r21_pick_round_caller_finds_this_rounds_caller_among_faces_or_says_unsure():
    """R20's return-time look: faces of one frame against the round's caller embedding. Shawn's round -> Shawn's face
    (index 1) even though the guest's is first and larger; the guest's round -> index 0; a look-alike pair that both
    fit -> unsure; the caller not in view, or no embeddings -> none."""
    import caller_faces as cf
    rng = np.random.default_rng(20)
    shawn, guest = _unit(rng.standard_normal(512)), _unit(rng.standard_normal(512))
    frame = [dict(yaw_err=-0.2, size=0.12, embedding=list(_near(guest, 0.6, rng))),
             dict(yaw_err=0.3, size=0.06, embedding=list(_near(shawn, 0.6, rng)))]
    r = cf.pick_round_caller(frame, shawn)
    assert r["status"] == "caller" and r["index"] == 1 and r["face"] is frame[1] and r["score"] >= 0.40
    assert r["scores"][0] < 0.2
    assert cf.pick_round_caller(frame, _near(guest, 0.7, rng))["index"] == 0
    twins = [dict(embedding=list(_near(shawn, 0.6, rng))), dict(embedding=list(_near(shawn, 0.6, rng)))]
    u = cf.pick_round_caller(twins, shawn)
    assert u["status"] == "unsure" and u["index"] is None and u["face"] is None
    assert cf.pick_round_caller(frame, _unit(rng.standard_normal(512)))["status"] == "none"
    assert cf.pick_round_caller([dict(yaw_err=0.0)], shawn) == dict(status="none", index=None, face=None, score=None,
                                                                     scores=[None], match_cos=0.40)
    assert cf.pick_round_caller(frame, None)["status"] == "none"


def test_r21_facefind_embeds_every_face_of_the_embedded_frame():
    """Two faces in one frame after want_embedding(1): both carry an embedding (largest first), once."""
    import facefind

    class Pipe:
        min_ipd_px = 0.0

        def detect(self, img, max_num=0):
            boxes = [[100, 100, 160, 180, 0.9], [400, 120, 500, 250, 0.9]]
            kps = [[(x1 + 15, y1 + 30), (x2 - 15, y1 + 30), ((x1 + x2) / 2, (y1 + y2) / 2), (x1 + 20, y2 - 20),
                    (x2 - 20, y2 - 20)] for x1, y1, x2, y2, _ in boxes]
            return np.array(boxes, np.float32), np.array(kps, np.float32)

        def embed_aligned(self, crops):
            v = np.random.default_rng(len(crops)).standard_normal((len(crops), 512)).astype(np.float32)
            return v / np.linalg.norm(v, axis=1, keepdims=True)

    ff = facefind.FaceFinder(pipeline=Pipe(), person=False, now=lambda: 0.0)
    ff.want_embedding(1)
    img = np.zeros((360, 640, 3), np.uint8)
    res = ff.analyse(img, 0.0)
    assert res["n"] == 2 and all(len(f["embedding"]) == 512 for f in res["faces"])
    assert res["faces"][0]["size"] >= res["faces"][1]["size"] and res["embedding"] == res["faces"][0]["embedding"]
    assert ff.embed_left == 0
    res2 = ff.analyse(img, 0.25)
    assert "embedding" not in res2 and all("embedding" not in f for f in res2["faces"])


def test_r21_the_head_turns_to_the_ears_side_face_not_the_largest(tmp_path, capsys):
    """Shawn (small, 0.4 rad left) and a larger guest (0.3 rad right) in view, call heard on the left: the head centres
    on Shawn's face through the eye contact and never swings to the larger guest (namecall alone follows the largest);
    with no ear side the look keeps following the largest face, as before."""
    rng = np.random.default_rng(7)
    shawn, guest = _unit(rng.standard_normal(512)), _unit(rng.standard_normal(512))
    crowd = [(0.4, 0.9, 0.06, shawn), (-0.3, 0.9, 0.12, guest)]

    def heads(k, **kw):
        d = tmp_path / f"h{k}"
        d.mkdir()
        s = _Scene(d, dict(ZERO), quat=_raw_quat_for_body_yaw(0.0))
        seen = []
        s.events = [(0.5 + 0.25 * i, lambda: seen.append(s.read().get("head"))) for i in range(30)]
        out = s.run(finder=lambda n, t=s.t + 0.5: _CrowdFinder(n.head.gaze, crowd, t), **kw)
        return out, [h["head_yaw"] for h in seen if h]

    out, yaws = heads(0, lag=-8.0, peak=0.5)
    assert out["caller"] is True and yaws
    assert min(yaws[4:]) > 0.1 and any(abs(y - 0.4) < 0.08 for y in yaws), yaws
    out, yaws = heads(1)
    assert out["caller_unsure"] is True and any(abs(y + 0.3) < 0.08 for y in yaws), yaws
