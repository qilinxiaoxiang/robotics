"""Session agent for s3_session.py. Runs on the A7Z inside ONE ssh session for the whole robot session (sent as base64 on
the ssh command line, nothing installed), so no command costs a new ssh login (FAULTS.json brain-loop-stall-220ms: logins
load the SD card and the brain's control loop stalls). Stdlib only. One JSON request per stdin line; every answer is one
JSON line, and the ops that return bytes add exactly "len" raw bytes after that line.

  {"n":1,"op":"hello"}                          time, brain process (--log, --models), ~/duck-policy, control file, phone
                                                lease, sha256 of walk61/stand61 in the models dir, MANIFEST slots
  {"n":2,"op":"put","cmd":{...}}                atomic write of the control file (temp + rename, as duck-command.py does)
  {"n":3,"op":"put","cmd":{...},"release_after_s":3.5,"release_cmd":{...}}
                                                the same, then this process writes release_cmd itself after that many
                                                seconds (timer here on the A7Z: the release does not wait on the link and
                                                never goes through the brain's own for_s expiry, which writes the file on
                                                the brain's control thread)
  {"n":4,"op":"released","timeout_s":10}        wait for the pending release; answers its write time
  {"n":5,"op":"zero","cmd":{...}}               cancel a pending release and write this (zero) command now
  {"n":6,"op":"tail","bytes":N}                 the last N bytes of the brain log, cut to whole lines (no parsing here)
  {"n":7,"op":"frame"}                          the head camera frame /dev/shm/a7z_cam.bgr if a7z_cam.py publishes one
  {"n":8,"op":"brainout","bytes":8000}          the first bytes of the running brain's stdout (.out) file
hello also gives the brain's argv, the sha256 of groundpick61/sitstand61, the MANIFEST's main keys (manifest_full) and
the active set's brain-args file when it has one.

Safety: when stdin closes (the Mac script ended or the link dropped) or on SIGHUP/SIGTERM, a pending release is written
at once, and a control file that still holds a nonzero walk velocity is rewritten to the zero command (head kept).
"""
import hashlib
import json
import os
import signal
import sys
import threading
import time

CMD = "/tmp/duck_cmd.json"
LEASE = CMD + ".driver"
BRAIN = "walk_wired.py"
LOCK = threading.Lock()
PENDING = {"timer": None, "cmd": None, "t_write": None, "done": threading.Event()}
OUT = sys.stdout.buffer


def write(cmd):
    tmp = CMD + ".s3.tmp"
    with open(tmp, "w") as f:
        json.dump(cmd, f)
    os.replace(tmp, CMD)
    return time.time()


def read_cmd():
    try:
        with open(CMD) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def brain():
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                a = [x.decode(errors="replace") for x in f.read().split(b"\0") if x]
        except OSError:
            continue
        if len(a) >= 2 and a[1].endswith(BRAIN):
            log = a[a.index("--log") + 1] if "--log" in a else None
            models = a[a.index("--models") + 1] if "--models" in a else None
            return dict(pid=int(pid), log=log, models=models, argv=a)
    return None


def brainout(nbytes=8000):
    """The head of the running brain's stdout file: duck-run.sh links ~/duck-logs/duck_wired_<suf>.out to the tmpfs
    file next to --log ~/duck-logs/duck_wired_log_<suf>.jsonl. Only the first nbytes are read."""
    log = (brain() or {}).get("log")
    if not log:
        return b""
    d, base = os.path.split(log)
    path = os.path.join(d, base.replace("duck_wired_log_", "duck_wired_", 1).rsplit(".jsonl", 1)[0] + ".out")
    try:
        with open(os.path.realpath(path), "rb") as f:
            return f.read(int(nbytes))
    except OSError:
        return b""


def sha(path):
    try:
        h = hashlib.sha256()
        with open(path, "rb") as f:
            for b in iter(lambda: f.read(1 << 20), b""):
                h.update(b)
        return h.hexdigest()
    except OSError:
        return None


def lease():
    try:
        with open(LEASE) as f:
            d = json.load(f)
        return dict(name=d.get("name"), idle_s=round(time.monotonic() - d["last"], 1))
    except (OSError, ValueError, KeyError):
        return None


def hello():
    b = brain()
    try:
        with open(os.path.expanduser("~/duck-policy")) as f:
            duck_policy = f.read().strip()
    except OSError:
        duck_policy = None
    models = (b or {}).get("models") or duck_policy
    slots, manifest, manifest_full, brain_args = {}, None, None, None
    if models:
        for s in ("walk61", "stand61", "groundpick61", "sitstand61"):
            slots[s] = sha(os.path.join(models, s + ".onnx"))
        try:
            with open(os.path.join(models, "MANIFEST.json")) as f:
                m = json.load(f)
            manifest = {k: m.get(k) for k in ("name", "slots", "gate_passed")}
            manifest_full = {k: m.get(k) for k in ("name", "source", "built", "slots", "gate_passed", "gate_model",
                                                   "forced") if k in m}
            manifest_full["files"] = {k: (v or "")[:12] for k, v in (m.get("files") or {}).items()}
        except (OSError, ValueError, AttributeError):
            pass
        try:
            with open(os.path.join(models, "brain-args")) as f:
                brain_args = f.read(4000)
        except OSError:
            pass
    return dict(time=time.time(), brain=b, duck_policy=duck_policy, models=models, cmd=read_cmd(), lease=lease(),
                slots=slots, manifest=manifest, manifest_full=manifest_full, brain_args=brain_args)


def fire():
    with LOCK:
        cmd = PENDING["cmd"]
        if cmd is None:
            return
        PENDING["t_write"] = write(cmd)
        PENDING["cmd"], PENDING["timer"] = None, None
        PENDING["done"].set()


def cancel():
    with LOCK:
        if PENDING["timer"] is not None:
            PENDING["timer"].cancel()
        PENDING["timer"], PENDING["cmd"] = None, None


def safe_stop(*_):
    fire()
    c = read_cmd()
    if c and c.get("mode") == "walk" and any(float(c.get(k) or 0) for k in ("vx", "vy", "vtheta")):
        z = {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}
        if isinstance(c.get("head"), dict):
            z["head"] = c["head"]
        write(z)


def tail(nbytes):
    b = brain()
    path = (b or {}).get("log")
    if not path:
        return None, b""
    with open(path, "rb") as f:
        f.seek(0, 2)
        size = f.tell()
        f.seek(max(0, size - int(nbytes)))
        data = f.read(int(nbytes))
    if size > nbytes:
        data = data[data.find(b"\n") + 1:]
    end = data.rfind(b"\n")
    return path, data[:end + 1] if end >= 0 else b""


def answer(d, raw=None):
    if raw is not None:
        d["len"] = len(raw)
    OUT.write((json.dumps(d) + "\n").encode())
    if raw is not None:
        OUT.write(raw)
    OUT.flush()


def main():
    signal.signal(signal.SIGHUP, lambda *a: (safe_stop(), os._exit(0)))
    signal.signal(signal.SIGTERM, lambda *a: (safe_stop(), os._exit(0)))
    answer(dict(ready=True, time=time.time()))
    for line in sys.stdin:
        n = None
        try:
            q = json.loads(line)
            n, op = q.get("n"), q["op"]
            if op == "hello":
                answer(dict(n=n, ok=True, **hello()))
            elif op == "put":
                cancel()
                t = write(q["cmd"])
                rel = q.get("release_after_s")
                if rel is not None:
                    with LOCK:
                        PENDING["cmd"] = q["release_cmd"]
                        PENDING["t_write"] = None
                        PENDING["done"] = threading.Event()
                        tm = threading.Timer(max(0.0, t + float(rel) - time.time()), fire)
                        tm.daemon = True
                        PENDING["timer"] = tm
                        tm.start()
                answer(dict(n=n, ok=True, t_write=t))
            elif op == "released":
                ok = PENDING["done"].wait(float(q.get("timeout_s", 10)))
                answer(dict(n=n, ok=ok, t_release=PENDING["t_write"]))
            elif op == "zero":
                cancel()
                answer(dict(n=n, ok=True, t_write=write(q["cmd"])))
            elif op == "tail":
                path, raw = tail(q["bytes"])
                answer(dict(n=n, ok=path is not None, log=path, time=time.time()), raw)
            elif op == "brainout":
                raw = brainout(q.get("bytes", 8000))
                answer(dict(n=n, ok=bool(raw)), raw)
            elif op == "frame":
                try:
                    with open("/dev/shm/a7z_cam.bgr", "rb") as f:
                        raw = f.read()
                except OSError:
                    raw = b""
                answer(dict(n=n, ok=bool(raw)), raw)
            else:
                raise ValueError(f"unknown op {op!r}")
        except Exception as e:  # one bad request never ends the session
            answer(dict(n=n, ok=False, error=f"{type(e).__name__}: {e}"))
    safe_stop()


main()
