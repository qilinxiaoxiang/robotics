"""fetch_home.GoHome closed in the as-built MuJoCo model (approach_sim.ApproachSimDuck: walk_wired's for_s and command
smoothing), with the walking set the robot runs (S3, microduck_rl/cmu/deploy/runs/bw-s3-wh2-skills/models; CURRENT-STATE
walking_policy: the 2026-11-28 bw-q-lean-imu set has the same walking and standing files), after a scripted outbound
leg that stands in for the fetch.

Drift: default none. approach_sim's robot drift (0.015 N m with trim -1.1079, fitted 2026-10-24 on walk61) makes the
current brain (heading hold, 2026-11-22) turn 76-98 deg in 5 s of straight walking in this sim with either policy set,
and 0.015 N m with trim 0 still turns 89-99 deg (2026-11-28, dbg runs on the Mac mini); without drift a straight
walk holds -0.7 deg (S3) and 3.1 deg (walk61). Sim ground speed at vx 0.25, measured the same way: S3 0.092 m/s,
walk61 0.048 m/s (V_SIM). The odometry speed error a robot run will have is tested with --v-scale (odometry speed =
V_SIM x scale).

Outbound (the stand-in for approach + pick): turn in place toward the ball at approach.VTH_SPIN, walk at VX steering
on the true pose (the real approach steers on the camera) until the trunk is approach.STOP_R from the ball, stand
PICK_S. Only fetch_home's odometry knows where the duck is: it is fed every tick with the trunk yaw and the command in
force (ApproachSimDuck.raw, which walk_wired's for_s stop zeroes as on the robot), at V_SIM. The caller stands CALLER_R from the start spot at CALLER_DEG left of the start heading.

  ~/.venvs/microduck-dyn/bin/python fetch_home_sim.py --suite [--out results.json]
  ~/.venvs/microduck-dyn/bin/python fetch_home_sim.py --dist 1.0 --bearing 60 [--no-caller]

Pass: GoHome ok, the trunk within fetch_home acceptance 0.25 m of the start, the heading within 15 deg of the
direction to the caller's true spot (or the start heading without a caller), no fall, no guard trip.
"""
import argparse
import json
import math
import os
import sys

SIM_PYTHON = os.path.expanduser("~/.venvs/microduck-dyn/bin/python")
if os.path.realpath(sys.prefix) != os.path.realpath(os.path.dirname(os.path.dirname(SIM_PYTHON))):
    os.execv(SIM_PYTHON, [SIM_PYTHON, os.path.abspath(__file__)] + sys.argv[1:])
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import approach as apc  # noqa: E402
import approach_sim as asim  # noqa: E402  (sets approach.V_REAL to the sim's speed)
import fetch_home as fh  # noqa: E402
from pickup_sim import TICK  # noqa: E402
from walk_brain import Brain  # noqa: E402

S3_MODELS = os.path.normpath(os.path.join(HERE, "..", "..", "..", "microduck_rl", "cmu", "deploy", "runs",
                                          "bw-s3-wh2-skills", "models"))
V_SIM = {"s3": 0.092, "walk61": 0.048}   # m/s at vx 0.25 in this sim, steady (1-6 s of walking), drift 0

PICK_S = 3.0
SIM_SPRING_DEG = 3.0   # sim in-place turns carry on 0-7 deg after the stop (robot: approach.FACE_SPRING 12)
CALLER_R, CALLER_DEG, CALLER_PITCH = 1.2, 30.0, 0.8
ACCEPT_R, ACCEPT_FACE_DEG = 0.25, 15.0
SUITE = tuple((d, b) for d in (0.5, 1.0) for b in (0.0, 60.0, -60.0))


class Duck(asim.ApproachSimDuck):
    def render(self):   # no camera in this test: nothing reads frames
        self.frames += 1
        return None

    def xy(self):
        return float(self.d.xpos[self.trunk, 0]), float(self.d.xpos[self.trunk, 1])


def outbound(duck, ball, odom, feed, max_s=60.0):
    """Turn toward the ball, walk to STOP_R from it, stand: the fetch stand-in. Returns why it ended."""
    t0 = duck.t

    def run(cmd, secs):
        duck.send(cmd)
        for _ in range(int(secs / TICK)):
            duck.tick()
            feed()
    x, y = duck.xy()
    b = math.atan2(ball[1] - y, ball[0] - x)
    err = fh.wrap(b - duck.yaw())
    if abs(err) > apc.FACE_START:
        sgn, y0 = (1 if err > 0 else -1), duck.yaw()
        while sgn * fh.wrap(duck.yaw() - y0) < abs(err) - apc.FACE_SPRING and duck.t - t0 < 15:
            run({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": sgn * apc.VTH_SPIN, "for_s": apc.CMD_FOR_S,
                 "head": dict(fh.DEFAULT_HEAD)}, 0.2)
        run({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0, "head": dict(fh.DEFAULT_HEAD)}, 1.5)
    while duck.t - t0 < max_s:
        x, y = duck.xy()
        r = math.hypot(ball[0] - x, ball[1] - y)
        if r <= apc.STOP_R:
            break
        err = fh.wrap(math.atan2(ball[1] - y, ball[0] - x) - duck.yaw())
        vth = max(-apc.VTH_ARC, min(apc.VTH_ARC, apc.K_TURN * err))
        run({"mode": "walk", "vx": apc.VX, "vy": 0.0, "vtheta": round(vth, 3), "for_s": apc.CMD_FOR_S,
             "head": dict(fh.DEFAULT_HEAD)}, 0.2)
    run({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0, "head": dict(fh.DEFAULT_HEAD)}, PICK_S)
    x, y = duck.xy()
    return dict(out_s=round(duck.t - t0, 1), ball_r=round(math.hypot(ball[0] - x, ball[1] - y), 3))


def run(dist, bearing_deg, caller=True, max_s=90.0, quiet=True, drift=0.0, trim=0.0, policy="s3", v_scale=1.0):
    duck = Duck((5.0, 5.0), 0.06, 0.02, 7.0, drift, trim)   # the box is far away; nothing looks for it
    if policy == "s3":
        duck.brain = Brain(S3_MODELS, compensation=False)
        duck.brain.yaw_trim = trim
    for _ in range(int(1.0 / TICK)):
        duck.tick()
    duck.send({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0})
    for _ in range(int(2.0 / TICK)):
        duck.tick()
    sx, sy = duck.xy()
    yaw0 = duck.yaw()
    start = dict(t=duck.t, yaw0=yaw0)
    odom = fh.Odometry(v_real=V_SIM[policy] * v_scale)

    def feed():
        st = duck.state()
        odom.update(duck.t, duck.yaw(), duck.raw, walking=st["mode"] == "walk" and st["torque"])
    feed()
    a = yaw0 + math.radians(bearing_deg)
    ball = (sx + dist * math.cos(a), sy + dist * math.sin(a))
    out = outbound(duck, ball, odom, feed)
    ox, oy = duck.xy()
    # odometry's frame is the IMU (trunk) yaw frame with the start spot as origin: the same axes as the world here
    odom_err_out = math.hypot((ox - sx) - odom.x, (oy - sy) - odom.y)
    cb = yaw0 + math.radians(CALLER_DEG)
    crec = dict(t=start["t"] + 1.0, round="sim", bearing=cb, pitch=CALLER_PITCH, range_m=CALLER_R) if caller else None
    start["round"] = "sim" if caller else None   # R21: the look of this round wrote it after the mark
    cx, cy = sx + CALLER_R * math.cos(cb), sy + CALLER_R * math.sin(cb)
    logs = []

    def log(s):
        logs.append(s)
        if not quiet:
            print(s, flush=True)

    def state():
        st = duck.state()
        st["yaw"] = duck.yaw()
        st["ok"] = True
        return st
    ctl = fh.GoHome(odom, start, crec if fh.caller_ok(crec, start, duck.t) else None, state, duck.send,
                    read_cmd=lambda: dict(duck.raw), now=lambda: duck.t, log=log, max_s=max_s,
                    spring=math.radians(SIM_SPRING_DEG))
    trips0 = len(duck.trips)
    while ctl.phase not in ("done", "failed"):
        for _ in range(2):
            duck.tick()
            feed()
        ctl.step()
    for _ in range(int(1.0 / TICK)):
        duck.tick()
        feed()
    ex, ey = duck.xy()
    end_err = math.hypot(ex - sx, ey - sy)
    want = math.atan2(cy - ey, cx - ex) if caller else yaw0
    face_err = math.degrees(fh.wrap(want - duck.yaw()))
    res = ctl.result or {}
    head = (duck.last_cmd or {}).get("head")
    ok = bool(res.get("ok")) and end_err <= ACCEPT_R and abs(face_err) <= ACCEPT_FACE_DEG and duck.fell is None \
        and len(duck.trips) == trips0
    return dict(ok=ok, dist=dist, bearing_deg=bearing_deg, caller=caller, **out,
                odom_err_out_m=round(odom_err_out, 3), end_err_m=round(end_err, 3),
                odom_says_m=res.get("dist_m"), face_err_deg=round(face_err, 1), ctl_face_err_deg=res.get("face_err_deg"),
                head=head, ctl_ok=res.get("ok"), why=res.get("why"), legs=res.get("legs"), home_s=res.get("s"),
                fell_at=duck.fell, trips=duck.trips[trips0:], max_tilt=round(duck.max_tilt, 1)), logs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dist", type=float, default=1.0)
    ap.add_argument("--bearing", type=float, default=0.0, help="deg, ball direction from the start heading (+ left)")
    ap.add_argument("--no-caller", action="store_true")
    ap.add_argument("--suite", action="store_true")
    ap.add_argument("--drift", type=float, default=0.0, help="N m yaw torque while walking (approach_sim's)")
    ap.add_argument("--trim", type=float, default=0.0, help="brain yaw trim, rad/s")
    ap.add_argument("--policy", choices=("s3", "walk61"), default="s3")
    ap.add_argument("--v-scale", type=float, default=1.0, help="odometry speed / true sim speed")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    rows = []
    cases = [(d, b, True) for d, b in SUITE] + [(1.0, 60.0, False)] if a.suite else [(a.dist, a.bearing, not a.no_caller)]
    for d, b, c in cases:
        r, logs = run(d, b, caller=c, quiet=a.suite, drift=a.drift, trim=a.trim, policy=a.policy, v_scale=a.v_scale)
        r["log"] = logs
        rows.append(r)
        print(json.dumps({k: v for k, v in r.items() if k != "log"}), flush=True)
    summary = dict(passed=sum(r["ok"] for r in rows), of=len(rows), drift_nm=a.drift, trim=a.trim, policy=a.policy,
                   v_sim=V_SIM[a.policy], v_scale=a.v_scale)
    print(json.dumps(summary))
    if a.out:
        with open(a.out, "w") as f:
            json.dump(dict(summary=summary, rows=rows), f, indent=1)


if __name__ == "__main__":
    main()
