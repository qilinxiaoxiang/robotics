#!/usr/bin/env python3
"""Tip-point take-off (TIP-POINT-TAKEOFF.md): lean the trunk forward on the hips, put part of the weight on the fans,
straighten the hips slowly, and command the climb when the fans reach vertical or the backward tip starts.

    python3 a7z_tip_takeoff.py --dry-run [--fc-pitch DEG] [--log ROW_SOURCE]   prints the planned hip targets and the
                                       model prediction from the newest brain log row; writes nothing, opens no port
    python3 a7z_tip_takeoff.py --go    on the A7Z only (draft, never run): drives the hips through the brain's control
                                       file and the fans through MAVLink (STABILIZE for the lift share, ALT_HOLD after
                                       lift-off), with the stops listed in TIP-POINT-TAKEOFF.md

Legs: the running brain (walk_wired.py) in stand mode takes joint overrides in model rad from its control file,
{"mode": "stand", "right_hip_pitch": R, "left_hip_pitch": L} (walk_brain.Brain.tick: desired = STAND + overrides, a
1.5 s smoothstep ramp from the present goal, a new ramp only after the last one ends). The file is replaced atomically.
Model numbers: tip_takeoff_statics.py on the flight-pack manifest (tip_takeoff_statics.json, start = the fans-vertical
reference q of 2026-11-24): per 0.01 rad of hip straightening the trunk pitches 0.58 deg nose-up and the COM moves
0.48 mm back (ankle 1.16 mm, knee 0.80 mm for the same pitch); the real foot tips back at COM 6.25 mm ahead of the heel.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw",
         "left_ankle", "left_knee", "left_hip_pitch", "left_hip_roll", "left_hip_yaw",
         "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
HERE = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = "/home/radxa/duck-logs"
CMD_FILE = "/tmp/duck_cmd.json"
# A7Z STAND (pi/stand_pose.py STAND_POSE_20261122: the A7Z copy has no flightpack entry, ~/duck-stand-body absent)
STAND_HIP_R, STAND_HIP_L = 0.4579, -0.4579

# Linear model about the reference pose (tip_takeoff_statics.json, start "logged_q", 1823 g flight-pack manifest).
REF_Q = [-0.4142, -0.023, 0.4264, 0.089, 0.0031, 0.4126, 0.023, -0.4479, -0.0844, -0.0031, 0.3758, 0.2224, -0.0002, 0.0089]
REF_PITCH_DEG, REF_CX_MM = 0.48, 6.96            # model trunk pitch (+ = nose down) and COM ahead of the heel there
PITCH_PER_RAD = -58.0                            # deg per rad of straightening, every path (0.58 deg per 0.01 rad)
CX_PER_RAD = {"hip": -48.0, "ankle": -116.0, "knee": -80.0}  # mm per rad of straightening
BACK_TIP_MM, FRONT_TIP_MM = 6.25, 28.5           # real tip limits in model-COM terms (check.json, sweeps 2026-11-23)
# Equal thrust on the four fans acts along a line that meets the floor xT; from the statics on all three paths
# (pitch -11 to +12 deg, within 1 mm): cx - xT = 2.5 x pitch - 1.9 mm (thrust 1.9 mm ahead of the COM at a level
# trunk). Centre of pressure with lift share L: cop = cx + L (cx - xT) / (1 - L).
THRUST_A, THRUST_B = 2.5, -1.9

PRE_LEAN = 0.0           # Shawn 2026-11-24: start every run from the fixed stand pose (was 0.10 forward first) (FLIGHTPACK_POSE in pi/stand_pose.py): model cx 11.8 mm, pitch +6.2
STEP, STEP_S = 0.01, 1.5  # rad per override and seconds between overrides (= the brain's ramp): 0.38 deg/s
D_MAX = 0.30             # hip straightening limit; lean-back try 10 needed +0.22 from FC -18 to reach level
D_END_MM = 1.5           # and never more than one step past where the predicted CoP crosses the back tip by 1.5 mm
L_SAFETY, L_CAP, L0 = 0.8, 0.0, 0.0  # tip try 1 (2026-11-24): lift 0.35 at the -7.7 deg stand tipped it forward at 26 % throttle; no lift until the trigger  # lift share = min(L_CAP, L_SAFETY x band); L0 at the pre-lean pose
HOVER_PCT = 52.0         # observed hover throttle 51-54 % (MOT_THST_HOVER 0.52, hover try 6): L ~ thr / HOVER_PCT
TRIG_PITCH = -1.0        # FC pitch (+ = nose up) at which the fans count as vertical (reference read +0.9)
TRIG_RATE, TRIG_N = 8.0, 2   # nose-up deg/s for this many consecutive 50 Hz samples = the backward tip has started
LEAD_MM = 1.0            # also fire when the live-q model COM comes within this of the back tip
ABORT_FWD_DEG, ABORT_ROLL_DEG, OFFSET_DRIFT_DEG, T_LIMIT = 4.0, 8.0, 3.0, 90.0  # up to 30 steps of 1.5 s
STABILIZE, ALT_HOLD = 0, 2


def mean_d(q, ref):
    """Straightening (rad) per path from joint angles, pi/stand_pose.py conventions (right side minus, left plus)."""
    r = {n: v for n, v in zip(NAMES, q)}
    f = {n: v for n, v in zip(NAMES, ref)}
    return {"hip": ((f["right_hip_pitch"] - r["right_hip_pitch"]) + (r["left_hip_pitch"] - f["left_hip_pitch"])) / 2,
            "ankle": ((f["right_ankle"] - r["right_ankle"]) + (r["left_ankle"] - f["left_ankle"])) / 2,
            "knee": ((r["right_knee"] - f["right_knee"]) + (f["left_knee"] - r["left_knee"])) / 2}


def predict(q):
    d = mean_d(q, REF_Q)
    pitch = REF_PITCH_DEG + PITCH_PER_RAD * sum(d.values())
    cx = REF_CX_MM + sum(CX_PER_RAD[k] * v for k, v in d.items())
    return pitch, cx


def cop(pitch, cx, L):
    """Centre of pressure, mm ahead of the heel, with equal thrust L x weight (open loop: no FC differential)."""
    return cx + L * (THRUST_A * pitch + THRUST_B) / (1.0 - L)


def band(pitch, cx):
    """Largest lift share whose CoP stays on the foot (BACK_TIP_MM..FRONT_TIP_MM); 0 when the COM is already off it."""
    k = THRUST_A * pitch + THRUST_B
    if k > 0:   # thrust behind the COM: lift pushes the CoP toward the toe
        room = FRONT_TIP_MM - cx
        return max(0.0, room / (room + k))
    room = cx - BACK_TIP_MM  # thrust ahead of the COM: lift pushes the CoP toward the heel
    return max(0.0, room / (room - k)) if k < 0 else 0.95


def imu_pitch(gb):
    """duck_posture.py sign: + = nose down (gb x > 0 leans forward)."""
    return math.degrees(math.atan2(gb[0], -gb[2]))


def newest_row(src=None):
    if src and os.path.isfile(src):
        lines = open(src).read().splitlines()
    elif os.path.isdir(LOG_DIR):
        f = sorted((p for p in os.listdir(LOG_DIR) if p.startswith("duck_wired_log_") and "meta" not in p),
                   key=lambda p: os.path.getmtime(os.path.join(LOG_DIR, p)))[-1]
        lines = tail(os.path.join(LOG_DIR, f), 4)
    else:  # on the Mac: one row over ssh, never a parse on the A7Z
        cmd = "f=$(ls -t %s/duck_wired_log_*.jsonl | grep -v meta | head -1); tail -n 3 \"$f\"" % LOG_DIR
        lines = subprocess.run(["ssh", "-o", "ConnectTimeout=8", "a7z", cmd], capture_output=True, text=True,
                               timeout=30).stdout.splitlines()
    for ln in reversed(lines):
        try:
            r = json.loads(ln)
            if r.get("q"):
                return r
        except ValueError:
            continue
    raise SystemExit("no brain log row with q")


def tail(path, n):
    with open(path, "rb") as fh:
        fh.seek(0, 2)
        size = fh.tell()
        fh.seek(max(0, size - 4096 * n))
        return fh.read().decode(errors="replace").splitlines()[-n:]


def hip_goals(d):
    """Hip goals for straightening d (rad) from STAND; d < 0 leans forward."""
    return round(STAND_HIP_R - d, 4), round(STAND_HIP_L + d, 4)


def plan(row, fc_pitch):
    """(d, R, L, model pitch, FC pitch predicted, cx, lift share) per override, from the row's sag."""
    q = row["q"]
    pitch_now, cx_now = predict(q)
    offset = None if fc_pitch is None else fc_pitch + pitch_now  # FC pitch = -model pitch + offset
    over = row.get("cmd") or {}
    d_now = ((STAND_HIP_R - float(over.get("right_hip_pitch", STAND_HIP_R))) +
             (float(over.get("left_hip_pitch", STAND_HIP_L)) - STAND_HIP_L)) / 2  # hip override in force now
    out = []
    d = -PRE_LEAN
    while d <= D_MAX + 1e-9:
        q2 = list(q)  # the row's joints with the hip goal change applied; the sag of the row is kept
        q2[2], q2[7] = q[2] - (d - d_now), q[7] + (d - d_now)
        p, cx = predict(q2)
        R, Lg = hip_goals(d)
        lift = min(L_CAP, L_SAFETY * band(p, cx))
        out.append((round(d, 3), R, Lg, p, None if offset is None else -p + offset, cx, lift))
        if cop(p, cx, lift) < BACK_TIP_MM - D_END_MM:
            break  # the plan ends D_END_MM past the predicted tip point; --go never commands a step beyond it
        d = round(d + STEP, 4)
    return pitch_now, cx_now, offset, out


def dry_run(a):
    row = newest_row(a.log)
    age = time.time() - row.get("t", 0)
    pitch_now, cx_now, offset, steps = plan(row, a.fc_pitch)
    print(f"row: mode {row.get('mode')} torque {row.get('torque')} kp {row.get('kp')} cmd {row.get('cmd')} age {age:.1f} s")
    print(f"now: model trunk pitch {pitch_now:+.1f} deg (nose down +), IMU pitch {imu_pitch(row['gb']):+.1f} "
          f"(duck_posture sign), model COM {cx_now:.1f} mm ahead of the heel (back tip {BACK_TIP_MM})")
    if offset is None:
        print("FC pitch not given: FC column assumes the pack square on the trunk (offset +1.4 deg, the 2026-11-24 "
              "fans-vertical reference); with the try-3 mounting (FC -9.8 at a level trunk) subtract about 10 deg")
        offset = 1.4 + 0.0
        steps = [(d, R, Lg, p, -p + offset, cx, lift) for d, R, Lg, p, _, cx, lift in steps]
    else:
        print(f"pack offset FC + model pitch = {offset:+.1f} deg (reference +1.4; try 3 about -9.8)")
    print(f"sequence: hips to d {-PRE_LEAN:+.2f} (pre-lean), arm STABILIZE, lift to L {L0}, then +{STEP} rad every "
          f"{STEP_S} s; fire at FC pitch >= {TRIG_PITCH}, nose-up rate > {TRIG_RATE} deg/s x{TRIG_N}, or model CoP <= "
          f"{BACK_TIP_MM + LEAD_MM} mm")
    print("   d rad  right_hip  left_hip  model pitch  FC pitch   COM mm  lift L  CoP mm  thr %  note")
    fired = None
    for i, (d, R, Lg, p, fcp, cx, lift) in enumerate(steps):
        note = []
        c = cop(p, cx, lift)
        if i == 0:
            note.append("pre-lean, then arm + lift")
        if fired is None and (fcp >= TRIG_PITCH or c <= BACK_TIP_MM + LEAD_MM):
            note.append("TRIGGER (fans vertical)" if fcp >= TRIG_PITCH else "TRIGGER (tip lead)")
            fired = (i, d)
        if c < BACK_TIP_MM:
            note.append("past back tip")
        print(f"  {d:+.3f}   {R:.4f}   {Lg:.4f}    {p:+6.2f}     {fcp:+6.2f}   {cx:6.2f}   {lift:.2f}   {c:5.1f}  "
              f"{lift * HOVER_PCT:4.1f}  {'; '.join(note)}")
    if fired:
        print(f"predicted trigger at d {fired[1]:+.3f}, {fired[0] * STEP_S:.0f} s after the straightening starts.")
    else:
        print("no trigger inside the plan: --go would stop at its end, disarm and hold the legs.")
    print("Nothing written, no port opened.")


def write_cmd(cmd):
    tmp = CMD_FILE + ".tip.tmp"
    with open(tmp, "w") as fh:
        json.dump(cmd, fh)
    os.replace(tmp, CMD_FILE)


def go(a):
    """Draft, never run (2026-11-24). Needs the A7Z, the brain in stand mode, a person's hand at the battery box."""
    if not os.path.isdir(LOG_DIR):
        raise SystemExit("--go runs on the A7Z only")
    sys.path.insert(0, os.path.expanduser("~"))
    import a7z_fc_hover as HV  # Hover class: link, heartbeat, rc(thr, lean), cmd, disarm (file left untouched)
    row = newest_row()
    if row.get("mode") != "stand" or not row.get("torque") or time.time() - row["t"] > 0.5:
        raise SystemExit("brain must be in stand mode, torque on, log fresh")
    h = HV.Hover()
    for mid, us in ((30, 20000), (36, 50000), (132, 50000), (1, 250000), (74, 50000)):
        h.k.command(511, mid, us)
    h.pump(2.0)
    s = h.st
    if time.time() - s.get("hb", 0) > 1.5 or time.time() - s.get("dist_t", 0) > 1.0:
        raise SystemExit("no FC heartbeat or rangefinder")
    h.base, h.angle_max = s["dist"], h.param("ANGLE_MAX")
    h.rcp = {ch: (h.param(f"RC{ch}_MIN"), h.param(f"RC{ch}_MAX"), bool(h.param(f"RC{ch}_REVERSED"))) for ch in (1, 2)}
    if s.get("volt", 0) < 15.2 or abs(s.get("roll", 99)) > 5:
        raise SystemExit("battery under 15.2 V or roll over 5 deg")
    offset0 = s["pitch"] + imu_pitch(row["gb"])  # FC (+ nose up) plus IMU (+ nose down): the pack's mounting angle
    d_end = plan(row, s["pitch"])[3][-1][0]
    print(f"start: FC pitch {s['pitch']:+.1f}, IMU {imu_pitch(row['gb']):+.1f}, pack offset {offset0:+.1f}", flush=True)
    d = -PRE_LEAN
    R, Lg = hip_goals(d)
    write_cmd({"mode": "stand", "right_hip_pitch": R, "left_hip_pitch": Lg})
    h.pump(2.5)
    fc_start = h.st["pitch"]
    if PRE_LEAN > 0 and not (-8.0 <= fc_start - s["pitch"] <= -3.0):
        raise SystemExit(f"pre-lean moved FC pitch {fc_start - s['pitch']:+.1f} deg, expected about -5.7: legs not following")
    lean = lambda: (h.st.get("roll", 0.0), h.st.get("pitch", 0.0))  # target = present attitude: no fight on the feet
    h.rc(1100, lean())
    if h.cmd(176, 1, STABILIZE) != 0:
        raise SystemExit("FC refused STABILIZE")
    # tip try 4: armed at the start, the FC auto-disarmed after DISARM_DELAY (10 s) at minimum throttle while the hips
    # straightened for 15 s, so the take-off punch spun nothing. Arm late: once the trunk is within ARM_PITCH of level.
    # tip try 7: armed late (at -1.6) the punch 2 s later left the motors at 1000 although the FC was armed; tries 3-4,
    # armed at the start, spun them. Arm at the start again, with DISARM_DELAY 0 on the FC so the straightening is not cut
    ARM_PITCH, armed_once, rearmed, p_step = -90.0, False, False, None
    thr, t0, t_step, nose_up, reason, fired, prev = 1100, time.time(), None, 0, None, None, None
    try:
        while True:
            h.pump(0.02)
            s, now = h.st, time.time()
            r = newest_row()
            p_model, cx = predict(r["q"])
            want = min(L0, L_SAFETY * band(p_model, cx)) if t_step is None else min(L_CAP, L_SAFETY * band(p_model, cx))
            L_now = s.get("thr", 0) / HOVER_PCT
            thr += 5 if s.get("thr", 0) < want * HOVER_PCT else -5
            thr = max(1100, min(1500, thr))
            h.rc(thr, lean())
            # pitch rate from successive ATTITUDE samples (Hover.pump keeps pitch, not pitchspeed), 50 Hz stream
            ps = None if prev is None or now - prev[0] < 1e-3 else (s["pitch"] - prev[1]) / (now - prev[0])
            prev = (now, s["pitch"])
            nose_up = nose_up + 1 if ps is not None and ps > TRIG_RATE else 0
            # tip try 2: with the fans idle the first hip step let the ankles give 0.02-0.03 rad and the trunk settled
            # 3.5 deg further forward, then stood still (gb steady 15 s); only a lifting fan can tip it over the toes,
            # so the tight forward limit applies only under lift
            fwd_lim = ABORT_FWD_DEG if s.get("thr", 0) > 5 else 15.0
            if not armed_once and s["pitch"] >= ARM_PITCH:
                h.rc(1100, lean())
                if h.cmd(400, 1) != 0:
                    reason = "FC refused to arm"
                    break
                t_arm = time.time()
                while not h.st.get("armed") and time.time() - t_arm < 1.5:  # tip try 5: the heartbeat lags the ack
                    h.rc(1100, lean())
                    h.pump(0.05)
                if not h.st.get("armed"):
                    reason = "FC acknowledged the arm but never reported armed"
                    break
                # tip try 7: armed, the trigger 0.2 s later spun nothing: ArduCopter holds the motors shut down for
                # ARMING_DELAY (2 s) after arming. Wait until the fans really idle before any hip step.
                while max(h.st.get("mot", (1000,))) < 1050 and time.time() - t_arm < 4.0:
                    h.rc(1100, lean())
                    h.pump(0.05)
                if max(h.st.get("mot", (1000,))) < 1050:
                    reason = "armed but the fans never started idling"
                    break
                armed_once = True
                print(f"armed and idling at FC pitch {s['pitch']:+.1f}, motors {h.st.get('mot')}", flush=True)
                continue
            if armed_once and not s.get("armed"):
                if rearmed:
                    reason = "FC disarmed itself before the trigger"
                    break
                rearmed, armed_once = True, False   # one re-arm: the next pass through the arm branch above
                print("FC auto-disarmed before the trigger: arming again", flush=True)
                continue
            if s["pitch"] < fc_start - fwd_lim:
                reason = "tipping forward"
            elif abs(s.get("roll", 0)) > ABORT_ROLL_DEG:
                reason = "roll"
            elif abs(s["pitch"] + imu_pitch(r["gb"]) - offset0) > OFFSET_DRIFT_DEG:
                reason = "pack moved on the trunk"
            elif r.get("mode") != "stand" or now - r["t"] > 1.5:  # tip try 10: one SD-card log stall over 0.5 s
                reason = "brain left stand or log stale"
            elif now - s["hb"] > 1.0 or now - s["dist_t"] > 1.0:
                reason = "FC heartbeat or rangefinder lost"
            elif now - t0 > T_LIMIT:
                reason = "time limit"
            if reason:
                break
            if t_step is None and s.get("thr", 0) >= L0 * HOVER_PCT * 0.95:
                t_step = now  # lift share reached: start straightening
            if t_step is not None:
                if s["pitch"] >= TRIG_PITCH:
                    fired = "fans vertical"
                elif nose_up >= TRIG_N and s["pitch"] >= -4.0:  # tip try 3: a leg bounce at -12.8 fired the rate trigger alone
                    fired = "backward tip started"
                elif cop(p_model, cx, min(L_now, 0.9)) <= BACK_TIP_MM + LEAD_MM and s["pitch"] >= -4.0:
                    fired = "tip lead (model CoP)"
                if fired:
                    break
                if now - t_step >= STEP_S:
                    if d + STEP > D_MAX + 1e-9:  # the model end point (d_end) stopped short of the real level pose
                        reason = "end of the plan without a trigger"
                        break
                    # tip try 6: the legs sag about 50 ticks under the pack and the first ~0.06 rad of command moved
                    # nothing (low current, static friction). While a step turns the trunk under 0.3 deg, step 0.02.
                    big = p_step is not None and s["pitch"] - p_step < 0.3
                    p_step = s["pitch"]
                    d = round(d + (2 * STEP if big else STEP), 4)
                    R, Lg = hip_goals(d)
                    write_cmd({"mode": "stand", "right_hip_pitch": R, "left_hip_pitch": Lg})
                    t_step = now
            print(f"d {d:+.3f} FC pitch {s['pitch']:+5.1f} rate {ps if ps is not None else 0:+5.1f} model cx {cx:5.1f} "
                  f"L want {want:.2f} thr {s.get('thr', 0)} % armed {s.get('armed')} mot {s.get('mot', ())}", flush=True)
        if fired and not armed_once:
            reason = "trigger before arming"
        elif fired:
            print(f"TAKE-OFF: {fired} at d {d:+.3f}, FC pitch {h.st['pitch']:+.1f}", flush=True)
            climb(h, HV)
    except KeyboardInterrupt:
        reason = "Ctrl-C"
    if reason:
        print(f"STOP: {reason}", flush=True)
    h.disarm(force=bool(reason))
    print("legs hold their last goals; send {\"mode\": \"stand\"} only with the duck held", flush=True)


def climb(h, HV):
    """Stabilize punch until the rangefinder reads +2 cm (0.6 s at most), then ALT_HOLD hold 3 s and land, as
    a7z_fc_hover.py does after lift-off."""
    # tip try 11: straightening the hips raised the rangefinder 2 cm, so "+2 cm" was met before the punch and ALT_HOLD
    # held the feet on the ground while the duck fell back. Measure lift from the height at the trigger.
    h.base = h.st.get("dist", h.base)
    t = time.time()
    while time.time() - t < 0.6 and h.st.get("dist", h.base) - h.base < 2:
        h.rc(1650, (0.0, 0.0))
        h.pump(0.02)
    h.rc(1500, (0.0, 0.0))
    h.cmd(176, 1, ALT_HOLD)
    t, phase = time.time(), "hold"
    while True:
        # tip try 8: 1420 sits inside the FC's THR_DZ 100 band (1400-1600 = hold height), so 'descend' kept climbing to 41 cm
        h.rc(1500 if phase == "hold" else 1300, (0.0, 0.0))
        h.pump(0.1)
        h.line(phase)
        s, hgt = h.st, h.st.get("dist", h.base) - h.base
        if max(abs(s.get("roll", 0)), abs(s.get("pitch", 0))) > HV.TILT_MAX or hgt > 60 or \
                abs(s.get("yawspeed", 0)) > HV.YAW_MAX:
            raise KeyboardInterrupt  # forced disarm by the caller
        if phase == "hold" and hgt > 35:  # Shawn 11-24: table height, up to ~50 cm is fine; cut at 60  # tip try 8 still rose 25 cm in hold after the punch
            # tip try 3 shot to +31 cm and was cut in the air at 25: descend under power instead, cut only at 40
            phase, t = "descend", time.time()
        if phase == "hold" and time.time() - t > 3.0:
            phase, t = "descend", time.time()
        if phase == "descend" and hgt <= 1 and time.time() - t > 1.5:
            return


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--go", action="store_true")
    ap.add_argument("--fc-pitch", type=float, help="FC pitch now (a7z_fc_param.py attitude), deg, + = nose up")
    ap.add_argument("--log", help="a copied log slice instead of the newest A7Z log")
    a = ap.parse_args()
    if a.go and not a.dry_run:
        go(a)
    else:
        dry_run(a)


if __name__ == "__main__":
    main()
