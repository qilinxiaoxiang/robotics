"""The MicroDuck standing pose, model rad: the one source for stand.py (Pi) and walk_brain.py / walk_wired.py (Mac).

Change the stand pose here only; both programs import it.
"""
NEUTRAL_POSE = {"right_hip_yaw": 0.0, "right_hip_roll": 0.0873, "right_hip_pitch": 0.4579, "right_knee": 0.0049,
                "right_ankle": -0.4530, "left_hip_yaw": 0.0, "left_hip_roll": -0.0873, "left_hip_pitch": -0.4579,
                "left_knee": -0.0049, "left_ankle": 0.4530, "neck_pitch": 0.3491, "head_pitch": 0.3491,
                "head_yaw": 0.0, "head_roll": 0.0}
# The stand pose is the first frame of the walk and stand policies (their default_joint_pos, equal to NEUTRAL_POSE):
# walking starts from exactly the pose the policy was trained to start from. 2026-10-15 a stand taken from stand61's
# balancing joint readings put the first walk observation off the trained start and the first step fell.
STAND_POSE = dict(NEUTRAL_POSE)
# 2026-10-26, A7Z on the roof saddle (D-022): entering the open-loop stand from stand61 the robot leaned back to 10 deg in
# 2 s while the neck went back from stand61's -0.03 to NEUTRAL's 0.35 (telemetry, Mac mini bridge history). The neck
# alone is brought forward: legs stay at NEUTRAL, so stand61 takes over walking from them as before. In the as-built sim
# (cmu plugged manifest, COM calibrated to the robot's fall: NEUTRAL falls back at 2.5 s with the COM 3 mm further back
# than the model) neck 0.25 holds over COM offsets -1 to -4 mm, 0.1 m/s pushes both ways and friction 0.4, rests at
# 1.4 deg, and stand61 takes over at max action 0.27 rad (guide/firmware/mac/stand-saddle-20261026/).
# 2026-11-21, charger pack back on (V1.35 saddle, working loose): at neck 0.25 the robot leaned about 8 deg forward in the open-loop
# stand (brain log stage1121-135557, gravity x +0.13..+0.22) and tipped forward. Neck 0.35 and 0.50 gained only about
# 1 deg and the neck then pressed on the saddle (Shawn: "脖子已经顶到saddle了 不要调脖子了 甚至要往前一点 先调脚踝"),
# so the neck stays at 0.25 and both ankles tilt the whole body back by ANKLE_BACK rad (right ankle more negative, left
# mirrored), tuned on the robot from the stand gravity reading: 0.060 for the charger pack.
# 2026-11-22, new battery backpack (2S 3000 mAh, 177.5 g behind the hips; Shawn: "那你调一下fix stand呗"): 0.060 tips
# backward at 0.7 s in the sim. ANKLE_BACK -0.045 (the body tilts forward 2.6 deg against NEUTRAL) is the centre of
# the widest standing band in the as-built sim (cmu battery-v2m5-20261121, robot set down in the pose): it stands over
# COM offsets 0 to +2 mm (lean 0.7 to 7 deg), at friction 0.4, under 0.1 m/s forward and 0.05 m/s backward pushes;
# a 0.1 m/s backward push tips every pose tried. The COM offset +1 mm is where the sim reproduces the 650 mAh pack's
# stand at ankle 0 on 11-02/11-04 (gravity x -0.01..-0.11). On the robot from the day the new backpack is fitted;
# until then the A7Z keeps 0.060 (guide/firmware/mac/stand-ankle-20261122/).
ANKLE_BACK = -0.045
STAND_POSE["neck_pitch"] = 0.25
STAND_POSE["right_ankle"] = NEUTRAL_POSE["right_ankle"] - ANKLE_BACK
STAND_POSE["left_ankle"] = NEUTRAL_POSE["left_ankle"] + ANKLE_BACK
STAND_POSE_20261122 = dict(STAND_POSE)  # rollback: the pose and the 2.0 s all-joint ramp at KP 400 used until 2026-11-24
STAND_LEG_RAMP_S, STAND_HEAD_RAMP_S, STAND_LEG_KP = 2.0, 2.0, 400  # the 2026-11-22 entry, for rollback below

# 2026-11-24, 918 g robot with the 3000 mAh backpack (Shawn: "并行写一个新的fixed stand"; the fixed stand tipped forward
# four times on the night of 11-23/24). guide/firmware/mac/stand-fixed-20261124/README.md has the numbers. Statics: the
# real foot tips back at COM 6.25 mm and forward at 28.5 mm ahead of the heel (tip sweeps 11-23); this pose's goal puts
# the COM at 10.2 mm and the robot, whose loaded knees and ankles give way 1.5-2.5 deg at KP 400, settles at 17.8 mm
# (stand log 23:54:40), the middle of that band. So the pose stays. Two of the four falls were stumbles already under way
# when the brain switched to stand; the other two were transients of the entry: at 00:35:43 the robot was set down with
# its COM at 20 mm and torque-on sag carried it to 27 mm in 0.35 s while the 2.0 s ramp had moved the legs under 10 %
# of the way, and at 00:29:47 the legs drifted forward during a 2 s ramp out of walk. The legs now ramp in 0.6 s (head
# and neck keep 2.0 s): in the as-built sim with the measured-foot contact layers (box1 and sole1, both match the real
# tip limits) the 00:35:43 entry falls forward at 0.8-0.9 s with the old ramp, as the robot did, and holds with the new
# one (peak COM 24.1 and 25.6 mm against 26.5 and 27.2); the safe 23:54:37 entry is unchanged.
STAND_LEG_RAMP_S, STAND_HEAD_RAMP_S, STAND_LEG_KP = 0.6, 2.0, 400

# Per body. STAND_BODY is read from MICRODUCK_STAND_BODY or the file ~/duck-stand-body (one word: battery or
# flightpack); a missing file or an unknown word gives "battery". The brain reads it once at start: write the file
# (echo flightpack > ~/duck-stand-body) before starting the brain with the pack on, delete it when the pack comes off.
STAND_POSES = {"battery": (dict(STAND_POSE_20261122), 400)}
# Flight pack on (flightpack-v1-w918-20261124, 1823 g): the old pose puts the COM 6.0 mm ahead of the heel, at the
# backward tip limit, and the hips carry about 150 mN m per leg (51 without the pack), about 10 deg of droop at KP 400.
# In the sim every pose tried at KP 400 falls within 0.3-4.7 s (old pose 20 of 20 on each foot layer), so the flight pack
# needs a stiffer leg gain and the trunk leaned over the hips: hip pitch 0.10 rad forward (COM 10.9 mm), legs KP 1600.
# Sim: 0 of 9 falls on box1 and 1 of 9 on sole1 (set down in the pose, set down 9 mm forward, the 00:35:43 pose; pushes
# +-0.05 m/s); KP 1200 gives 1 and 2 of 9. KP 1600 on the leg servos has never run on the robot: try it held.
FLIGHTPACK_POSE = dict(STAND_POSE_20261122)
FLIGHTPACK_POSE["right_hip_pitch"] = NEUTRAL_POSE["right_hip_pitch"] + 0.10
FLIGHTPACK_POSE["left_hip_pitch"] = NEUTRAL_POSE["left_hip_pitch"] - 0.10
STAND_POSES["flightpack"] = (FLIGHTPACK_POSE, 1600)


def _stand_body():
    import os
    try:
        name = os.environ.get("MICRODUCK_STAND_BODY")
        if not name:
            with open(os.path.expanduser("~/duck-stand-body")) as f:
                name = f.read().strip()
    except OSError:
        name = ""
    return name if name in STAND_POSES else "battery"


STAND_BODY = _stand_body()
STAND_POSE, STAND_LEG_KP = dict(STAND_POSES[STAND_BODY][0]), STAND_POSES[STAND_BODY][1]
