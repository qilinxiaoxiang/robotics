"""Incentive audit of the walk-teleop task (no simulator): reward per second of held behaviour, new task against
Michael's walk-step task, from the reward formulas and weights alone.

Sources (microduck_rl worktree microduck_rl-walkstep, branch walk-supplement):
- weights: cmu_walk_step_env_cfg.py 55-64, 70-72, 106-111; cmu_walk_teleop_env_cfg.py (REF_PER_CMD, REF_LEASH_M,
  HEADING_LEASH, IDLE_STEP_WEIGHT); the inherited velocity terms as the built RCSNR13 cfg prints them (2026-11-24:
  pose 1.0, upright 1.0, air_time 3.0 window 0.125-0.300 s gated on |cmd| > 0.01, action_rate_l2 -1.0, foot_clearance
  -2.0, foot_swing_height -0.25, foot_slip -0.1, body_ang_vel -0.05, angular_momentum -0.02).
- formulas: mdp.py step_ref_position (exp(-|e|^2/std^2)), step_ref_position_l1 (|ex|+|ey| capped 0.15),
  step_ref_heading, step_burst_progress / step_teleop_progress (speed / reference speed, clipped +-1),
  step_settled_speed (-8 per m/s, capped 0.2; his also during pulses), step_idle_stepping (feet in the air), mjlab
  feet_air_time. mjlab multiplies each weight by dt, so reward per second = weight x mean term value.
- behaviour numbers: robot_test_evening.txt (stepping in place 1.5-2.1 swings/s/foot, 13-22 jumps/s before the falls)
  and the reference ratio 0.10 m/s per 0.25 m/s (walk61 covers about 10 cm per 1 s burst).

What is ASSUMED (no run): steady state after the leash is reached, a 1.5 cm sway error while tracking, swing 0.25 s
long, air fraction 0.2 s per swing, walking pose 0.7 against standing 0.95, foot terms -0.2/s while walking, walking
jitter 5 jumps/s of 0.6 rad. Terms that pay standing and walking alike (upright, head, body pose) are left out.
Run: ~/.venvs/microduck-dyn/bin/python teleop_audit.py > teleop_audit.txt
"""
import math

# weights
POS_W, POS_STD, POS_L1_W, POS_L1_MAX = 6.0, 0.025, -6.0, 0.15
HEAD_W, HEAD_STD = 1.0, 0.2
SETTLE_W, SETTLE_MAX = -8.0, 0.2
PROG_W = 8.0
AIR_W, AIR_MIN, AIR_MAX = 3.0, 0.125, 0.300
POSE_W = 1.0
ACT_RATE_W, ACT_ACC_W, STEP_OVER_W, STEP_OVER_LIM = -1.0, -0.3, -10.0, 0.3
IDLE_W = -3.0                       # cmu_walk_teleop_env_cfg.IDLE_STEP_WEIGHT
REF_SPEED, REF_PER_CMD, LEASH, HEADING_LEASH = 0.10, 0.4, 0.08, 0.3

# assumed behaviour
SWAY = 0.015                        # m, position error while tracking the reference
SWING_S, SWINGS_PER_S = 0.25, 2.0   # walking gait, per foot
POSE_WALK, POSE_STAND, POSE_STEP_IN_PLACE = 0.70, 0.95, 0.55
FOOT_TERMS_WALK = -0.2


def jitter(jumps_per_s, size=0.6, smooth=0.017):
    """action_rate + action_acc + leg_step_over per second: `smooth` is a walking stride's ||da||^2 per tick
    (0.3 rad at 2 Hz on ~6 joints); each jump adds size^2 to action_rate, ~4 size^2 to action_acc and
    (size - 0.3)^2 to step_over on its tick."""
    per_tick = jumps_per_s / 50.0
    return (ACT_RATE_W * (smooth + per_tick * size**2) + ACT_ACC_W * (smooth + per_tick * 4 * size**2)
            + STEP_OVER_W * per_tick * max(size - STEP_OVER_LIM, 0.0) ** 2)


def air_time(swings_per_s, swing_s, gated_on=True):
    """Feet with air time inside the window, averaged: per swing the window holds min(swing, max) - min."""
    in_window = max(min(swing_s, AIR_MAX) - AIR_MIN, 0.0)
    return AIR_W * 2 * swings_per_s * in_window * (1.0 if gated_on else 0.0)


def pos_terms(err):
    e = min(err, POS_L1_MAX)
    return {"step_position": POS_W * math.exp(-err**2 / POS_STD**2), "step_position_l1": POS_L1_W * e}


def show(name, terms):
    total = sum(terms.values())
    body = ", ".join(f"{k} {v:+.2f}" for k, v in terms.items() if abs(v) > 0.005)
    print(f"  {name:44s} {total:+6.2f}/s   [{body}]")
    return total


def scenario(title, rows):
    print(title)
    out = {k: show(k, v) for k, v in rows.items()}
    return out


walk_common = lambda: {"pose": POSE_W * POSE_WALK, "air_time": air_time(SWINGS_PER_S, SWING_S),  # noqa: E731
                       "foot_terms": FOOT_TERMS_WALK, "jitter": jitter(5)}
stand_common = lambda: {"pose": POSE_W * POSE_STAND, "jitter": jitter(0, smooth=0.0)}  # noqa: E731

print("Reward per second of held behaviour (steady state; + pays, - costs). Terms equal for both behaviours omitted.\n")

# (a)-(c): a held back -0.3 pulse. New: reference -0.12 m/s, leashed at 0.08 m. His: +0.10 m/s, error grows to the cap.
v_back = REF_PER_CMD * 0.3
r = {}
r["a_new"], r["b_new"], r["c_new"] = scenario("(a)-(c) command back -0.3, NEW task (reference -0.12 m/s, leash 0.08 m):", {
    "(a) stand still": {**pos_terms(LEASH), "step_heading": HEAD_W, **stand_common()},
    "(b) walk back at the reference (-0.12)": {**pos_terms(SWAY), "step_heading": HEAD_W * math.exp(-0.05**2 / HEAD_STD**2),
                                               "step_progress": PROG_W * 1.0, **walk_common()},
    "(c) walk forward at 0.12": {**pos_terms(LEASH), "step_heading": HEAD_W * math.exp(-0.05**2 / HEAD_STD**2),
                                 "step_progress": PROG_W * -1.0, **walk_common()},
}).values()
r["a_old"], r["b_old"], r["c_old"] = scenario("(a)-(c) same command, HIS task (reference +0.10 m/s whatever the command):", {
    "(a) stand still": {**pos_terms(1.0), "step_heading": HEAD_W, **stand_common()},
    "(b) walk back at 0.12": {**pos_terms(1.0), "step_heading": HEAD_W * math.exp(-0.05**2 / HEAD_STD**2),
                              "step_progress": PROG_W * -1.0, "step_settled_speed": SETTLE_W * 0.12, **walk_common()},
    "(c) walk forward at 0.12": {**pos_terms(SWAY), "step_heading": HEAD_W * math.exp(-0.05**2 / HEAD_STD**2),
                                 "step_progress": PROG_W * 1.0, "step_settled_speed": SETTLE_W * 0.12, **walk_common()},
}).values()

print("\n(b') NEW task, back -0.3, the policy reaches only part of the reference speed (robot: about a tenth):")
for frac in (0.1, 0.25, 0.5):
    lag_err = LEASH          # a slow robot sits on the leash
    show(f"walk back at {frac:.2f} x 0.12 m/s", {**pos_terms(lag_err), "step_heading": HEAD_W,
                                                "step_progress": PROG_W * frac, **walk_common()})

# (d) zero command, more than 1 s after a release
air_in_place = 2 * 2.1 * 0.2     # feet in the air on average: 2.1 swings/s/foot of 0.2 s (evening falls)
r["d_step_new"], r["d_stand_new"] = scenario("\n(d) zero command, 1 s or more after a release, NEW task:", {
    "stepping in place (2.1 swings/s/foot, trunk 0.03 m/s)": {
        "step_idle_stepping": IDLE_W * air_in_place, "step_settled_speed": SETTLE_W * 0.03,
        "pose": POSE_W * POSE_STEP_IN_PLACE, "air_time (gated off)": air_time(2.1, 0.2, gated_on=False),
        "jitter (15 jumps/s)": jitter(15)},
    "standing still": {"pose": POSE_W * POSE_STAND, "jitter": jitter(0, smooth=0.0)},
}).values()
r["d_step_old"], r["d_smooth_old"], r["d_stand_old"] = scenario("(d) same, HIS task (no idle-stepping term):", {
    "stepping in place": {"step_settled_speed": SETTLE_W * 0.03, "pose": POSE_W * POSE_STEP_IN_PLACE,
                          "jitter (15 jumps/s)": jitter(15)},
    "stepping in place, smooth (no jumps)": {"step_settled_speed": SETTLE_W * 0.03, "pose": POSE_W * POSE_STEP_IN_PLACE,
                                             "jitter": jitter(0)},
    "standing still": {"pose": POSE_W * POSE_STAND, "jitter": jitter(0, smooth=0.0)},
}).values()

# (e) forward 0.25
r["e_stand_new"], r["e_walk_new"] = scenario("\n(e) command forward 0.25, NEW task (reference +0.10 m/s):", {
    "stand still": {**pos_terms(LEASH), "step_heading": HEAD_W, **stand_common()},
    "walk at the reference (0.10)": {**pos_terms(SWAY), "step_heading": HEAD_W * math.exp(-0.05**2 / HEAD_STD**2),
                                     "step_progress": PROG_W, **walk_common()},
}).values()
r["e_stand_old"], r["e_walk_old"] = scenario("(e) same, HIS task:", {
    "stand still": {**pos_terms(1.0), "step_heading": HEAD_W, **stand_common()},
    "walk at the reference (0.10)": {**pos_terms(SWAY), "step_heading": HEAD_W * math.exp(-0.05**2 / HEAD_STD**2),
                                     "step_progress": PROG_W, "step_settled_speed": SETTLE_W * 0.10, **walk_common()},
}).values()

print("\nMargins (wanted minus degenerate, per second):")
print(f"  (b)-(a) back vs stand under back -0.3:      new {r['b_new'] - r['a_new']:+.2f}   his {r['b_old'] - r['a_old']:+.2f}")
print(f"  (b)-(c) back vs forward under back -0.3:    new {r['b_new'] - r['c_new']:+.2f}   his {r['b_old'] - r['c_old']:+.2f}")
print(f"  (d) stand vs step in place at zero:         new {r['d_stand_new'] - r['d_step_new']:+.2f}   his {r['d_stand_old'] - r['d_step_old']:+.2f} (with jumps), {r['d_stand_old'] - r['d_smooth_old']:+.2f} (smooth)")
print(f"  (e) walk vs stand under forward 0.25:       new {r['e_walk_new'] - r['e_stand_new']:+.2f}   his {r['e_walk_old'] - r['e_stand_old']:+.2f}")
print(f"  idle-stepping term alone, stepping in place: {IDLE_W * air_in_place:+.2f}/s; a fall costs -500 x 0.02 = -10 once")
print("""
Weights chosen:
- IDLE_STEP_WEIGHT -3 per foot in the air: the same rate air_time pays a foot in its window under a command, so a
  step at zero command costs about what it would earn under one. Stepping in place then costs about -2.5/s from this
  term alone, against roughly 0 to -0.5/s from his terms for smooth stepping (settled_speed sees only the trunk).
  Off for 1 s after a release, so the stopping step is free; a push-recovery step of 0.25 s costs about -0.75.
- PROGRESS_WEIGHT kept at his 8, now signed by the command: backward under a backward command pays as forward does.
- REF_PER_CMD 0.4 (his 0.10 per 0.25), REF_LEASH_M 0.08 and HEADING_LEASH 0.3 rad: the leash bounds standing's
  position cost at -0.48/s (his reaches the 0.15 m cap, -0.9/s) and keeps step_position_l1 below its cap, so a
  lagging robot on a 15 s walk still has a position gradient; progress, not position, is what separates walking.
What a run must show: whether frozen walk61 plus a 0.30 rad correction can back at any useful share of 0.04-0.16 m/s
(the robot backs at about a tenth of its command); the real air fractions, pose values and jitter (assumed here);
whether -3 makes the policy freeze stiffly through pushes at rest (watch falls in rests and step_idle_stepping);
whether short bursts keep his step quality with 30 % of pulses (compare his yardsticks on both tasks).""")
