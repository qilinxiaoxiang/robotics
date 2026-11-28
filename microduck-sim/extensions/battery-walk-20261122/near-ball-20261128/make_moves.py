"""Near-ball move list (2026-11-28) -> moves.json (the one source), replays/<move>.json (brain_sim_check --cmd-replay)
and moves.tsv (name, --walk-s, --after-walk) for moves.sh. Run: python3 make_moves.py
Stage N1 adds n1_moves() (moves.json key "n1_moves", replays/g_*.json, t05.json, t10.json) and moves_n1.tsv (the
19 rows of moves.tsv followed by the 6 N1 rows) for moves_n1.sh; moves() and its outputs are unchanged.

Replay entries are [s after --walk-at, command]; brain_sim_check uses the last entry at or before each tick, drops
"for_s" (not honoured: every command lasts until the next entry), smooths vx/vy/vtheta with CMD_ALPHA 0.2 per tick as
walk_wired.py does, and passes "head" (absolute model rad, clipped by walk_brain.head_target) to the Brain. Each entry
replaces the whole command, so a low-head move carries the head in every entry.
Timeline of every run: stand61 6 s (--stand-s 6, --walk-at 6), then the move's entries, then 4 s at zero command
(--after-walk 4). --walk-s is set to the end of the last nonzero command, so brain_sim_check's own yaw_walk_deg and
dist_x cover the walk window up to the command end.
Every move starts after 2 s of walk mode at zero command (LEAD): in brain_sim_check the stand phase (t < --stand-s)
is the brain's open-loop stand pose and the first policy tick is at --walk-at, while on the robot the policy is
already running when a near-ball move is sent. Low-head moves hold the head at approach.NEAR_HEAD (neck -0.75,
head 1.45) from the lead on, as seepick.py has the head low before it steps back.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
LOW = {"head_yaw": 0.0, "head_pitch": 1.45, "neck_pitch": -0.75}  # approach.py NEAR_HEAD
LEAD = 2.0
SETTLE = 4.0


def cmd(vx=0.0, vy=0.0, vtheta=0.0, head=None):
    c = {"mode": "walk", "vx": vx, "vy": vy, "vtheta": vtheta}
    if head:
        c["head"] = dict(head)
    return c


def move(name, steps, low=False, gap=5.0, note="", head=None):
    """steps: [(vx, vy, vtheta, seconds), ...] run one after another with gap s of zero command between them.
    head: the move's own head dict (held from the lead on); low=True means approach.NEAR_HEAD."""
    head = LOW if low else head
    t, replay, segs = LEAD, [], []
    replay.append([0.0, cmd(head=head)])
    for k, (vx, vy, vth, s) in enumerate(steps):
        if k:
            t += gap
        replay.append([round(t, 3), cmd(vx, vy, vth, head)])
        segs.append([round(t, 3), round(t + s, 3)])
        t += s
        replay.append([round(t, 3), cmd(head=head)])
    return dict(name=name, low_head=low, head=head, note=note, walk_s=round(t, 3), after_walk=SETTLE, replay=replay, segments=segs)


def moves():
    out = [
        move("back12", [(-0.4, 0, 0, 1.2)], low=True, note="seepick step back (BACK_VX -0.4, BACK_MAX_S 1.2)"),
        move("back12x2", [(-0.4, 0, 0, 1.2), (-0.4, 0, 0, 1.2)], low=True,
             note="two step backs, 5 s of zero command between the end of the first and the start of the second"),
        move("spinL", [(0, 0, 0.3, 3.5)], note="in-place turn left, 3.5 s as the robot's turns"),
        move("spinR", [(0, 0, -0.3, 3.5)], note="in-place turn right, 3.5 s as the robot's turns"),
        move("fwd06", [(0.25, 0, 0, 0.6)], note="creep"),
        move("fwd10", [(0.25, 0, 0, 1.0)], note="creep"),
        move("fwd15", [(0.25, 0, 0, 1.5)], note="creep"),
        move("arcL", [(0.25, 0, 0.3, 1.5)], note="arc left"),
        move("arcR", [(0.25, 0, -0.3, 1.5)], note="arc right"),
    ]
    for nm, vx, vy, vth in (("vxp10", 0.10, 0, 0), ("vxm10", -0.10, 0, 0), ("vxm20", -0.20, 0, 0),
                            ("vyp10", 0, 0.10, 0), ("vym10", 0, -0.10, 0), ("vyp20", 0, 0.20, 0),
                            ("vtp15", 0, 0, 0.15)):
        out.append(move(nm, [(vx, vy, vth, 2.0)], note="slow command"))
    out += [  # the robot's logged forward moves of 2026-11-28, replayed exactly
        move("burstA", [(0.25, 0, 0, 0.365)], head={"neck_pitch": -0.75, "head_pitch": 0.806, "head_yaw": 0.0},
             note="robot: +3.4 cm, heading +6.3 deg"),
        move("burstC", [(0.25, 0, 0, 1.273)], head={"head_pitch": 1.263, "head_yaw": 0.0},
             note="robot: 7 to 8 cm, heading +12.7 deg (no neck key)"),
        move("creepB", [(0.25, 0, -0.135, 0.787)], note="robot: +11.9 cm forward, -1.6 cm side, heading -2.5 deg"),
    ]
    return out


N1_HEAD = {"neck_pitch": -0.75, "head_pitch": 1.2, "head_yaw": 0.0}  # head held low from the lead on


def n1_moves():
    """Stage N1 short near-ball moves (2026-11-28), added after N0; moves() stays as N0 ran it."""
    return [
        move("g_fwd", [(0.08, 0, 0, 0.6)], head=N1_HEAD, note="N1 short step forward, target +4.8 cm"),
        move("g_side", [(0, 0.07, 0, 0.6)], head=N1_HEAD, note="N1 short step left, target +4.2 cm"),
        move("g_turn", [(0, 0, 0.3, 1.2)], head=N1_HEAD, note="N1 short turn left, target +20.6 deg"),
        move("g_back", [(-0.08, 0, 0, 0.5)], head=N1_HEAD, note="N1 short step back, printed only"),
        move("t05", [(0, 0, 0.5, 1.5)], note="N1 turn left from a quiet stand, default head, the parent's press"),
        move("t10", [(0, 0, -1.0, 1.5)], note="N1 fast turn right from a quiet stand, default head, the parent's press"),
    ]


def write_replay(m):
    with open(os.path.join(HERE, "replays", m["name"] + ".json"), "w") as g:
        json.dump(m["replay"], g)


def tsv_row(m):
    return f"{m['name']}\t{m['walk_s']}\t{m['after_walk']}\n"


def main():
    ms, n1 = moves(), n1_moves()
    with open(os.path.join(HERE, "moves.json"), "w") as f:
        json.dump(dict(stand_s=6.0, walk_at=6.0, moves=ms, n1_moves=n1), f, indent=1)
    os.makedirs(os.path.join(HERE, "replays"), exist_ok=True)
    with open(os.path.join(HERE, "moves.tsv"), "w") as f:
        for m in ms:
            write_replay(m)
            f.write(tsv_row(m))
    with open(os.path.join(HERE, "moves_n1.tsv"), "w") as f:  # the 19 N0 rows, then the 4 N1 rows
        for m in ms + n1:
            f.write(tsv_row(m))
    for m in n1:
        write_replay(m)
    print(len(ms), "moves (moves.tsv),", len(n1), "N1 moves,", len(ms) + len(n1), "rows in moves_n1.tsv")


if __name__ == "__main__":
    main()
