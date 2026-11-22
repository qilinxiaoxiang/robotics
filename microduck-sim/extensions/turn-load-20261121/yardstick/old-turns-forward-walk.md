# Did turns in place walk forward before today's charger pack? (2026-11-21, from the logs)

Question: the robot walked about 0.2 m forward in every 6 s turn in place tonight. Was that already there with the battery backpack?

Answer: no. It came with the charger pack as fitted on 2026-11-21.

Method: every turn in place (walk mode, vtheta non-zero, vx and vy zero, at least 3 s) in all 104 brain logs on the Mac mini
(`~/duck-walks/raw`), 112 turns, leg odometry with the unchanged `odo2.py` (joint angles through the as-built model), travel scaled to 6 s.
Tonight's turns rerun through the same pipeline match the earlier numbers. Files: Mac mini `/tmp/oldturns1121/` (scan.py, metrics.py,
groups.py, metrics.jsonl); not kept in the repo.

Numbers (median forward travel along the trunk per 6 s turn):

- Battery backpack, 2026-11-04 to 11-20, 0.5 rad/s: right +0.030 m (n 29, range -0.023 to +0.193), left +0.010 m (n 23). One of 52 turns
  went over 0.1 m (11-20 17:12, during the left hip roll offset trial).
- Charger pack on 2026-11-02 (with its lead): right -0.017 m (n 4), left -0.135 m (n 3). No forward walk.
- Charger pack 2026-11-21 afternoon on carpet (n 15): +0.195 m right, +0.199 m left; heading only 29 deg per 6 s right, 105 left.
- Charger pack 2026-11-21 evening (n 15): +0.157 m right, +0.101 m left.
- All together: 0.026 m with the battery pack (n 52), -0.031 m on 11-02 (n 7), 0.175 m on 11-21 (n 30).

Two more things changed with today's pack:

- Trunk pitch while standing at zero command just before a turn: battery pack median -1.0 deg, today +2.0 deg (about 3 deg further
  forward). The 13:57 and 14:14 turns ran before the per-pack pitch trim came in at 14:53 and still read +2.1 to +2.9 deg, so the lean is
  not a trim change.
- After a turn stops, the heading kept going about 10 deg with both old packs; today it came back 5 to 11 deg.

Not separated (hypotheses only): centre of mass further forward with today's pack, the lead pulling on the pack, or the pack sitting
differently from the 11-02 one. Not recorded for the old days: the floor, and which walking policy file ran.
