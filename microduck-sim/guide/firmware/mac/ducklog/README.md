# ducklog: brain-log questions in seconds, no simulation

`python3 ducklog.py <subcommand> LOG [LOG ...] [--json]` on the MacBook (it re-runs itself in `~/.venvs/microduck-dyn`).
The first read of a log parses it once (line by line, FK feet included) into `.cache/` (npz keyed by path, size and
mtime); every later subcommand on that log reads the cache. Never run it on the A7Z.

- `presses LOG`: each press and its release: command, length, and pitch sd, roll sd, peak tilt, action jumps/s,
  swings/s/foot in three windows (the press, the 2.0 s before the release, the 5.0 s after it, the last with the
  time until 1 s passes with no swing and no jump), plus y4's zero stretch to the next press. Medians per kind.
- `falls LOG`: tilt > 30 deg after >= 1 s under 15 deg; direction, command, tick rows from 0.6 s before the last
  release (`--stride N` thins them), verdict "released first" (tilt < 10 deg and the 0.5 s tilt slope <= 10 deg/s at
  the release) or "already tipping at the release".
- `bursts LOG`: stretches of walk mode with 7 or more action jumps per s (1 s window): the command each started under,
  seconds since the release, share at zero command, peak tilt and pitch, fall or recovered; and the share of walk-mode
  time in bursts while a command is held against zero command. Answers whether shaking belongs to stopping or to walking.
- `joints LOG --at T --span S [--joints Lhip,right_knee]`: goal (goal_tick) vs measured angle, gap and current per
  tick over T +- S (T in s after log start or HH:MM:SS.s clock); per joint the peak gap and whether goal or joint moved first.
- `compare LOG_A LOG_B [--ref walk61]`: the `presses` medians side by side, with the stored walk61 reference.
- `skills LOG`: sit and groundpick (bend) attempts: pitch trace, hold time, fall, back to standing, first goal reversal.
- `build-ref`: rebuilds `walk61_ref.json`.

Definitions are imported from compare.py, y4_metrics.py, bend_fall_joints.py and duck_posture.py (see the docstring).
Posture and pitch come from body gravity `gb`, never the raw quat. Times are seconds after the log's first row.

walk61 reference: only 2 of the 13 good-day logs named in straight-stability-20261123/summary.txt are on this MacBook
(ref650/app1117-163111 and app1117-192353); the other 11 are on the Mac mini (`~/duck-walks/raw`). The reference has
forward and turn presses only (no back or mixed presses in those two logs).

Tests: `~/.venvs/microduck-dyn/bin/python -m pytest -q -p no:cacheprovider test_ducklog.py` (y4 replay numbers for
the 17:01 log, the four 17:18 falls, the vectorised rolling percentile against compare.roll_pct).
Timing a cold parse: set `DUCKLOG_CACHE` to an empty folder.
