# Robot turn test, 2026-11-21 evening (walk61 baseline, before any candidate)

Brain `app1121-185057` (default models, walk61 md5 2b68446b, `--supply bench`), charger pack, yaw trim -0.196 rad/s.
Surface: a white table top (head-camera frames 18:52 and 18:55, chairs at eye level). The afternoon tests ran on carpet
(`guide/firmware/mac/charger-pack-20261121/HANDOFF.md` line 11).
Test: `charger-pack-20261121/seqtest.py 1.25:1.0 --left 2.5 --right 6`, heading from the gyro about gravity.

- Trial 1 (18:52): left +0 -> +44 deg in 2.5 s; right +43 -> -64 deg in 6.0 s (107 deg; heading at each second +43 +23 -4 -19 -43 -51), back to -59; tilt 8 to 9 deg.
- Trial 2 (18:53): left -59 -> -1 deg in 2.5 s; right -3 -> -120 deg in 6.0 s (117 deg; -3 -32 -36 -62 -72 -95), back to -126; tilt 9 to 11 deg.
- After trial 2 the A7Z lost power (up 1 min at 18:55:12); a third trial did not run.

Same policy this afternoon on carpet: right turn 38 to 44 deg in 8 s, no gain after about 2 s (HANDOFF.md lines 22-23).
The written prediction for walk61 (38 to 44 deg) was wrong on this surface.

Not tested: t3bt_a and t3btwist-b (the power cuts came first).
