# Robot: standing pitch jumped at the 2026-11-21 pack swap while the leg joints did not move

Read on 2026-11-22 from the brain logs on the Mac mini (`~/duck-walks/raw`, 82 logs, 2026-11-04 to 11-21; nothing was
parsed on the A7Z, no simulation was run). Quiet walk-mode stretches at zero command, at least 3 s, first second
dropped. Scripts and per-stretch rows were written to the session scratchpad (`comshift/quiet_stand.py`,
`summarize.py`, `chain_pitch.py`, `manifest_com.py`, `all.jsonl`, 608 stretches); they are not in the repository.

## What the logs show

- Battery backpack, 2026-11-04 to 11-13: 245 stretches. Raw trunk pitch from the IMU 2.73 deg (quartiles 1.89 to
  3.55); ankles -0.45 / +0.45 rad, hip pitch 0.45 / -0.43 rad. 2026-11-17 to 11-20 (65 stretches): 4.16 deg.
- Charger pack, 2026-11-21: 137 stretches. Raw trunk pitch 7.58 deg (quartiles 7.23 to 8.26); ankles -0.44 / +0.44,
  hip pitch 0.46 / -0.42: the joints are where they were.
- Forward kinematics of the logged joints on flat feet explains -0.5 deg of the change. The gap between the IMU's
  pitch and the leg chain's grows from 3.2 to 8.3 deg, and the step is at the 13:50 pack swap.
- Ankle current changes by about 17 mA; a rigid 5 deg lean of the whole robot would need about ten times that.
- The two mass lists differ by 2.57 mm of forward centre of mass (battery-20261104 -7.63 mm, charger-20261121
  -5.06 mm at the stand pose). The 4.92 mm fitted in stage Y4 on top of that is not supported by the ankle currents.

## Reading (hypotheses, none tested)

About 5 deg of forward pitch appeared without joint motion and without the ankle torque a real lean needs. Three
readings fit: the IMU or its board moved at the pack swap; the robot rocks onto its toes; something between foot and
trunk bends where the encoders do not see. The forward walk in turns (0.40 cm/s on the battery days, 3.33 cm/s on
2026-11-21) appeared at the same swap. Stage Y4's fitted centre-of-mass offset reproduced the pitch the policy sees,
which is why it fitted walk61 and nothing else.

## The check that separates them

No robot test was run. With the robot standing at zero command: an inclinometer on a flat trunk face beside the IMU's
7.5 deg, and paper under each heel. Also free of any action: the first quiet stand after the next pack change shows
whether the gap returns to about 3 deg (it followed the pack) or stays near 8 deg (the sensor moved).
