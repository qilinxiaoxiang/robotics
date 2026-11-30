# P-button trial, 2026-11-30

At 14:57 EST a P request reached the local remote. The confirmed ball was 6.54 cm ahead of the toes and 0.39 cm to the left. The process issued one bite 0.004 s after measuring the ball and returned control 3.79 s after issuing the bite. The jaw remained at 10.5 degrees with the hold flag set through the rise. The find stage took 3.34 s, and the interval from pressing P to issuing the bite was 10.35 s. The old reporting path displayed the result at 52.93 s.

The earlier 14:51 rejection was a different placement, 8.69 cm ahead and 0.85 cm to the right. The operator-path regression replays that placement. During the 14:57 trial, normal standing supplied a hold record with scale 1.0 and the first implementation did not engage ankle compensation. This trial tests pickup execution only.

Before the trial the unbraced robot fell forward during a controller restart, before any P command. There was a 3.08 s gap between the old controller and the first valid inertial reading in the new controller. Support the torso throughout any controller restart, until feedback and a stable zero-speed stance are present.

Source records: pickrun_1130-145746.json and duck_wired_log_pfind1130-145615.jsonl on the A7Z.

## S3 startup readback

At 15:05:18 EST the A7Z started the controller with the battery supply and the pure S3 set `bw-q-lean-imu`. Its startup record lists the same SHA-256 prefix, `fae3bfae017a852f`, for both `walk61.onnx` and `stand61.onnx`. It lists no `walkfwd61.onnx` slot. The visual-pick model `seepick61.onnx` has prefix `3eb59064d044d5fa`. The startup record is `duck_wired_log_deploy1130-150515.meta.jsonl` on the A7Z. This readback identifies the files loaded after the pickup trial.

At 15:08 EST the original **bw-s3-wh2-skills** bundle replaced **bw-q-lean-imu**. Both have the same S3-WH-2 model_5999 gait in stand61 and walk61 (fae3bfae017a852f). The original bundle has seepick61 26a16fcffdbcdc20 versus 3eb59064d044d5fa in the Q bundle. The new brain metadata (duck_wired_log_deploy1130-150825.meta.jsonl) and the remote controller model endpoint both returned bw-s3-wh2-skills. The 14:57 pickup used Q. Shawn requests direct model changes without a sit/rise sequence.
