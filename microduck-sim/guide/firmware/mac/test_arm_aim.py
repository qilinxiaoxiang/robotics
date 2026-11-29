"""arm_aim with the fake arm and a fake clock: mapping, clamps, the one-shot start and the stream's end. No hardware."""
import io
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_aim as aa  # noqa: E402


def pose(**kw):
    d = {n: 0.0 for n in aa.NAMES}
    d.update(kw)
    return d


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += max(s, 1e-4)


class Recorder:
    def __init__(self, ready=(True, "")):
        self.sent, self._ready, self.ready_calls = [], ready, 0

    def ready(self):
        self.ready_calls += 1
        return self._ready

    def send(self, cmd):
        self.sent.append(cmd)
        return {"ok": True}


class Mapping(unittest.TestCase):
    def test_zero_is_the_trained_spot(self):
        x, y, reach, sq = aa.aim_from(pose())
        self.assertAlmostEqual(x, 0.085)
        self.assertAlmostEqual(y, 0.0)
        self.assertEqual(sq, 0.0)

    def test_thirty_degrees_of_base_sweeps_the_side_range(self):
        self.assertAlmostEqual(aa.aim_from(pose(base=15.0))[1], 0.045)
        self.assertAlmostEqual(aa.aim_from(pose(base=-15.0))[1], -0.045)
        self.assertAlmostEqual(aa.aim_from(pose(base=5.0))[1], 0.015)

    def test_reach_is_shoulder_plus_elbow(self):
        x = aa.aim_from(pose(shoulder=4.0, elbow=4.0))[0]
        self.assertAlmostEqual(x, 0.085 + 8.0 * aa.X_M_PER_DEG)
        self.assertAlmostEqual(aa.X_M_PER_DEG * 30.0, 0.12 - 0.045)

    def test_flips(self):
        self.assertAlmostEqual(aa.aim_from(pose(base=5.0), flip_y=True)[1], -0.015)
        self.assertLess(aa.aim_from(pose(shoulder=4.0), flip_x=True)[0], 0.085)

    def test_aim_clamps(self):
        x, y, _, _ = aa.aim_from(pose(base=90.0, shoulder=90.0))
        self.assertEqual((x, y), (0.12, 0.045))
        x, y, _, _ = aa.aim_from(pose(base=-90.0, elbow=-90.0))
        self.assertEqual((x, y), (0.045, -0.045))

    def test_sent_object_stays_in_the_trained_window(self):
        obj, clipped = aa.send_object(0.12, -0.045, 1.0)
        self.assertTrue(clipped)
        self.assertEqual((obj["x"], obj["y"]), (0.105, -0.03))
        obj, clipped = aa.send_object(0.09, 0.01, 1.0)
        self.assertFalse(clipped)
        self.assertEqual((obj["x"], obj["y"], obj["size"]), (0.09, 0.01, 0.012))

    def test_wrap(self):
        self.assertEqual(aa.wrap_ticks(4095 - 0), -1)
        self.assertEqual(aa.wrap_ticks(-4095), 1)


class OneShot(unittest.TestCase):
    def test_nothing_written_before_the_squeeze(self):
        a, rec = aa.Aimer(), Recorder()
        for k in range(40):
            cmd, _ = a.step(k * 0.05, pose(base=k * 0.5, gripper=aa.SQUEEZE_DEG - 1), rec.ready)
            self.assertIsNone(cmd)
        self.assertEqual(rec.ready_calls, 0)

    def test_one_noisy_tick_starts_nothing(self):
        a = aa.Aimer()
        self.assertIsNone(a.step(0.0, pose(gripper=30.0))[0])
        self.assertIsNone(a.step(0.05, pose())[0])
        self.assertIsNone(a.step(0.10, pose(gripper=30.0))[0])
        self.assertEqual(a.phase, "aim")

    def test_default_holds_the_aim_from_the_squeeze(self):
        a, cmds = aa.Aimer(), []
        for k in range(100):
            cmd, r = a.step(k * 0.05, pose(base=5.0, shoulder=2.0 + 0.1 * k, gripper=-25.0))
            if cmd:
                cmds.append(cmd)
        xs = {c["object"]["x"] for c in cmds}
        self.assertEqual(len(xs), 1)                     # arm moved, the sent object did not
        ts = [c["object"]["t"] for c in cmds]
        self.assertEqual(ts, sorted(set(ts)))            # still fresh t every write

    def test_squeeze_starts_one_pick_then_streams_then_stops(self):
        a, t, cmds = aa.Aimer(stream=True), 0.0, []
        for k in range(200):   # trigger held squeezed the whole 10 s
            t = k * 0.05
            cmd, r = a.step(t, pose(base=5.0, shoulder=2.0 + 0.1 * k, gripper=-25.0))
            if cmd:
                cmds.append((t, cmd))
        self.assertEqual(a.phase, "done")
        starts = [c for c in cmds if c[0] == cmds[0][0]]
        self.assertEqual(len(starts), 1)
        self.assertTrue(all(c["mode"] == "seepick" and c["phase"] == 1.0 for _, c in cmds))
        t_first, t_last = cmds[0][0], cmds[-1][0]
        self.assertAlmostEqual(t_first, 0.05)            # second squeezed tick
        self.assertLess(t_last - t_first, aa.STREAM_END_S)
        gaps = [b[0] - a_[0] for a_, b in zip(cmds, cmds[1:])]
        self.assertTrue(all(abs(g - aa.STREAM_PERIOD_S) < 1e-6 for g in gaps), gaps)
        ts = [c["object"]["t"] for _, c in cmds]
        self.assertEqual(ts, sorted(set(ts)))            # fresh t every write
        xs = [c["object"]["x"] for _, c in cmds]
        self.assertGreater(xs[-1], xs[0])                # follows the arm during the pick
        self.assertAlmostEqual(cmds[0][1]["object"]["y"], 0.015)
        # after the stream ends nothing is written even with the trigger still squeezed
        for k in range(200, 260):
            self.assertIsNone(a.step(k * 0.05, pose(gripper=-25.0))[0])

    def test_refused_when_robot_not_ready_and_retries_after_release(self):
        a = aa.Aimer()
        no = Recorder(ready=(False, "not walk"))
        for k in range(10):
            self.assertIsNone(a.step(k * 0.05, pose(gripper=20.0), no.ready)[0])
        self.assertEqual(no.ready_calls, 1)               # one check per squeeze
        self.assertEqual(a.phase, "aim")
        self.assertIn("not walk", a.step(0.6, pose(gripper=20.0), no.ready)[1]["refused"])
        a.step(0.65, pose(), no.ready)                    # release
        yes = Recorder()
        a.step(0.70, pose(gripper=20.0), yes.ready)
        cmd, _ = a.step(0.75, pose(gripper=20.0), yes.ready)
        self.assertEqual(cmd["mode"], "seepick")


class Loop(unittest.TestCase):
    def test_fake_arm_run_writes_one_pick_and_logs_every_tick(self):
        clk = Clock()
        arm, rec = aa.FakeArm(clock=clk), Recorder()
        with tempfile.TemporaryDirectory() as d:
            log = os.path.join(d, "t.jsonl")
            out = io.StringIO()
            aa.run(arm, rec, aa.Aimer(), seconds=8.0, log_path=log, clock=clk, wall=clk, sleep=clk.sleep, out=out)
            rows = [json.loads(line) for line in open(log)]
        self.assertGreaterEqual(len(rows), 159)
        self.assertEqual(len(out.getvalue().splitlines()), len(rows))
        self.assertEqual(rec.ready_calls, 1)
        self.assertGreater(len(rec.sent), 20)
        self.assertTrue(all(c["mode"] == "seepick" for c in rec.sent))
        first = rec.sent[0]["object"]
        self.assertAlmostEqual(first["y"], 0.03)          # base 10 deg -> 0.03
        self.assertAlmostEqual(first["x"], 0.085 + 6 * aa.X_M_PER_DEG, places=4)
        self.assertEqual(rows[-1]["phase"], "done")
        t_start = next(r["t"] for r in rows if r["cmd"])
        self.assertTrue(all(r["cmd"] is None for r in rows if r["t"] - t_start >= aa.STREAM_END_S))


if __name__ == "__main__":
    unittest.main()
