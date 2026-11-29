"""camgrid_map: the robot side of camgrid.py. Measures balls a person puts on crossings of the printed bite grid
(near-ball-20261128/robot-20261128/bite_grid.py: 1 cm grid from the toe line, duck's left positive) with pick_map's
standing measurement, and fits how the camera's reading departs from the paper.

Runs on the A7Z beside walk_wired.py (brain running, walk mode at zero command, robot standing). Per point:
  1. the person is told where the ball centre goes, in the sheet's words, and presses Enter ('s' skips the point,
     'q' ends the session)
  2. PickMap.find_any: the standing looks LOOK_XS until one sees the ball, seepick's own look at it, the median of
     MEASURE_N sightings, toe line from DuckKin.toe_front (the same measurement the pick uses)
  3. the reading, the paper value and the difference are printed at once; a ball not seen can be measured again or
     skipped
It never bites, walks or writes a stand command: every write is a walk command at zero speed carrying a head pose,
ramped as pick_map's (SlowMoves.send refuses anything else). The head goes home at the end and on every stop that may
still write. Camera frames of each sighting are saved (JPEG) under --frames when given.

  ~/.venvs/duck-policy/bin/python camgrid_map.py --out /tmp/camgrid.json --frames ~/duck-video/camgrid_x
  ~/.venvs/duck-policy/bin/python camgrid_map.py --dry-run
"""
import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import approach as ap  # noqa: E402
import camgrid as cg  # noqa: E402
import duck_posture  # noqa: E402
import pick_map as pm  # noqa: E402
import robot_slow_moves as rsm  # noqa: E402
import seepick as sp  # noqa: E402
from robot_slow_moves import Abort  # noqa: E402


class CamGrid(pm.PickMap):
    """pick_map.PickMap's search and standing measurement without the pick. points: [(ahead_cm, left_cm)].
    save_frame(idx, path) -> bool saves the camera frame idx (the last one handed to the detector), or None."""

    def __init__(self, pk, state, raw_send, recent_cmds, now, sleep, ask, say, toe_line, points,
                 save_frame=None, frames_dir=None):
        super().__init__(pk, state, raw_send, recent_cmds, now, sleep, ask, say, toe_line, tries=len(points))
        self.points = [tuple(map(float, p)) for p in points]
        self.save_frame, self.frames_dir = save_frame, frames_dir
        self.skipped, self.cur = [], None
        self.point_i, self.attempt = 0, 0
        orig = pk.measure

        def measure_logged(st, gate=None, gate_m=None):
            m = orig(st, gate, gate_m)
            if m is not None and self.cur is not None:
                self.cur.append(self.sighting(m, st))
            return m
        pk.measure = measure_logged

    # --- the sightings ---------------------------------------------------------------------------------------------
    def sighting(self, m, st):
        sc = self.pk.state_at(m["t"]) or st
        row = dict(x=m["x"], y=m["y"], size=m["size"], u=m["u"], v=m["v"], w_px=m["w"], frame=m["frame"],
                   t_cap=m["t"], t=self.now(), head_cmd=dict(self.head_sent) if self.head_sent else None,
                   head_q={k: sc["q"].get(k) for k in pm.HEAD_KEYS}, gb=list(sc["gb"]), yaw=sc.get("yaw"))
        if self.save_frame and self.frames_dir:
            path = os.path.join(self.frames_dir, f"p{self.point_i + 1}_a{self.attempt}_f{m['frame']}.jpg")
            row["frame_path"] = path if self.save_frame(m["frame"], path) else None
        return row

    def measure(self):
        """PickMap.measure with every sighting of this measurement kept (x, y, head command and joints, frame)."""
        self.cur = []
        b = super().measure()
        if b is not None:
            b["sightings"] = self.cur
        self.cur = None
        return b

    # --- the head --------------------------------------------------------------------------------------------------
    def home_now(self):
        """The head home in one write (raising is never ramped, SlowMoves.ramp_head), no state check."""
        if self.sent_any:
            self.head = dict(pm.HOME_HEAD)
            self.send(self.zero_cmd())

    # --- one point -------------------------------------------------------------------------------------------------
    def run_point(self, i):
        """The record of point i, None when skipped; 'quit' when the person ended the session."""
        ahead, left = self.points[i]
        self.point_i, self.attempt = i, 0
        self.where = ("point", i + 1, "place")
        n = len(self.points)
        t_ask = self.now()
        ans = self.ask(f"第 {i + 1}/{n} 点：把球心放在 {cg.place_text(ahead, left)} 的交点上，放好按回车"
                       "（输入 s 跳过这点，q 结束）")
        while True:
            a = (ans or "").strip().lower()
            if a == "q":
                return "quit"
            if a == "s":
                self.skipped.append(dict(paper_cm=[ahead, left], why="skipped by the person", attempts=self.attempt))
                self.say(f"第 {i + 1} 点跳过")
                return None
            self.attempt += 1
            self.where = ("point", i + 1, "find")
            b = self.find_any()
            st = (b or {}).pop("st", None) or self.state()
            self.check(st)
            label, nums = duck_posture.classify(st["gb"], [st["q"][k] for k in duck_posture.NAMES])
            if b is not None and label == "standing":
                break
            why = "没看到球" if b is None else f"机器人没有站着（{label}，倾斜 {nums['tilt_deg']}°），这次不算"
            ans = self.ask(f"第 {i + 1} 点：{why}。摆好后按回车再量一次（输入 s 跳过这点，q 结束）")
        toe_x, src = self.toe_line(st["q"], st["gb"])
        rec = dict(point=i + 1, paper_cm=[ahead, left], x=b["x"], y=b["y"], size=b["size"], n_sightings=b["n"],
                   measured_in=b["measured_in"], toe_x=toe_x, toe_src=src,
                   ahead_cm=(b["x"] - toe_x) * 100, left_cm=b["y"] * 100, yaw=b["yaw"], attempts=self.attempt,
                   head_cmd=dict(self.head), head_q={k: st["q"].get(k) for k in pm.HEAD_KEYS}, gb=list(st["gb"]),
                   posture=label, sightings=b.get("sightings") or [], times=dict(ask=t_ask, measured=self.now()))
        xs = [s["x"] for s in rec["sightings"]]
        ys = [s["y"] for s in rec["sightings"]]
        rec["spread_cm"] = [(max(xs) - min(xs)) * 100, (max(ys) - min(ys)) * 100] if xs else None
        rec["err_cm"] = [rec["ahead_cm"] - ahead, rec["left_cm"] - left]
        spread = (f"，{len(xs)} 次读数前后散布 {rec['spread_cm'][0]:.1f} cm、左右 {rec['spread_cm'][1]:.1f} cm"
                  if xs else "")
        self.say(f"第 {i + 1} 点：量到 离脚尖 {rec['ahead_cm']:.1f} cm、{cg.side_word(rec['left_cm'])} cm；"
                 f"纸上 {cg.paper_name(ahead, left)}；{cg.diff_text(*rec['err_cm'])}{spread}")
        return rec

    def preflight(self):
        # SlowMoves' checks (zero walk commands for 2 s, fresh state, walk mode, standing); the pick's jaw check is not
        # needed: nothing is bitten
        return rsm.SlowMoves.preflight(self)

    def run(self):
        self.result = dict(points=[list(p) for p in self.points], records=self.records, skipped=self.skipped,
                           aborted=None, refused=None, fit=None, report=None)
        try:
            why = self.preflight()
            if why:
                self.result["refused"] = why
                self.say(why)
                return self.result
            for i in range(len(self.points)):
                rec = self.run_point(i)
                if rec == "quit":
                    self.say("按了 q：不再量后面的点")
                    break
                if rec is not None:
                    self.records.append(rec)
            self.where = ("end", 0, "")
            self.home_now()
            self.head_home()
            self.stop()
        except Abort as e:
            if e.write:
                self.home_now()
            self.result["aborted"] = e.why
            self.say(f"停止：{e.why}" + ("，头已抬回原位" if e.write and self.sent_any else "，没有再写命令"))
        except KeyboardInterrupt:
            self.home_now()
            self.result["aborted"] = "Ctrl-C"
            self.say("停止：按了 Ctrl-C，头已抬回原位")
        except Exception as e:   # noqa: BLE001  any fault: the head home first, then the reason
            self.home_now()
            self.result["aborted"] = repr(e)
            self.say(f"停止：程序出错（{e!r}），头已抬回原位")
        fit, lines = cg.evaluate([tuple(r["paper_cm"]) for r in self.records],
                                 [(r["ahead_cm"], r["left_cm"]) for r in self.records])
        self.result["fit"], self.result["report"] = fit, lines
        self.say(f"汇总：量到 {len(self.records)} 个点，跳过 {len(self.skipped)} 个")
        for ln in lines:
            self.say(ln)
        return self.result


# --- the robot side ---------------------------------------------------------------------------------------------------
class FrameKeeper:
    """latest() of a camera, keeping the last frame handed out so a sighting's frame can be saved (JPEG) afterwards."""

    def __init__(self, latest):
        self.latest_fn, self.last = latest, None

    def latest(self):
        fr = self.latest_fn()
        if fr is not None:
            self.last = (fr[2], fr[0])
        return fr

    def save(self, idx, path):
        if self.last is None or self.last[0] != idx:
            return False
        try:
            import cv2
            os.makedirs(os.path.dirname(path), exist_ok=True)
            return bool(cv2.imwrite(path, self.last[1], [cv2.IMWRITE_JPEG_QUALITY, 85]))
        except Exception:   # noqa: BLE001  a lost frame never stops the session
            return False


def print_plan(points, say=print):
    say(f"计划：{len(points)} 个点（离脚尖 cm / 左 cm）：" + "，".join(f"{cg.num(a)}/{cg.num(b):s}" for a, b in points))
    say(f"  每个点：你把球心放到网格交点上按回车；机器人站着转头找球，量 {rsm.MEASURE_N} 次取中位数，马上报读数和误差。"
        "不叼、不走，结束时头抬回原位。")


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--points", default=None, help="'ahead/left,...' cm (default: camgrid.DEFAULT_POINTS)")
    p.add_argument("--dry-run", action="store_true", help="print the plan and exit")
    p.add_argument("--cmd", default="/tmp/duck_cmd.json")
    p.add_argument("--log", default=None, help="walk_wired log (default: the --log of the running walk_wired)")
    p.add_argument("--colour-only", action="store_true", help="the colour filter alone, no learned detector")
    p.add_argument("--frames", default=None, help="folder for the camera frame of each sighting (JPEG)")
    p.add_argument("--out", default=f"/tmp/camgrid_{time.strftime('%m%d-%H%M%S')}.json")
    a = p.parse_args(argv)
    points = cg.parse_points(a.points) if a.points else list(cg.DEFAULT_POINTS)
    print_plan(points)
    if a.dry_run:
        return 0
    from duck_kin import DuckKin
    import orange_target
    lo, hi = sp.COLORS["orange"]
    if a.colour_only:
        detect = lambda f, accept=None: orange_target.detect(f, lo, hi, ap.MIN_AREA, accept=accept)  # noqa: E731
    else:   # as seepick.main and pick_map.main: the colour filter proposes, the learned detector decides
        import ball_detect
        import functools
        detect = ball_detect.BallDetect(lo, hi, ap.MIN_AREA,
                                        learned=functools.partial(ball_detect.learned_target.detect, threads=2))
    log_path = a.log or ap.find_log()
    if not log_path:
        sys.exit("找不到 walk_wired 日志：先在手机上启动大脑")
    frames_dir = os.path.expanduser(a.frames) if a.frames else None
    kin = DuckKin()
    tail = sp.SeeTail(log_path)
    cam = ap.ShmCamera()
    keep = FrameKeeper(cam.latest)
    send = ap.send_file(a.cmd)
    say = lambda s: print(s, flush=True)  # noqa: E731
    pk = sp.SeePick(kin, keep.latest, tail.latest, tail.at, send, detect, make_approach=None, log=lambda s: None)
    ctl = CamGrid(pk, tail.latest, send, lambda: rsm.log_cmds(log_path, a.cmd), time.time, time.sleep,
                  ask=lambda s: input(s + " "), say=say, toe_line=pm.toe_line_fn(kin, say), points=points,
                  save_frame=keep.save, frames_dir=frames_dir)
    res = None
    try:
        res = ctl.run()
    finally:
        cam.close()
        out = dict(ctl.result or {}, log=log_path, frames_dir=frames_dir,
                   constants=dict(LOOK_XS=pm.LOOK_XS, MEASURE_N=rsm.MEASURE_N, OK_CM=cg.OK_CM, TOE_X=sp.TOE_X))
        trace = os.path.splitext(os.path.expanduser(a.out))[0] + ".jsonl"
        with open(os.path.expanduser(a.out), "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1, default=float, ensure_ascii=False)
        with open(trace, "w") as f:
            for row in ctl.trace_rows():
                f.write(json.dumps(row, default=float) + "\n")
        print(f"结果 {a.out}，逐拍记录 {trace}", flush=True)
    return 0 if res and not res.get("refused") and not res.get("aborted") else 1


if __name__ == "__main__":
    sys.exit(main())
