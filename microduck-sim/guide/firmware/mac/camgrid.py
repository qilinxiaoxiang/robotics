#!/usr/bin/env python3
"""camgrid: check the head camera's standing ball measurement against the printed bite grid, run by Shawn from the Mac.

    python3 ~/code/robotics/microduck-sim/guide/firmware/mac/camgrid.py                    # the nine default points
    python3 .../camgrid.py --points "4/0,6/0,8/0,6/+4,6/-4"                               # another list
    python3 .../camgrid.py --show <stamp>                                                 # reprint a session's fit

Why: on 2026-11-28 several bites closed beside the ball and one ball put on the 6 cm line of the grid sheet
(near-ball-20261128/robot-20261128/bite_grid.py) was measured 7.7 cm to the left. This session says whether the camera
measurement needs a correction, and gives the data to fit one.

What one session does:
  1. Copies camgrid.py and camgrid_map.py to the A7Z runtime folder (pick_map.py and the rest are already there) and
     runs camgrid_map.py: it refuses unless the brain is in walk mode at zero command and the robot stands. It never
     bites, walks or writes a stand command; the only commands are head looks (ramped as pick_map's), and the head goes
     home at the end and on any stop.
  2. For each grid point it tells Shawn where to put the ball centre (in the words printed on the sheet), waits for Enter,
     measures with pick_map's standing measurement (same looks, same 5 sightings) and prints the reading and its error
     at once. A ball not seen can be measured again or skipped.
  3. With 4 or more points: the rigid fit (rotation + shift: how the sheet lies under the robot), residuals per point,
     and a second fit with a scale along forward and sideways; one verdict line.
  4. Copies the result (JSON + tick trace) back into
     ~/code/robotics/microduck-sim/extensions/battery-walk-20261122/near-ball-20261128/robot-20261128/camgrid/<stamp>/.
     Camera frames of each sighting stay on the A7Z under ~/duck-video/camgrid_<stamp>/ (paths in the JSON).
This file is stdlib only (the Mac's python3 runs it); camgrid_map.py, the robot side, imports the fit from here.
"""
import argparse
import json
import math
import pathlib
import shlex
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE.parents[2] / "extensions/battery-walk-20261122/near-ball-20261128/robot-20261128/camgrid"
DEFAULT_POINTS = ((4, 0), (6, 0), (8, 0), (10, 0), (6, 4), (6, -4), (9, 4), (9, -4), (4, 6))  # cm ahead of toe / left
OK_CM = 0.5               # cm: every residual of the rigid fit at most this = the camera measurement needs no correction
MIN_POINTS = 4            # measured points needed for a fit (rigid: 3 unknowns, scaled: 5)
SHIFT_WARN_CM = 1.0       # cm: a rigid shift this large is named (the sheet off its marks, or a fixed camera offset)
ROT_WARN_DEG = 3.0
ROBOT_FILES = ("camgrid.py", "camgrid_map.py")
SESSION_TIMEOUT_S = 1800


# --- the points ---------------------------------------------------------------------------------------------------
def parse_points(s):
    """'4/0,6/+4,9/-4' -> [(4.0, 0.0), (6.0, 4.0), (9.0, -4.0)] (cm ahead of the toe line / to the duck's left)."""
    out = []
    for part in s.replace(" ", "").split(","):
        if not part:
            continue
        a, b = part.split("/")
        out.append((float(a), float(b)))
    if not out:
        raise ValueError("no points")
    return out


def num(v):
    return f"{v:.0f}" if abs(v - round(v)) < 1e-9 else f"{v:.1f}"


def place_text(ahead, left):
    """Where the ball centre goes, in the sheet's words: rows '离脚尖 cm', columns '鸭子左手边 / 右手边 (cm)', '中线'."""
    if abs(left) < 1e-9:
        side = "黑色中线上"
    elif left > 0:
        side = f"中线左边（鸭子左手边）{num(left)} cm 的竖线上"
    else:
        side = f"中线右边（鸭子右手边）{num(-left)} cm 的竖线上"
    return f"离脚尖 {num(ahead)} cm 的横线、{side}"


def side_word(left):
    return f"偏左 {left:.1f}" if left >= 0 else f"偏右 {-left:.1f}"


def paper_name(ahead, left):
    """A grid point in the sheet's words, short: '离脚尖 6、左 4' / '离脚尖 6、中线'."""
    side = "中线" if abs(left) < 1e-9 else (f"左 {num(left)}" if left > 0 else f"右 {num(-left)}")
    return f"离脚尖 {num(ahead)}、{side}"


def diff_text(dx, dy):
    fb = f"{'远' if dx >= 0 else '近'} {abs(dx):.1f} cm"
    lr = f"{'左' if dy >= 0 else '右'} {abs(dy):.1f} cm"
    return f"量到的比纸上{fb}、偏{lr}（相差 {math.hypot(dx, dy):.1f} cm）"


# --- the fits (pure python) ----------------------------------------------------------------------------------------
def _rot(th, x, y):
    c, s = math.cos(th), math.sin(th)
    return c * x - s * y, s * x + c * y


def _summary(paper, meas, model):
    res = []
    for (px, py), (mx, my) in zip(paper, meas):
        ex, ey = model(px, py)
        res.append((mx - ex, my - ey))
    r = [math.hypot(a, b) for a, b in res]
    return res, max(r), math.sqrt(sum(v * v for v in r) / len(r))


def fit_rigid(paper, meas):
    """Least-squares rotation th and shift t with meas ~ R(th) paper + t (2-D Procrustes). cm and degrees."""
    n = len(paper)
    pcx, pcy = sum(p[0] for p in paper) / n, sum(p[1] for p in paper) / n
    mcx, mcy = sum(m[0] for m in meas) / n, sum(m[1] for m in meas) / n
    sxx = sum((p[0] - pcx) * (m[0] - mcx) + (p[1] - pcy) * (m[1] - mcy) for p, m in zip(paper, meas))
    sxy = sum((p[0] - pcx) * (m[1] - mcy) - (p[1] - pcy) * (m[0] - mcx) for p, m in zip(paper, meas))
    th = math.atan2(sxy, sxx)
    rx, ry = _rot(th, pcx, pcy)
    tx, ty = mcx - rx, mcy - ry

    def model(x, y):
        a, b = _rot(th, x, y)
        return a + tx, b + ty
    res, mx, rms = _summary(paper, meas, model)
    return dict(rot_deg=math.degrees(th), shift_cm=[tx, ty], residuals_cm=res, max_cm=mx, rms_cm=rms)


def _scaled_at(th, paper, meas):
    """For a fixed th: meas_x ~ sx * u_x + bx, meas_y ~ sy * u_y + by with u = R(th) paper (linear least squares)."""
    u = [_rot(th, x, y) for x, y in paper]
    out = []
    for k in (0, 1):
        a = [v[k] for v in u]
        b = [m[k] for m in meas]
        ma, mb = sum(a) / len(a), sum(b) / len(b)
        va = sum((x - ma) ** 2 for x in a)
        s = sum((x - ma) * (y - mb) for x, y in zip(a, b)) / va if va > 1e-12 else 1.0
        out.append((s, mb - s * ma))
    (sx, bx), (sy, by) = out
    sse = sum((m[0] - (sx * v[0] + bx)) ** 2 + (m[1] - (sy * v[1] + by)) ** 2 for v, m in zip(u, meas))
    return sse, sx, bx, sy, by


def fit_scaled(paper, meas):
    """meas ~ S (R(th) paper + t), S = diag(sx, sy) in the robot's forward / sideways axes: the sheet's pose plus a
    camera stretch along each axis. th by a coarse scan around the rigid angle and a golden-section refinement."""
    th0 = math.radians(fit_rigid(paper, meas)["rot_deg"])
    step = math.radians(0.25)
    grid = [th0 + k * step for k in range(-80, 81)]
    best = min(grid, key=lambda t: _scaled_at(t, paper, meas)[0])
    lo, hi = best - step, best + step
    g = (math.sqrt(5) - 1) / 2
    for _ in range(60):
        a, b = hi - g * (hi - lo), lo + g * (hi - lo)
        if _scaled_at(a, paper, meas)[0] < _scaled_at(b, paper, meas)[0]:
            hi = b
        else:
            lo = a
    th = (lo + hi) / 2
    _, sx, bx, sy, by = _scaled_at(th, paper, meas)

    def model(x, y):
        a, b = _rot(th, x, y)
        return sx * a + bx, sy * b + by
    res, mx, rms = _summary(paper, meas, model)
    return dict(rot_deg=math.degrees(th), scale=[sx, sy], shift_cm=[bx / sx, by / sy], residuals_cm=res,
                max_cm=mx, rms_cm=rms)


def evaluate(paper, meas):
    """The two fits and the Chinese report lines. paper, meas: [(ahead_cm, left_cm)]. Fewer than MIN_POINTS: no fit."""
    n = len(paper)
    if n < MIN_POINTS:
        return None, [f"只量到 {n} 个点，至少要 {MIN_POINTS} 个才能拟合：不下结论"]
    rg, sc = fit_rigid(paper, meas), fit_scaled(paper, meas)
    L = [f"纸的摆放（刚体拟合，不算摄像头误差）：整体平移 前 {rg['shift_cm'][0]:+.1f} cm、左 {rg['shift_cm'][1]:+.1f} cm，"
         f"转 {rg['rot_deg']:+.1f}°（左转为正）",
         "去掉摆放后每个点的残差（量到 减 纸上，前/左）："]
    for (px, py), (dx, dy) in zip(paper, rg["residuals_cm"]):
        L.append(f"  {paper_name(px, py)}：前 {dx:+.1f} cm、左 {dy:+.1f} cm"
                 f"（{math.hypot(dx, dy):.1f} cm）")
    L.append(f"残差最大 {rg['max_cm']:.2f} cm，均方根 {rg['rms_cm']:.2f} cm")
    sx, sy = sc["scale"]
    L.append(f"再加前后、左右比例的拟合：前后方向 {(sx - 1) * 100:+.1f}%，左右方向 {(sy - 1) * 100:+.1f}%"
             f"（正 = 摄像头量得比实际长），残差最大 {sc['max_cm']:.2f} cm，均方根 {sc['rms_cm']:.2f} cm")
    ok = rg["max_cm"] <= OK_CM
    if ok:
        verdict = "摄像头测距可用，不需要修正"
    else:
        i = max(range(n), key=lambda k: math.hypot(*rg["residuals_cm"][k]))
        dx, dy = rg["residuals_cm"][i]
        worst = f"去掉纸的摆放后最大误差在 {paper_name(*paper[i])}：{diff_text(dx, dy)}"
        parts = []
        for name, s in (("前后", sx), ("左右", sy)):
            if abs(s - 1) >= 0.03:
                parts.append(f"{name}方向{'拉长' if s > 1 else '压短'} {abs(s - 1) * 100:.0f}%")
        stretch = ("，".join(parts) + "；") if parts else ""
        if sc["max_cm"] <= OK_CM:
            fix = f"按比例修正后残差都在 {OK_CM} cm 以内，可以用这两个比例修正"
        else:
            fix = f"按比例修正后仍差 {sc['max_cm']:.1f} cm，误差不是简单的比例，要看逐点数据"
        verdict = f"摄像头测距需要修正：{worst}；{stretch}{fix}"
    L.append("结论：" + verdict)
    if abs(rg["shift_cm"][0]) > SHIFT_WARN_CM or abs(rg["shift_cm"][1]) > SHIFT_WARN_CM or abs(rg["rot_deg"]) > ROT_WARN_DEG:
        L.append(f"注意：整体平移或转角超过 {SHIFT_WARN_CM:.0f} cm / {ROT_WARN_DEG:.0f}°。如果纸确实摆正了（脚尖顶红线、"
                 "中线对两脚正中），这就是摄像头的固定偏差，同样需要修正")
    return dict(rigid=rg, scaled=sc, ok=ok, verdict=verdict, n=n), L


# --- the Mac side ------------------------------------------------------------------------------------------------
def show(stamp_dir):
    f = pathlib.Path(stamp_dir) / "camgrid.json"
    try:
        res = json.loads(f.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        print(f"读不到结果文件 {f}")
        return 1
    recs = res.get("records") or []
    print(f"量到 {len(recs)} 个点，跳过 {len(res.get('skipped') or [])} 个" + (f"，中途停：{res['aborted']}" if res.get("aborted") else ""))
    _, lines = evaluate([tuple(r["paper_cm"]) for r in recs], [(r["ahead_cm"], r["left_cm"]) for r in recs])
    for ln in lines:
        print(ln)
    return 0


def main(argv=None):
    import pickrun   # stdlib only: its ssh helper, the brain-log lookup, the A7Z paths
    p = argparse.ArgumentParser(description="camera measurement check on the printed grid")
    p.add_argument("--points", default=None, help="'ahead/left,...' in cm, e.g. '4/0,6/+4' (default: nine points)")
    p.add_argument("--note", default="", help="free text saved with the session")
    p.add_argument("--show", default=None, help="reprint the fit of a finished session (its stamp)")
    a = p.parse_args(argv)
    if a.show:
        return show(OUT / a.show)
    pts = parse_points(a.points) if a.points else list(DEFAULT_POINTS)
    spec = ",".join(f"{num(x)}/{num(y)}" for x, y in pts)
    log = pickrun.brain_log()   # exits with the reason when walk_wired is not running
    stamp = time.strftime("%m%d-%H%M%S")
    d = OUT / stamp
    d.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(["scp", "-q", "-o", "LogLevel=ERROR"] + [str(HERE / f) for f in ROBOT_FILES]
                       + [f"a7z:{pickrun.RT.replace('~/', '')}/"], timeout=60)
    if r.returncode != 0:
        print("没能把 camgrid 文件拷到 A7Z（scp 失败），不开始")
        return 1
    remote = f"~/duck-logs/camgrid_{stamp}.json"
    frames = f"~/duck-video/camgrid_{stamp}"
    print(f"开始：{len(pts)} 个点，每个点按提示把球心放到网格交点上，放好按回车（机器人只转头看，不叼、不走）")
    subprocess.run(["ssh", "-o", "LogLevel=ERROR", "-t", "a7z",
                    f"cd {pickrun.RT} && timeout {SESSION_TIMEOUT_S} {pickrun.PY} camgrid_map.py --out {remote} "
                    f"--frames {frames} --log {shlex.quote(log)} --points {shlex.quote(spec)}"],
                   timeout=SESSION_TIMEOUT_S + 60)
    for suf in ("", "l"):
        subprocess.run(["scp", "-q", "-o", "LogLevel=ERROR", f"a7z:{remote}{suf}", str(d / f"camgrid.json{suf}")])
    if a.note:
        (d / "note.txt").write_text(a.note + "\n")
    print("\n=== 汇总（Mac 上重算）===")
    rc = show(d)
    print(f"记录：{d}\n摄像头画面在 A7Z：{frames}/")
    return rc


if __name__ == "__main__":
    sys.exit(main())
