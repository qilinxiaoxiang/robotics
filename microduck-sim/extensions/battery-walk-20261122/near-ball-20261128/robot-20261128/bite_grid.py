#!/usr/bin/env python3
"""Print-at-100% grid sheet for placing the ball in the near-ball bite region (US Letter, toe-line referenced).

Region from guide/firmware/mac/pick_map.py: NEAR_MARGIN_M 0.03 past the toe line, FAR_X_M 0.135 (foot frame),
SIDE_Y_M 0.06. The toes stand at foot-frame x 0.02 to 0.03 in this stance (CURRENT-STATE.json
camera_floor_view_standing), so the far edge lies 10.5 to 11.5 cm past the toe line.
Writes bite_grid.html and renders bite_grid.pdf with headless Chrome.
"""
import pathlib, subprocess, sys

import re, types

_SRC = (pathlib.Path(__file__).resolve().parents[4] / "guide/firmware/mac/pick_map.py").read_text()
pm = types.SimpleNamespace(**{k: float(re.search(rf"^{k} = ([0-9.]+)", _SRC, re.M).group(1))
                              for k in ("NEAR_MARGIN_M", "FAR_X_M", "SIDE_Y_M")})  # read, not imported (numpy-free)

HERE = pathlib.Path(__file__).resolve().parent
NEAR = pm.NEAR_MARGIN_M * 100           # cm past the toe line
TOE_FOOT = (2.0, 3.0)                   # cm, toe line in the foot frame, this stance
FAR_IN = pm.FAR_X_M * 100 - TOE_FOOT[1]  # 10.5: inside the limit whatever the toe
FAR_OUT = pm.FAR_X_M * 100 - TOE_FOOT[0]  # 11.5
SIDE = pm.SIDE_Y_M * 100

PW, PH = 21.59, 27.94                   # page cm
Y0, Y1 = -8, 8                          # lateral cm (left positive)
X0, X1 = -1, 13                         # forward cm from the toe line
OX = (PW - (Y1 - Y0)) / 2               # page x of lateral Y1 (left edge = duck's left)
TOE_PAGE = PH - 2.6                     # page y (from top) of the toe line


def px(y):  # lateral cm -> page x cm ; duck's left (+y) on page left when seen from behind the duck
    return OX + (Y1 - y)


def py(x):  # forward cm -> page y cm (from top)
    return TOE_PAGE - x


def build():
    s = []
    a = s.append
    # bite region
    a(f'<rect x="{px(SIDE)}" y="{py(FAR_IN)}" width="{2*SIDE}" height="{FAR_IN-NEAR}" fill="#cfe8cf"/>')
    a(f'<rect x="{px(SIDE)}" y="{py(FAR_OUT)}" width="{2*SIDE}" height="{FAR_OUT-FAR_IN}" fill="#f3e3b5"/>')
    # 5 mm and 1 cm grid
    for i in range(int((Y1 - Y0) * 2) + 1):
        y = Y0 + i / 2
        major = i % 2 == 0
        a(f'<line x1="{px(y)}" y1="{py(X0)}" x2="{px(y)}" y2="{py(X1)}" stroke="{"#666" if major else "#bbb"}" '
          f'stroke-width="{0.02 if major else 0.01}"/>')
    for i in range(int((X1 - X0) * 2) + 1):
        x = X0 + i / 2
        major = i % 2 == 0
        a(f'<line x1="{px(Y1)}" y1="{py(x)}" x2="{px(Y0)}" y2="{py(x)}" stroke="{"#666" if major else "#bbb"}" '
          f'stroke-width="{0.02 if major else 0.01}"/>')
    # centre line and limits
    a(f'<line x1="{px(0)}" y1="{py(X0)}" x2="{px(0)}" y2="{py(X1)}" stroke="#000" stroke-width="0.04"/>')
    a(f'<line x1="{px(Y1)}" y1="{py(0)}" x2="{px(Y0)}" y2="{py(0)}" stroke="#c00" stroke-width="0.08"/>')
    a(f'<rect x="{px(SIDE)}" y="{py(FAR_IN)}" width="{2*SIDE}" height="{FAR_IN-NEAR}" fill="none" '
      f'stroke="#060" stroke-width="0.06"/>')
    a(f'<line x1="{px(SIDE)}" y1="{py(FAR_OUT)}" x2="{px(-SIDE)}" y2="{py(FAR_OUT)}" stroke="#a60" '
      f'stroke-width="0.05" stroke-dasharray="0.3 0.2"/>')
    # labels: forward cm on both sides, lateral cm below
    for x in range(0, X1 + 1):
        for xx, anc in ((px(Y1) - 0.2, "end"), (px(Y0) + 0.2, "start")):
            a(f'<text x="{xx}" y="{py(x)+0.13}" font-size="0.38" text-anchor="{anc}">{x}</text>')
    for y in range(Y0, Y1 + 1, 2):
        a(f'<text x="{px(y)}" y="{py(X0)+0.55}" font-size="0.34" text-anchor="middle">{abs(y)}</text>')
    t = lambda x, y, txt, fs=0.42, anc="middle", col="#000", w="normal": a(
        f'<text x="{x}" y="{y}" font-size="{fs}" text-anchor="{anc}" fill="{col}" font-weight="{w}">{txt}</text>')
    t(px(Y1) - 0.2, py(X1) - 0.45, "离脚尖 cm", 0.34, "end")
    t(px(Y1) + 1.5, py(X0) + 1.15, "← 鸭子左手边 (cm)", 0.36, "start")
    t(px(Y0) - 1.5, py(X0) + 1.15, "鸭子右手边 (cm) →", 0.36, "end")
    t(px(0), py(X0) + 1.15, "中线 = 两脚正中", 0.36)
    t(px(0), py(0) + 0.42 + 0.02, "", 0.1)
    t(px(Y0) - 0.15, py(0) + 0.42, "脚尖线", 0.36, "end", "#c00", "bold")
    t(px(0), py((NEAR + FAR_IN) / 2), "可下嘴区", 0.6, "middle", "#060", "bold")
    t(px(0), py((NEAR + FAR_IN) / 2) - 0.7, f"前 {NEAR:.0f} 到 {FAR_IN:.1f} cm，左右各 {SIDE:.0f} cm", 0.38, "middle", "#060")
    t(px(0), py(FAR_IN) - 0.3, f"黄带 {FAR_IN:.1f} 到 {FAR_OUT:.1f} cm：脚尖站得靠后时才在区内", 0.3, "middle", "#850")
    t(px(0), py(NEAR / 2) + 0.12, f"离脚尖不到 {NEAR:.0f} cm 不下嘴", 0.34, "middle", "#a00")
    # header
    t(PW / 2, 1.6, "MicroDuck 近处叼取 · 摆球网格（1:1）", 0.62, w="bold")
    for i, line in enumerate([
        "用法：纸铺在鸭子正前方，两只脚尖顶住红色脚尖线，黑色中线对准两脚正中。",
        "球心放在格点上：读“离脚尖几 cm”和“左/右几 cm”。粗线 1 cm，细线 5 mm。左右按鸭子自己的左右（从鸭子背后看）。",
        f"范围来自 pick_map.py：脚尖线 +{NEAR:.0f} cm 起，足坐标 x ≤ {pm.FAR_X_M*100:.1f} cm，|y| ≤ {SIDE:.0f} cm；"
        f"今天脚尖在足坐标 x {TOE_FOOT[0]:.0f} 到 {TOE_FOOT[1]:.0f} cm。",
    ]):
        t(1.3, 2.5 + i * 0.6, line, 0.32, "start")
    # scale check bar
    bx, byy = 1.3, 4.6
    a(f'<line x1="{bx}" y1="{byy}" x2="{bx+10}" y2="{byy}" stroke="#000" stroke-width="0.05"/>')
    for k in range(11):
        a(f'<line x1="{bx+k}" y1="{byy-(0.3 if k%5==0 else 0.18)}" x2="{bx+k}" y2="{byy}" stroke="#000" stroke-width="0.03"/>')
    t(bx + 10.3, byy + 0.1, "← 尺子量这一段应正好 10 cm，否则打印缩放了，别用", 0.3, "start", "#a00")
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{PW}cm" height="{PH}cm" viewBox="0 0 {PW} {PH}" '
           f'font-family="Hiragino Sans GB, PingFang SC, Arial Unicode MS, sans-serif">' + "".join(s) + "</svg>")
    html = ('<!doctype html><meta charset="utf-8"><title>bite grid</title><style>@page{size:8.5in 11in;margin:0}'
            'html,body{margin:0;padding:0}svg{display:block}</style>' + svg)
    (HERE / "bite_grid.html").write_text(html, encoding="utf-8")
    chrome = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
    subprocess.run([chrome, "--headless", "--disable-gpu", "--no-pdf-header-footer",
                    f"--print-to-pdf={HERE/'bite_grid.pdf'}", (HERE / "bite_grid.html").as_uri()],
                   check=True, capture_output=True)
    print(HERE / "bite_grid.pdf")


if __name__ == "__main__":
    build()
