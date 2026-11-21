"""Concept diagram: A7Z saddle V1.35 (taped to the curved shell roof) against the proposed roof plate + flat-bottom saddle.
Current geometry is cut from the real CAD (sections.json from sections.py); the proposal is drawn on the same cuts and is a concept
(sizes to be set in CAD). Writes saddle-plate-concept.html."""
import json
from pathlib import Path
from shapely.geometry import Polygon, LineString, box
from shapely.ops import unary_union

H = Path(__file__).resolve().parent
D = json.load(open(H / 'sections.json'))

PLATE_TOP = 43.6; TAPE = 0.5; FLOOR = 1.6
SAD_BOT = PLATE_TOP + TAPE; SAD_FLOOR_TOP = SAD_BOT + FLOOR      # 44.1 / 45.7; PCB underside 48.0
ROOF_SCREWS_Y = (20.0, -20.0); CB_FLOOR = 40.8                  # shells' M2 x 6 counterbore floor (build.json)

def polys(cut, name, zmin=None):
    out = []
    for p in D[cut].get(name, []):
        if len(p) < 3: continue
        g = Polygon(p).buffer(0)
        if zmin is not None: g = g.intersection(box(-200, zmin, 200, 200))
        if not g.is_empty: out.append(g)
    return unary_union(out) if out else None

def roof_top(shell, u):
    l = LineString([(u, 0), (u, 100)]).intersection(shell)
    if l.is_empty: return None
    return max(c[1] for c in (l.coords if l.geom_type == 'LineString' else [cc for g in l.geoms for cc in g.coords]))

shell_xs = unary_union([polys('xs', 'shell_left', zmin=31), polys('xs', 'shell_right', zmin=31), polys('xs', 'rear_pack', zmin=31)])
shell_y = unary_union([polys('y10', 'shell_left', zmin=31), polys('y10', 'rear_pack', zmin=31)]).intersection(box(-52, 0, 0, 100))

def plate_poly(shell, u0, u1, step=0.5):
    top, bot = [], []
    u = u0
    while u <= u1 + 1e-9:
        z = roof_top(shell, u)
        if z is not None: bot.append((u, z))
        u += step
    pts = [(bot[0][0], PLATE_TOP)] + [(bot[-1][0], PLATE_TOP)] + bot[::-1]
    return Polygon(pts).buffer(0)

def new_saddle(cut, floor_u, walls):
    cur = polys(cut, 'saddle', zmin=SAD_FLOOR_TOP)
    parts = [cur, box(floor_u[0], SAD_BOT, floor_u[1], SAD_FLOOR_TOP)] + [box(a, SAD_BOT, b, SAD_FLOOR_TOP + 2.5) for a, b in walls]
    return unary_union(parts)

# rear view (x = -21.5): plate over the gentle roof |y| <= 28; saddle floor over the full width; roof-screw pockets
plate_xs = plate_poly(shell_xs, -28.0, 28.0)
cur_sad_xs = polys('xs', 'saddle')
yb = cur_sad_xs.bounds
new_sad_xs = new_saddle('xs', (yb[0], yb[2]), [(yb[0], yb[0] + 1.6), (yb[2] - 1.6, yb[2])])
for y in ROOF_SCREWS_Y:
    new_sad_xs = new_sad_xs.difference(box(y - 2.1, SAD_BOT - 1, y + 2.1, SAD_FLOOR_TOP - 0.4))
# side view (y = +10): saddle floor x -45..-21 (floor cut ahead of it), plate x -40..-22
plate_y = plate_poly(shell_y, -40.0, -22.0)
new_sad_y = new_saddle('y10', (-45.0, -21.0), [(-45.0, -43.4)])

def screw(u, head_bot, length):
    return [box(u - 1.9, head_bot, u + 1.9, head_bot + 1.6), box(u - 0.95, head_bot - length, u + 0.95, head_bot)]

# ---------- SVG ----------
S_MAIN = 7.0
def pts(g, ox, oy, s, flip_u, u_origin=0.0, flip_z=False, z_origin=0.0):
    gs = [g] if g.geom_type == 'Polygon' else list(g.geoms)
    out = []
    for p in gs:
        if p.geom_type != 'Polygon' or p.area < 0.05: continue
        for ring in [p.exterior] + list(p.interiors):
            c = []
            for u, z in ring.coords:
                X = ox + (-(u - u_origin) if flip_u else (u - u_origin)) * s
                Y = oy - ((z_origin - z) if flip_z else (z - z_origin)) * s
                c.append(f'{X:.1f},{Y:.1f}')
            out.append('M' + ' L'.join(c) + ' Z')
    return ' '.join(out)

class View:
    def __init__(self, ox, oy, s, flip_u):
        self.ox, self.oy, self.s, self.f = ox, oy, s, flip_u
    def P(self, u, z):
        return (self.ox + (-u if self.f else u) * self.s, self.oy - z * self.s)
    def path(self, g, cls):
        if g is None or g.is_empty: return ''
        return f'<path class="{cls}" d="{pts(g, self.ox, self.oy, self.s, self.f)}" fill-rule="evenodd"/>'
    def line(self, u0, z0, u1, z1, cls):
        a, b = self.P(u0, z0), self.P(u1, z1)
        return f'<line class="{cls}" x1="{a[0]:.1f}" y1="{a[1]:.1f}" x2="{b[0]:.1f}" y2="{b[1]:.1f}"/>'

def label(x, y, tx, ty, text, anchor='start', num=None, cls='lbl'):
    """leader from point (x,y) to text anchor (tx,ty)."""
    s = f'<line class="leader" x1="{x:.1f}" y1="{y:.1f}" x2="{tx:.1f}" y2="{ty:.1f}"/><circle class="dot" cx="{x:.1f}" cy="{y:.1f}" r="3"/>'
    dx = 6 if anchor == 'start' else -6
    if num:
        cxn = tx + (13 if anchor == 'start' else -13)
        k = 'b' if num == 'A' else ''
        s += f'<circle class="numc{k}" cx="{cxn:.1f}" cy="{ty:.1f}" r="11"/><text class="numt{k}" x="{cxn:.1f}" y="{ty + 5:.1f}">{num}</text>'
        dx = 30 if anchor == 'start' else -30
    s += f'<text class="{cls}" x="{tx + dx:.1f}" y="{ty + 6:.1f}" text-anchor="{anchor}">{text}</text>'
    return s

def underside_support_marks(view, g, u0, u1, zmax):
    """tree-support marks under the curved saddle underside (current print)."""
    out = []
    u = u0
    while u <= u1:
        l = LineString([(u, 0), (u, zmax)]).intersection(g)
        if not l.is_empty:
            zs = [c[1] for c in (l.coords if l.geom_type == 'LineString' else [cc for gg in l.geoms for cc in gg.coords])]
            out.append(view.line(u, min(zs) - 0.2, u, min(zs) - 2.2, 'supp'))
        u += 2.5
    return ''.join(out)

W, Hh = 2100, 1100
svg = []
ROW = [175, 640]
RX, SX, PX = 720, 1050, 1790          # rear view centre, side view origin (x = 0), print panel left
LCOL, RCOL = 410, 1420
for ri, (title, sub) in enumerate([('现在：V1.35 鞍座', '真实 CAD 截面'), ('新方案：垫板 + 平底鞍座', '示意，具体尺寸出 CAD 时定；A7Z 和散热器的高度不变')]):
    y0 = ROW[ri]
    svg.append(f'<rect class="rowbg{ri}" x="24" y="{y0 - 62}" width="{W - 48}" height="430" rx="14"/>')
    svg.append(f'<text class="rowt" x="48" y="{y0 - 24}">{title}</text><text class="rows" x="{48 + (230 if ri == 0 else 320)}" y="{y0 - 24}">{sub}</text>')

def column(items, x, ytop, gap, anchor, ybot=None):
    """items: (point_xy, text, num). Labels sit at their point's height (near-horizontal leaders), pushed apart to `gap`, order kept."""
    items = sorted(items, key=lambda it: it[0][1])
    ly = [it[0][1] for it in items]
    for i in range(1, len(ly)): ly[i] = max(ly[i], ly[i - 1] + gap)
    if ly:
        off = sum(it[0][1] for it in items) / len(ly) - sum(ly) / len(ly)
        off = max(off, ytop - ly[0]); ly = [y + off for y in ly]
    if ybot is not None and ly and ly[-1] > ybot:
        ly[-1] = ybot
        for i in range(len(ly) - 2, -1, -1): ly[i] = min(ly[i], ly[i + 1] - gap)
    return ''.join(label(pt[0], pt[1], x, y, t, anchor, n) for y, (pt, t, n) in zip(ly, items))

def oy_of(ri): return ROW[ri] + 40 + 69 * S_MAIN

def rear_panel(ri):
    v = View(RX, oy_of(ri), S_MAIN, True)
    out = [f'<text class="pt" x="{RX}" y="{ROW[ri] + 12}" text-anchor="middle">从车后往前看（在两颗车壳顶螺丝处切开）</text>']
    out.append(v.path(shell_xs, 'shell'))
    out.append(v.path(polys('xs', 'pcb'), 'pcb')); out.append(v.path(polys('xs', 'heatsink'), 'hs')); out.append(v.path(polys('xs', 'lid'), 'sad'))
    items = [(v.P(30, 57), '6530B 散热器', None), (v.P(31, 48.6), 'A7Z 板子', None), (v.P(30.5, 33.5), '车壳', None)] if ri == 0 else []
    if ri == 0:
        out.append(v.path(cur_sad_xs, 'sad'))
        out.append(underside_support_marks(v, cur_sad_xs, -33, 33, 47.5))
        for y in ROOF_SCREWS_Y:
            out += [v.path(g, 'screw') for g in screw(y, CB_FLOOR, 6)]
        for sgn in (1, -1):
            seg = []; u = 25.5
            while u <= 33.0:
                z = roof_top(shell_xs, sgn * u)
                if z is not None: seg.append(v.P(sgn * u, z + 0.25))
                u += 0.5
            out.append('<polyline class="tape" points="' + ' '.join(f'{a:.1f},{b:.1f}' for a, b in seg) + '"/>')
        items += [(v.P(20.5, 42.3), '车壳顶原有螺丝 M2×6（在 A7Z 下面）', None),
                  (v.P(23, roof_top(shell_xs, 23) + 0.4), '贴胶的弧面打印时压在支撑上，粗糙不准', '1'),
                  (v.P(29.6, roof_top(shell_xs, 29.6) + 0.3), '胶条贴在弯角斜坡上，只有 0.5 mm 厚', '2'),
                  (v.P(33.6, 36.5), '墙脚顺着圆角往下包，最薄 0.1 mm', '3')]
    else:
        out.append(v.path(plate_xs, 'plate')); out.append(v.path(new_sad_xs, 'sad'))
        out.append(v.line(-27.5, PLATE_TOP + 0.25, 27.5, PLATE_TOP + 0.25, 'tape'))
        for y in ROOF_SCREWS_Y:
            out += [v.path(g, 'screw') for g in screw(y, PLATE_TOP, 8)]
        items += [(v.P(10, 42.3), '垫板贴车壳的那面朝上打印，光滑、准', '1'),
                  (v.P(20, 40.5), '原来两颗螺丝换成 M2×8，压住垫板', 'A'),
                  (v.P(35.6, SAD_BOT + 3.6), '鞍座底面是平的，墙脚直上直下', '3'),
                  (v.P(27, PLATE_TOP + 0.25), '平面对平面贴胶，螺丝头卡位不滑', '2'),
                  (v.P(31.0, 40.5), '两侧弯角处留一道缝，不再贴着包', None)]
    if ri == 0:
        out.append(column(items, LCOL, ROW[ri] + 60, 36, 'end', ybot=ROW[ri] + 345))
    else:   # hand-placed rows: leaders checked for crossings and dot clearance in check_leaders()
        order = {'3': 0, '2': 1, '1': 2, None: 3, 'A': 4}          # label rows top to bottom
        items = sorted(items, key=lambda it: order[it[2]])
        for y, (pt, t, n) in zip([790, 828, 866, 904, 942], items):
            out.append(label(pt[0], pt[1], LCOL, y, t, 'end', n))
    return ''.join(out)

def side_panel(ri):
    v = View(SX, oy_of(ri), S_MAIN, True)
    out = [f'<text class="pt" x="{SX + 175}" y="{ROW[ri] + 12}" text-anchor="middle">从左侧看（切在 y = 10 mm）</text>',
           f'<text class="small" x="{SX + 4}" y="{ROW[ri] + 335}">← 车头</text><text class="small" x="{SX + 350}" y="{ROW[ri] + 335}" text-anchor="end">车尾 →</text>']
    out.append(v.path(shell_y, 'shell'))
    out.append(v.path(polys('y10', 'pcb'), 'pcb')); out.append(v.path(polys('y10', 'heatsink'), 'hs')); out.append(v.path(polys('y10', 'lid'), 'sad'))
    if ri == 0:
        cs = polys('y10', 'saddle'); out.append(v.path(cs, 'sad'))
        out.append(underside_support_marks(v, cs, -44.5, -22, 47.5))
        seg = []; u = -44.0
        while u <= -37.0:
            z = roof_top(shell_y, u)
            if z is not None: seg.append(v.P(u, z + 0.25))
            u += 0.5
        out.append('<polyline class="tape" points="' + ' '.join(f'{a:.1f},{b:.1f}' for a, b in seg) + '"/>')
        items = [(v.P(-44.6, 38.5), '后边也顺着圆角往下包', '3'), (v.P(-44.0, 67.3), '顶盖（通风槽切面）', None)]
    else:
        out.append(v.path(plate_y, 'plate')); out.append(v.path(new_sad_y, 'sad'))
        out.append(v.line(-40, PLATE_TOP + 0.25, -22, PLATE_TOP + 0.25, 'tape'))
        items = [(v.P(-38.5, 41.0), '车壳顶往后低，垫板后端厚一些', None), (v.P(-44.7, SAD_BOT + 1), '后墙也是平底', '3'), (v.P(-44.0, 67.3), '顶盖（通风槽切面）', None)]
    out.append(column(items, RCOL, ROW[ri] + 60, 40, 'start'))
    fw = v.P(-6.6, 55); out.append(f'<text class="small" x="{fw[0] - 22:.0f}" y="{fw[1] + 5:.0f}" text-anchor="end">前墙</text>')
    return ''.join(out)

def print_panel(ri):
    s = 2.6; cx = PX + 140
    out = [f'<text class="pt" x="{cx}" y="{ROW[ri] + 12}" text-anchor="middle">打印时怎么放</text>']
    if ri == 0:
        bed_y = ROW[ri] + 250
        g = cur_sad_xs; b = g.bounds; z0 = b[1] - 6
        out.append(f'<path class="sad" d="{pts(g, cx, bed_y, s, True, z_origin=z0)}" fill-rule="evenodd"/>')
        u = -33
        while u <= 33:
            l = LineString([(u, 0), (u, 47.5)]).intersection(g)
            if not l.is_empty:
                zs = [c[1] for c in (l.coords if l.geom_type == 'LineString' else [cc for gg in l.geoms for cc in gg.coords])]
                X = cx - u * s; Y = bed_y - (min(zs) - z0) * s
                out.append(f'<line class="supp" x1="{X:.1f}" y1="{Y:.1f}" x2="{X:.1f}" y2="{bed_y:.1f}"/>')
            u += 3
        out.append(f'<line class="bed" x1="{PX}" y1="{bed_y}" x2="{PX + 280}" y2="{bed_y}"/>')
        out.append(f'<text class="small" x="{cx}" y="{bed_y + 28}" text-anchor="middle">鞍座正着放，</text>')
        out.append(f'<text class="small" x="{cx}" y="{bed_y + 50}" text-anchor="middle">贴胶的弧面全靠支撑托着，</text>')
        out.append(f'<text class="small" x="{cx}" y="{bed_y + 72}" text-anchor="middle">拆掉支撑后粗糙、尺寸不准</text>')
    else:
        b1 = ROW[ri] + 160
        g = new_sad_xs; b = g.bounds
        out.append(f'<path class="sad" d="{pts(g, cx, b1, s, True, z_origin=b[1])}" fill-rule="evenodd"/>')
        out.append(f'<line class="bed" x1="{PX}" y1="{b1}" x2="{PX + 280}" y2="{b1}"/>')
        out.append(f'<text class="small" x="{cx}" y="{b1 + 26}" text-anchor="middle">鞍座平底直接贴热床，不要支撑</text>')
        b2 = ROW[ri] + 280
        out.append(f'<path class="plate" d="{pts(plate_xs, cx, b2, s, True, flip_z=True, z_origin=PLATE_TOP)}" fill-rule="evenodd"/>')
        out.append(f'<line class="bed" x1="{PX}" y1="{b2}" x2="{PX + 280}" y2="{b2}"/>')
        out.append(f'<text class="small" x="{cx}" y="{b2 + 26}" text-anchor="middle">垫板倒过来放，平面贴热床；</text>')
        out.append(f'<text class="small" x="{cx}" y="{b2 + 48}" text-anchor="middle">贴车壳那面朝上，光滑、准</text>')
    return ''.join(out)

for ri in (0, 1):
    svg.append(rear_panel(ri)); svg.append(side_panel(ri)); svg.append(print_panel(ri))

legend = [('shell', '车壳（原样不动）'), ('sad', '鞍座（橙色打印件）'), ('plate', '新垫板'), ('pcb', 'A7Z 板子'), ('hs', '散热器'), ('screw', '螺丝')]
lx = 48; ly = 1040
for cls, t in legend:
    svg.append(f'<rect class="{cls}" x="{lx}" y="{ly - 14}" width="26" height="16" rx="2"/><text class="leg" x="{lx + 34}" y="{ly}">{t}</text>')
    lx += 34 + 22 * len(t) + 40
svg.append(f'<line class="tape" x1="{lx}" y1="{ly - 6}" x2="{lx + 26}" y2="{ly - 6}"/><text class="leg" x="{lx + 34}" y="{ly}">3M 泡沫双面胶</text>')
lx += 34 + 22 * 8 + 40
svg.append(f'<line class="supp" x1="{lx + 13}" y1="{ly - 14}" x2="{lx + 13}" y2="{ly + 2}"/><text class="leg" x="{lx + 26}" y="{ly}">打印支撑的位置（装车前已拆掉，留下粗糙面）</text>')
lx += 26 + 17 * 21 + 40
svg.append(f'<line class="bed" x1="{lx}" y1="{ly - 6}" x2="{lx + 30}" y2="{ly - 6}"/><text class="leg" x="{lx + 40}" y="{ly}">打印机热床</text>')
svg.append(f'<text class="leg" x="48" y="{ly + 32}">编号：上排 ①②③ 是三个问题，下排同号是对应的解决办法；Ⓐ 是新方案多出的一步。</text>')

css = """
:root{--bg:#ffffff;--ink:#1d2433;--mute:#5b6475}
body{margin:0;background:var(--bg);font-family:'PingFang SC','Hiragino Sans GB','Noto Sans CJK SC',sans-serif}
#canvas{width:%dpx;height:%dpx;position:relative;background:#fff}
svg{display:block}
.title{font-size:34px;font-weight:700;fill:var(--ink)} .subtitle{font-size:19px;fill:var(--mute)}
.rowbg0{fill:#fbf6f1;stroke:#ecdccb} .rowbg1{fill:#f2f7fd;stroke:#cfe0f3}
.rowt{font-size:26px;font-weight:700;fill:var(--ink)} .rows{font-size:18px;fill:var(--mute)}
.pt{font-size:18px;font-weight:600;fill:#39424f}
.shell{fill:#d9d4c7;stroke:#7d776a;stroke-width:1}
.sad{fill:#f39a4a;stroke:#9c4f12;stroke-width:1}
.plate{fill:#4c8df6;stroke:#1d4fa8;stroke-width:1}
.pcb{fill:#2f9e7d;stroke:#1b5e4a;stroke-width:1}
.hs{fill:#6b7280;stroke:#373c45;stroke-width:1}
.screw{fill:#1d2433;stroke:#000;stroke-width:.6}
.tape{fill:none;stroke:#d6249f;stroke-width:5;stroke-linecap:round}
.supp{stroke:#8a5a2b;stroke-width:1.6;stroke-dasharray:2 2}
.tree{stroke:#b07a45;stroke-width:1.4}
.bed{stroke:#1d2433;stroke-width:4}
.leader{stroke:#39424f;stroke-width:1.2} .dot{fill:#39424f}
.numc{fill:#fff;stroke:#c2410c;stroke-width:2} .numt{font-size:15px;font-weight:700;fill:#c2410c;text-anchor:middle} .numcb{fill:#fff;stroke:#1d4fa8;stroke-width:2} .numtb{font-size:15px;font-weight:700;fill:#1d4fa8;text-anchor:middle}
.lbl{font-size:17px;fill:var(--ink)} .small{font-size:15px;fill:#39424f} .leg{font-size:16px;fill:var(--ink)}
""" % (W, Hh)
html = f"""<!doctype html><html lang="zh"><head><meta charset="utf-8"><title>鞍座固定方案对比</title><style>{css}</style></head><body><div id="canvas">
<svg width="{W}" height="{Hh}" viewBox="0 0 {W} {Hh}" xmlns="http://www.w3.org/2000/svg">
<text class="title" x="48" y="58">MicroDuck A7Z 鞍座：为什么会掉，新方案怎么固定</text>
<text class="subtitle" x="48" y="90">上排：现在的鞍座贴在车壳顶的弧面上；下排：加一块垫板，用车壳顶原有的两颗螺丝固定，鞍座改成平底</text>
{''.join(svg)}
</svg></div></body></html>"""
(H / 'saddle-plate-concept.html').write_text(html)
print('ok', plate_xs.bounds, plate_y.bounds, new_sad_xs.bounds)
