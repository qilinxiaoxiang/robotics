"""Side-view section (cut at y = +5 mm, looking from the robot's left) of the saddle V5 rear shelf against
(left) the M3 battery backpack on the robot now and (right) the retired rear converter box of guide chapter 5.
Geometry: the built world STLs. Output: overlap-side-view.png next to this script.
    /tmp/microduck-cad-venv/bin/python overlap_figure.py"""
from pathlib import Path
import numpy as np, trimesh
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle, Polygon

HERE = Path(__file__).resolve().parent
PRINT = HERE.parents[1]
Y_CUT = 5.0
for name in ('PingFang SC', 'Hiragino Sans GB', 'Heiti SC', 'Arial Unicode MS'):
    if any(name == f.name for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = name
        break


def section(path):
    m = trimesh.load(str(path), force='mesh')
    s = m.section(plane_origin=[0, Y_CUT, 0], plane_normal=[0, 1, 0])
    return [] if s is None else [np.asarray(d)[:, [0, 2]] for d in s.discrete]


def draw(ax, path, face, edge, label=None, alpha=0.85, z=2):
    first = True
    for poly in section(path):
        ax.add_patch(Polygon(poly, closed=True, facecolor=face, edgecolor=edge, lw=0.8, alpha=alpha, zorder=z,
                             label=label if first else None))
        first = False


def box(ax, lo, hi, face, label, z=3, hatch=None, edge='#333'):
    ax.add_patch(Rectangle((lo[0], lo[2]), hi[0] - lo[0], hi[2] - lo[2], facecolor=face, edgecolor=edge, lw=0.9,
                           zorder=z, label=label, hatch=hatch))


SAD = PRINT / 'a7z-saddle/build/saddle_body-world.stl'
BV2 = PRINT / 'battery-v2-cad-20261120/build'
BOX = PRINT / 'back-plate'
ADAPTER = ((-60.4, -14.2, 47.7), (-45.8, 12.1, 54.8))
SHELF = ((-61.5, -16.0, 44.1), (-45.0, 36.0, 46.0))

fig, axes = plt.subplots(1, 2, figsize=(13, 5.6), dpi=150)
for ax, title in zip(axes, ('你的机器人：M3 电池背包（没有冲突）', '旧后部转换盒：指南第 5 章（重叠）')):
    draw(ax, SAD, '#f0a050', '#a05a10', 'saddle（含新延长板）', z=4)
    box(ax, ADAPTER[0], ADAPTER[1], '#555', 'USB 转接头', z=5)
    ax.set_title(title, fontsize=13)
    ax.set_xlim(-92, 2); ax.set_ylim(20, 72); ax.set_aspect('equal')
    ax.set_xlabel('前后方向 x（mm，右边是机器人前方）'); ax.set_ylabel('高度 z（mm）')
    ax.grid(alpha=0.25, lw=0.5)
    ax.annotate('延长板 1.9 mm\nz 44.1..46.0', xy=(-55, 45), xytext=(-88, 62), fontsize=9,
                arrowprops=dict(arrowstyle='->', lw=0.8), zorder=10)

ax = axes[0]
draw(ax, BV2 / 'battery_v2_frame-world.stl', '#9ec5e8', '#3b6e99', '电池背包框架（顶 z 43）')
draw(ax, BV2 / 'battery_v2_cap-world.stl', '#c7dcef', '#3b6e99', '电池背包后盖')
ax.annotate('板底比背包顶高 1.1 mm', xy=(-52, 43.6), xytext=(-40, 30), fontsize=9,
            arrowprops=dict(arrowstyle='->', lw=0.8), zorder=10)
ax.legend(loc='lower left', fontsize=8.5, framealpha=0.9)

ax = axes[1]
draw(ax, BOX / 'rear_frame-world.stl', '#b8d8a8', '#4f7a3a', '旧转换盒外框（顶 z 46.5）')
draw(ax, BOX / 'rear_lid-world.stl', '#d6e9cc', '#4f7a3a', '旧转换盒后盖')
box(ax, (-61.5, 0, 44.1), (-47.0, 0, 46.0), '#e53935', '重叠：延长板伸进转换盒顶部', z=6, hatch='////', edge='#b71c1c')
ax.annotate('重叠 549.8 mm³\n（x -61.5..-47, z 44.1..46）', xy=(-54, 45), xytext=(-40, 30), fontsize=9, color='#b71c1c',
            arrowprops=dict(arrowstyle='->', lw=0.9, color='#b71c1c'), zorder=10)
ax.legend(loc='lower left', fontsize=8.5, framealpha=0.9)

fig.suptitle('Saddle 延长板侧视剖面（在 y = +5 mm 处切开，从机器人左侧看）', fontsize=14)
fig.tight_layout()
out = HERE / 'overlap-side-view.png'
fig.savefig(out, facecolor='white')
print(out)
