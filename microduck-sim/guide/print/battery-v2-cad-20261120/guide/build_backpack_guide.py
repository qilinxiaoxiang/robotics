#!/usr/bin/env python3
"""Battery backpack V2 M4 assembly guide (Chinese, standalone page): writes guide-data.json for the shared guide-kit viewer.

    /tmp/microduck-cad-venv/bin/python microduck-sim/guide/print/battery-v2-cad-20261120/guide/build_backpack_guide.py
    python3 guide-kit/build_guide.py --data microduck-sim/guide/print/battery-v2-cad-20261120/guide/guide-data.json \
        --out microduck-sim/guide/print/battery-v2-cad-20261120/guide/dist/BATTERY-PACK-BUILD.html

Shawn 2026-11-20: "新电池包的3D打印件和拼装指南也单独出一份吧". One source for the steps: chapter 12 of the MicroDuck guide
(guide/content/steps.py), read here from the built guide/data/guide-data.json (same meshes, same screws, same guide frame,
audited by the MicroDuck print gate). This page takes the chapter's steps as they are, the backpack parts and screws, and
the rest of the robot as grey context (the same body set as the flight-pack page), and puts a first page in front of them
with what to print (times and grams from slices/release-BatteryV2-M4 and -M4F), what to buy, what to take from RoboClub
and what moves over from the old backpack.
The bench converter box is not drawn: the robot carries the old battery backpack today, which the guide does not model.
"""
from __future__ import annotations

import copy
import json
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
CAD = HERE.parent
SIM = CAD.parents[2]
SRC = SIM / 'guide' / 'data' / 'guide-data.json'
REL = CAD / 'slices' / 'release-BatteryV2-M4'      # cap + button prints
RELF = CAD / 'slices' / 'release-BatteryV2-M4F'    # the same plus the unchanged M3 frame
OUT = HERE / 'guide-data.json'

BODY_ZH = {'left-leg': '左腿（鸭子原有）', 'right-leg': '右腿（鸭子原有）', 'neck': '脖子（鸭子原有）',
           'head': '头（鸭子原有）', 'camera': '脸和眼眶（鸭子原有）', 'torso': '躯干（鸭子原有）'}
BODY_TORSO = {'torso_base', 'ring10_torso', 'ring5_torso'}
BODY_KEYS = {'rear_pack': 'OpenRB 盒子（躯干后面，背包拧在它的四根柱子上）', 'shell_left': '左侧壳（鸭子原有）',
             'shell_right': '右侧壳（鸭子原有）', 'saddle_body': 'A7Z 座（躯干顶上）', 'sd_a7z_pcb': 'A7Z 板',
             'sd_heatsink_6530b': 'A7Z 散热器', 'head_bottom': '头的下壳（鸭子原有）', 'head_cap': '头盖（鸭子原有）'}
GREY = '#c9ced6'
PRINTERS = (('X1C-CoolPlate', 'Bambu X1C（Cool Plate 光面板）'), ('Elegoo', 'Elegoo Centauri Carbon'), ('H2S', 'Bambu H2S'))
CHAPTERS = [
    {'id': 'start', 'title': '0. 开始之前', 'intro': False,
     'summary': '要打印的一盘、要买的 Pololu 开关板、RoboClub 拿的小零件、从旧背包上拆下来再用的东西和工具。'},
    {'id': 'bench', 'title': '1. 在桌上：拆旧背包、烧固件、焊电路、试通电',
     'summary': '拆下旧背包留下开关线和 DFR1202；给 XIAO 烧固件；按钮装进新后盖；开关线焊到 Pololu；焊好 XIAO 保护电路；接上电池按按钮试一次开关。'},
    {'id': 'fit', 'title': '2. 装进背包',
     'summary': '框架拧到 OpenRB 盒子上，依次贴 DFR1202、接插头 2、贴 XIAO、推进电池、贴 Pololu，盖上后盖，接插头 1、平衡插头、插头 3 和 4。'},
    {'id': 'use', 'title': '3. 开机、关机和充电',
     'summary': '按一下按钮开机，关 A7Z 后再按一下关机；没电时 XIAO 自己关；充电时把白色 3 针插头从排针上拔下插到 HTRC B3 上，不开盖。'},
]
CHAPTER_OF = {'bv2-strip': 'bench', 'bv2-flash': 'bench', 'bv2-button': 'bench', 'bv2-retainer': 'bench',
              'bv2-solder-power': 'bench', 'bv2-solder-signal': 'bench', 'bv2-bench-test': 'bench',
              'bv2-frame': 'fit', 'bv2-dfr': 'fit', 'bv2-plug2': 'fit', 'bv2-xiao': 'fit', 'bv2-battery': 'fit',
              'bv2-pololu': 'fit', 'bv2-cap': 'fit', 'bv2-plugs': 'fit',
              'bv2-power-up': 'use', 'bv2-charge': 'use'}


def print_times(REL: Path = REL) -> list[str]:
    """One line per printer from the Downloads-format delivery the release wrote (file names carry the slicer's time)."""
    lines = []
    deliv = REL / 'run' / 'delivery-folder'
    files = sorted(deliv.rglob('*.gcode*')) + sorted((REL / 'delivery-x1c-cool').glob('*.gcode*')) + sorted((REL / 'delivery-h2s').glob('*.gcode*'))
    grams = {}
    for name, gpath in (('X1C-CoolPlate', REL / 'run-x1c-cool/Orange/plate_1.gcode'), ('H2S', REL / 'run-h2s/Orange/plate_1.gcode'),
                        ('Elegoo', REL / 'run/native/Orange_Elegoo/plate_1.gcode')):
        m = re.search(r'(?:total filament weight \[g\] :|total filament used \[g\] =) ([\d.]+)', gpath.read_text(errors='ignore'))
        grams[name] = float(m.group(1))
    for key, label in PRINTERS:
        hit = [f for f in files if (key == 'X1C-CoolPlate' and 'X1C-CoolPlate' in f.name) or (key == 'Elegoo' and 'Elegoo' in f.name)
               or (key == 'H2S' and 'H2S' in f.name)]
        assert hit, f'no sliced file for {key}'
        t = re.search(r'_(\d+h\d+m|\d+m)\.gcode', hit[0].name).group(1).replace('h', ' h ').replace('m', ' min')
        lines.append(f'· {label}：{t}，{grams[key]:.0f} g，文件 {key}/{hit[0].name}')
    return lines


def main():
    g = json.loads(SRC.read_text())
    ch12 = [s for s in g['steps'] if s['chapter'] == 'backpack']
    assert [s['id'] for s in ch12] == list(CHAPTER_OF), [s['id'] for s in ch12]
    bv2 = {p['key']: p for p in g['parts'] if p['key'].startswith('bv2_')}
    body = {}
    for p in g['parts']:
        k, mod = p['key'], p.get('module')
        if k in BODY_KEYS:
            body[k] = dict(p, name=BODY_KEYS[k], color=GREY, module='duck', status='assembled')
        elif mod in BODY_ZH and (mod != 'torso' or k in BODY_TORSO):
            body[k] = dict(p, name=BODY_ZH[mod], color=GREY, module='duck', status='assembled')
    keep = set(bv2) | set(body)
    steps = []
    for s in ch12:
        t = copy.deepcopy(s)
        t['chapter'] = CHAPTER_OF[s['id']]
        for f in ('add', 'show', 'context'):
            t[f] = [k for k in t.get(f, []) if k in keep]
        if not t.get('bench'):
            t['show'] = [k for k in body if k not in t['add']] + [k for k in t['show'] if k not in body]
        t.pop('remove', None)
        if s['id'] == 'bv2-strip':
            t['still'] = 'the old backpack comes off; the old backpack is not drawn, the robot is shown without it'
        steps.append(t)
    times, times_f = print_times(REL), print_times(RELF)
    overview = {
        'id': 'overview', 'chapter': 'start', 'title': '新电池背包 M4：先把东西备齐',
        'still': 'inventory page: the finished robot with the new backpack is shown, nothing is installed',
        'show': list(body) + list(bv2), 'add': [], 'context': [],
        'instructions': [
            '图里是装好新背包的鸭子：灰色是鸭子原有的部分，彩色是这份指南要装的东西。',
            'M4 = 大电池背包 M3 加一个低压保护：船型开关换成 Pololu 2813 电源开关板，后盖左上角一个小按钮按一下开、再按一下关；一块 XIAO 盯着电池电压，电池低于 6.3 V 或任一节低于 3.1 V 持续 3 秒就自己关电，电池不会再被放坏。框架和 M3 完全一样。充电不用开盖：关机，把电池白色 3 针插头从背包顶上的排针拔下来，插到 HTRC B3 上。',
            '一、要打印（橙色一盘，不用支撑；每台机器一个文件夹，Orange-plate.png 是这一盘的样子）：',
            '· 框架已经打过（M3 的框架）：只打 ~/Downloads/zhengxia_MicroDuck_BatteryV2-M4/ 这一盘：后盖、平的按钮压条，加上备用的带脚压条和小按帽（按钮是 4.3 mm 高时用），共四件。',
            *times,
            '· 框架还没打：改打 ~/Downloads/zhengxia_MicroDuck_BatteryV2-M4F/ 这一盘，比上面多一个框架，共五件。',
            *times_f,
            '· 不要打 V1.42 那一盘里的后盖：那是 M3 的船型开关后盖，M4 用不上（V1.42 里的框架可以用）。',
            '· 打印好不用修、不用钻、不用锉，拿下来直接用。',
            '二、要买：',
            '· Pololu 2813 电源开关板（pololu.com，已放进购物车，付款后约 11 月 25 日到）。',
            '· Crazepony 2S 3000 mAh 锂电池（Amazon B08LZ8L4YD，已下单）。',
            '三、从 RoboClub 拿（都在 INVENTORY.md 列的抽屉里）：',
            '· Seeed XIAO SAMD21 一块（C 柜 XIAO 抽屉，密封袋）。',
            '· 6 × 6 轻触按钮一个（面包板按钮抽屉；总高 5 mm 最好，4.3 mm 的也能用）。',
            '· 电阻：6.8 kΩ 两个、4.7 kΩ 一个、62 kΩ 三个（D 柜电阻抽屉）。',
            '· 1N4148 小信号二极管两个（F 柜 small-signal 100 V 0.2 A 抽屉）。',
            '· 0.1 英寸直排针一小段（掰 3 针）、26 AWG 细线、20 AWG 红黑线（备用接长）、热缩管。',
            '四、从旧背包上拆下来再用：',
            '· 船型开关连着的开关线（两头各一个 XT30）：开关剪下不用，两段线焊到 Pololu 上。',
            '· DFR1202 5 V 降压板，连着它的三根线：输入线（XT30 公头）、插头 3 线（XT30 母头，去舵机）、插头 4 线（MR30 母头，去 A7Z）。',
            '· 四颗 M2 × 6 自攻螺丝（旧框架拧在 OpenRB 盒子上的那四颗），新框架原样拧回去。',
            '五、自己的库存：',
            '· M2 自攻螺丝：M2 × 8 两颗、M2 × 6 两颗（后盖），M2 × 4 两颗（按钮压条）。',
            '· 3M 1 mm 泡沫双面胶（贴 DFR1202、XIAO、Pololu 和电池背面）、异丙醇和布、一小段胶布（包 DC5.5 圆头）。',
            '· HTRC B3 平衡充电器（充电用），一根 USB-C 数据线（烧 XIAO）。',
            '六、工具：细杆螺丝刀（杆径不超过 4 mm）、电烙铁和焊锡、剥线钳、斜口钳、万用表、剪刀。',
        ],
        'warnings': ['锂电池压坏或短路会起火：装的时候不要硬塞，不要压引线；充电时人不要走开。'],
    }
    screws = [s for s in g['screws'] if s['step'] in CHAPTER_OF]
    assert {s['step'] for s in screws} == {'bv2-frame', 'bv2-cap', 'bv2-retainer'}, {s['step'] for s in screws}
    data = dict(schemaVersion=1, lang='zh', title='MicroDuck 电池背包 V2 M4 组装（带低压保护）',
                subtitle='2S 3000 mAh 电池竖装，后盖按钮开关机，XIAO 低压自动关电，充电只插白色 3 针头',
                revision='BatteryV2-M4', units='mm', frame='x 向前，y 向左，z 向上（MicroDuck 指南坐标）',
                parts=list(body.values()) + list(bv2.values()), chapters=CHAPTERS, steps=[overview] + steps,
                cables=[], screws=screws, legend=[])
    OUT.write_text(json.dumps(data, ensure_ascii=False))
    print(json.dumps(dict(parts=len(data['parts']), steps=len(data['steps']), screws=len(screws), times=times,
                          kb=round(OUT.stat().st_size / 1024)), ensure_ascii=False))


if __name__ == '__main__':
    main()
