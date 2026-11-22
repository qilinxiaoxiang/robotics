#!/usr/bin/env python3
"""Battery backpack V2 rev M assembly guide (Chinese, standalone page): writes guide-data.json for the shared guide-kit viewer.

    /tmp/microduck-cad-venv/bin/python microduck-sim/guide/print/battery-v2-cad-20261120/guide/build_backpack_guide.py
    python3 guide-kit/build_guide.py --data microduck-sim/guide/print/battery-v2-cad-20261120/guide/guide-data.json \
        --out microduck-sim/guide/print/battery-v2-cad-20261120/guide/dist/BATTERY-PACK-BUILD.html

Shawn 2026-11-20: "新电池包的3D打印件和拼装指南也单独出一份吧". One source for the steps: chapter 12 of the MicroDuck guide
(guide/content/steps.py), read here from the built guide/data/guide-data.json (same meshes, same screws, same guide frame,
audited by the MicroDuck print gate). This page takes the chapter's steps as they are, the backpack parts and screws, and
the rest of the robot as grey context (the same body set as the flight-pack page), and puts a first page in front of them
with what to print (time and grams from guide/print/release-V1.46: backpack V2 M5 frame and cap plus the pilot coupon, H2S only,
Bambu PLA Silk+), what to buy and what moves over from the old backpack. Shawn 2026-11-21: "R 重焊" (M5, switch joints
re-soldered) and "那个saddle要不还是别装了吧？别打印了" (no saddle on this plate; the V1.35 saddle stays).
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
REL = SIM / 'guide' / 'print' / 'release-V1.47'   # the plate in four files (H2S from V1.46, X1C PEI, X1C Cool Plate, Elegoo)
OUT = HERE / 'guide-data.json'

BODY_ZH = {'left-leg': '左腿（鸭子原有）', 'right-leg': '右腿（鸭子原有）', 'neck': '脖子（鸭子原有）',
           'head': '头（鸭子原有）', 'camera': '脸和眼眶（鸭子原有）', 'torso': '躯干（鸭子原有）'}
BODY_TORSO = {'torso_base', 'ring10_torso', 'ring5_torso'}
BODY_KEYS = {'rear_pack': 'OpenRB 盒子（躯干后面，背包拧在它的四根柱子上）', 'shell_left': '左侧壳（鸭子原有）',
             'shell_right': '右侧壳（鸭子原有）', 'saddle_body': 'A7Z 座（躯干顶上）', 'sd_a7z_pcb': 'A7Z 板',
             'sd_heatsink_6530b': 'A7Z 散热器', 'head_bottom': '头的下壳（鸭子原有）', 'head_cap': '头盖（鸭子原有）'}
GREY = '#c9ced6'
PRINTERS = (('H2S', 'Bambu H2S（纹理 PEI 板）'),)   # V1.46 pilots are sized for the H2S only (PRINT-FIT 2026-11-21)
CHAPTERS = [
    {'id': 'start', 'title': '0. 开始之前', 'intro': False,
     'summary': '要打印的一盘、要买的一块电池、从旧背包上拆下来再用的东西和工具。'},
    {'id': 'move', 'title': '1. 拆旧背包，装新框架和 DFR1202',
     'summary': '拆下旧背包，留下开关、DFR1202 和全部插头线（不剪、不焊）；新框架用四颗 M2 × 6 拧到 OpenRB 盒子上，贴好 DFR1202。'},
    {'id': 'fit', 'title': '2. 装电池、开关和后盖',
     'summary': '电池竖着推进电池柱，开关卡进新后盖，接好插头 2 和插头 1，盖上后盖，接插头 3 和 4。'},
    {'id': 'use', 'title': '3. 开机和充电',
     'summary': '按开关开机；充电时关开关，把放在背包顶上的白色 3 针插头插到 HTRC B3 上，不开盖。'},
]
CHAPTER_OF = {'bv2-strip': 'move', 'bv2-frame': 'move', 'bv2-dfr': 'move',
              'bv2-battery': 'fit', 'bv2-switch': 'fit', 'bv2-plugs-inside': 'fit', 'bv2-cap': 'fit', 'bv2-plugs': 'fit',
              'bv2-power-up': 'use', 'bv2-charge': 'use'}


NAMES_ZH = {'H2S': 'Bambu H2S（纹理 PEI 板）', 'X1C-TexturedPEI': 'Bambu X1C 纹理 PEI 板（粗糙板）',
            'X1C-CoolPlate': 'Bambu X1C Cool Plate（光面板）', 'Elegoo': 'Elegoo Centauri Carbon'}


def print_times() -> list[str]:
    """One line per file of the release's four-file Downloads folder (run/four-files.json); the file name carries the time."""
    rec = json.loads((REL / 'run' / 'four-files.json').read_text())
    out = []
    for folder in NAMES_ZH:
        f = next(k for k in rec['files'] if k.split('/')[0] == folder)
        m = re.search(r'_(\d+h\d+m|\d+m)\.gcode', f)
        t = m.group(1).replace('h', ' 小时 ').replace('m', ' 分') if m else '时间见切片软件'
        out.append(f'· {NAMES_ZH[folder]}：{t}，文件 {f}')
    return out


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
    times = print_times()
    overview = {
        'id': 'overview', 'chapter': 'start', 'title': '新电池背包：先把东西备齐',
        'still': 'inventory page: the finished robot with the new backpack is shown, nothing is installed',
        'show': list(body) + list(bv2), 'add': [], 'context': [],
        'instructions': [
            '图里是装好新背包的鸭子：灰色是鸭子原有的部分，彩色是这份指南要装的东西。',
            '这次只换大电池、重做背包：开关、DFR1202 和全部插头线从旧背包上拆下来照原样再用，不剪线；只有开关背面的焊点要在桌上重焊一次，让线从焊片侧面出（第 2 章）。充电不用开盖：关开关，把放在背包顶上的电池白色 3 针插头直接插到 HTRC B3 上。',
            '一、要打印：~/Downloads/zhengxia_MicroDuck_V1.47/ 这一盘，一盘 2 件加一条小测试条：背包框架、背包后盖，还有一条 M2 螺丝孔测试条。A7Z 座这次不打，机器人上现在的座照旧用。文件夹里有四个文件，哪台打印机空着就打哪个，只打一个：',
            *times,
            '· 每个文件的螺丝孔按它那台打印机做：X1C 和 Elegoo 打出来孔偏大，所以它们的文件孔小 0.3 mm。别拿别的打印机的文件去打。都是 100 % 填充。H2S 文件设好了 Bambu PLA Silk+；X1C 和 Elegoo 文件是普通 PLA 设置，换 Silk+ 就在切片软件里把耗材改成 Silk+。',
            '· 打印好不用修、不用钻、不用锉，没有支撑要掰。',
            '· 测试条左边一排竖孔标着 15 到 22（1.5 到 2.2 mm），右边一排横孔 17 到 23：拿一颗 M2 × 8 螺丝在每排从小到大试，告诉我它最小能拧进哪个孔，我记进打印配合表。',
            '· 以前的 V1.46（只有 H2S，已并进 V1.47）、V1.45、V1.44、V1.43（M4）、V1.42 和 BatteryV2 文件都不要再打。',
            '二、要买（只有这一样）：',
            '· Crazepony 2S 3000 mAh 锂电池（Amazon B08LZ8L4YD），一块。带 XT30 主插头、白色 3 针平衡插头和一根不用的 DC5.5 线。',
            '三、从旧背包上拆下来再用（第 1 章拆）：',
            '· 船型开关（Swann 39），连着它的开关线，开关线两头各一个 XT30（插头 1 和插头 2 的开关一侧）。',
            '· DFR1202 5 V 降压板，连着它的三根线：输入线（XT30 公头）、插头 3 线（XT30 公头，去舵机）、插头 4 线（XT30 母头，去 A7Z；一公一母，插不反）。',
            '· 四颗 M2 × 6 自攻螺丝（旧框架拧在 OpenRB 盒子上的那四颗），新框架原样拧回去。',
            '四、自己的库存：',
            '· M2 自攻螺丝：M2 × 8 两颗、M2 × 6 两颗（后盖用）。',
            '· 3M 1 mm 泡沫双面胶（贴 DFR1202 和电池背面）、异丙醇和布、一小段胶布（包 DC5.5 圆头）。',
            '· HTRC B3 平衡充电器（充电用）。',
            '五、工具：细杆螺丝刀（杆径不超过 4 mm）、万用表（量新电池电压）、剪刀；重焊开关用的烙铁、焊锡、小刀、热风枪或打火机，和套得进开关线的热缩管（每个焊点一段，长约 12 mm）。',
        ],
        'warnings': ['锂电池压坏或短路会起火：装的时候不要硬塞，不要压引线；充电时人不要走开。'],
    }
    screws = [s for s in g['screws'] if s['step'] in CHAPTER_OF]
    assert {s['step'] for s in screws} == {'bv2-frame', 'bv2-cap'}, {s['step'] for s in screws}
    data = dict(schemaVersion=1, lang='zh', title='MicroDuck 电池背包 V2 M5 组装',
                subtitle='2S 3000 mAh 电池竖装，旧开关卡在后盖上，充电只插白色 3 针头',
                revision='BatteryV2-M5 (print V1.47)', units='mm', frame='x 向前，y 向左，z 向上（MicroDuck 指南坐标）',
                parts=list(body.values()) + list(bv2.values()), chapters=CHAPTERS, steps=[overview] + steps,
                cables=[], screws=screws, legend=[])
    OUT.write_text(json.dumps(data, ensure_ascii=False))
    print(json.dumps(dict(parts=len(data['parts']), steps=len(data['steps']), screws=len(screws), times=times,
                          kb=round(OUT.stat().st_size / 1024)), ensure_ascii=False))


if __name__ == '__main__':
    main()
