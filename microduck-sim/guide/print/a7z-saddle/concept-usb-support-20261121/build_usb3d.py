"""Self-contained 3D page (Chinese UI) for the USB shelf question, built from the guide world STLs.
Two views:
  A + charger pack   saddle V5 with the rear shelf on the Charger Pack as it is on the robot (layout F bench box, guide
                     world/rear_frame.stl, top z 43): no solid overlap, but the box's 7 V pair (pw-7v) and A7Z 5 V pair
                     (pi-lead) cross its top at z 45 into notch A, under the shelf; the tube runs that meet the shelf slab
                     are drawn red. (The 549.8 mm3 solid overlap in build_saddle.py is against the retired V1.10 box.)
  A + battery pack   the same saddle on the M3 battery backpack: nothing under the shelf
three.js r164.1 and OrbitControls are inlined with guide-kit's load_three.
    /tmp/microduck-cad-venv/bin/python build_usb3d.py      -> USB-SHELF-3D.html
"""
import base64, json, sys
from pathlib import Path
import numpy as np, trimesh

HERE = Path(__file__).resolve().parent
SAD = HERE.parent
PRINT = SAD.parent
WORLD = PRINT / 'world'
ROOT = PRINT.parents[2]
sys.path.insert(0, str(ROOT / 'guide-kit'))
from build_guide import DEFAULT_THREE, load_three  # noqa: E402

ADAPTER = ((-60.4, -14.2, 47.7), (-45.8, 12.1, 54.8))
PLUG = ((-61.1, 12.1, 47.0), (-45.2, 42.0, 55.5))
SHELF = ((-61.5, -16.0, 44.1), (-45.0, 36.0, 46.0))
ARM = ((-61.5, 14.0, 56.5), (-44.2, 34.5, 59.5))     # proposal C: arm above the plug, fused into the rear wall band (solid z 58..66)
ARM_TIP = ((-61.5, 34.5, 56.5), (-45.6, 37.5, 59.5))  # past the saddle's rounded corner, set back 0.4 behind the plug face so the tie passes in front;
# y <= 37.5 keeps 0.4 mm to the flight wing plate's root flange (y >= 37.9 above z 42.5, flight session 2026-11-21)
FOAM = ((-61.1, 14.0, 55.5), (-45.2, 37.5, 56.5))    # 1 mm foam tape between the plug top and the arm
ALL, CHG, BAT = 'abcd', 'ac', 'bd'


def load(p):
    return trimesh.load(str(p), force='mesh')


def shrink(m, target=6000):
    if len(m.faces) > target:
        try:
            m = m.simplify_quadric_decimation(face_count=target)
        except Exception:
            pass
    return m


def boxmesh(lo, hi):
    lo, hi = np.array(lo), np.array(hi)
    return trimesh.creation.box(extents=hi - lo, transform=trimesh.transformations.translation_matrix((lo + hi) / 2))


def tube(points, r=2.0):
    parts = []
    for a, b in zip(points[:-1], points[1:]):
        a, b = np.array(a, float), np.array(b, float)
        if np.linalg.norm(b - a) < 1e-6:
            continue
        parts.append(trimesh.creation.cylinder(radius=r, segment=[a, b], sections=12))
        parts.append(trimesh.creation.icosphere(subdivisions=1, radius=r).apply_translation(b))
    return trimesh.util.concatenate(parts)


saddle_v5 = load(SAD / 'build/saddle_body-world.stl')
routes = json.loads((PRINT.parent / 'content/routes.json').read_text())['routes']
cam = [p for p in routes['cam_usb'] if p[0] < 10 and p[2] < 62]
# Charger Pack = layout F bench box (world/rear_frame.stl, top z 43); its 7 V pair (pw-7v) and A7Z 5 V pair (pi-lead) cross
# the box top at z 45 (guide cable model, tube r 0.9) and drop through notch A at the front edge, under the shelf
WR = 0.9
pw7 = [p for p in routes['pw-7v'] if p[2] > 41.5]
pil = [p for p in routes['pi-lead'] if p[2] > 41.5 and p[0] < -40]
lo, hi = np.array(SHELF[0]), np.array(SHELF[1])


def split_hits(points):
    """Densify a centreline; return (clear runs, runs whose tube touches the shelf slab)."""
    P = np.array(points, float)
    Q = np.concatenate([np.linspace(a, b, 8, endpoint=False) for a, b in zip(P[:-1], P[1:])] + [P[-1:]])
    hit = ((Q[:, 0] > lo[0] - WR) & (Q[:, 0] < hi[0] + WR) & (Q[:, 1] > lo[1] - WR) & (Q[:, 1] < hi[1] + WR)
           & (Q[:, 2] + WR > lo[2]) & (Q[:, 2] - WR < hi[2]))
    runs, cur, flag = [], [Q[0]], hit[0]
    for q, h in zip(Q[1:], hit[1:]):
        cur.append(q)
        if h != flag:
            runs.append((flag, cur)); cur, flag = [q], h
    runs.append((flag, cur))
    return [r for f, r in runs if not f and len(r) > 1], [r for f, r in runs if f and len(r) > 1]


saddle_v4 = saddle_v5.slice_plane([-45.0, 0, 0], [1, 0, 0], cap=True)     # V4 = V5 without the shelf behind x -45
rib = lambda y: trimesh.creation.extrude_polygon(__import__('shapely.geometry', fromlist=['Polygon']).Polygon(
    [(-44.2, 59.0), (-56.0, 59.0), (-44.2, 66.0)]), 2.0).apply_transform(
    trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])).apply_translation([0, y + 2.0, 0])
arm = trimesh.util.concatenate([boxmesh(*ARM), boxmesh(*ARM_TIP), rib(15.0), rib(31.0)])
TIE = [[-61.7, 36.35, 46.6], [-44.7, 36.35, 46.6], [-44.7, 36.35, 59.9], [-61.7, 36.35, 59.9], [-61.7, 36.35, 46.6]]   # 2.5 mm tie, y 35.1..37.6
wires_ok, wires_hit, hit_len = [], [], 0.0
for pts in (pw7, pil):
    ok, bad = split_hits(pts)
    wires_ok += ok; wires_hit += bad
    hit_len += sum(np.linalg.norm(np.diff(np.array(r), axis=0), axis=1).sum() for r in bad)

items = [
    # name, mesh, colour, opacity, views, note
    ('外壳（左）', shrink(load(WORLD / 'shell_left.stl')), '#e8e4dc', 0.35, ALL, '机器人身体外壳'),
    ('外壳（右）', shrink(load(WORLD / 'shell_right.stl')), '#e8e4dc', 0.35, ALL, '机器人身体外壳'),
    ('OpenRB 盒子', shrink(load(WORLD / 'rear_pack.stl')), '#d8d2c4', 0.5, ALL, '身体后部的 OpenRB 盒子，两种背包都挂在它背后'),
    ('垫板', shrink(load(WORLD / 'roof_plate.stl')), '#f6c28b', 1.0, ALL, 'saddle 下面的垫板'),
    ('A7Z 主板', shrink(load(WORLD / 'sd_a7z_pcb.stl'), 3000), '#2e7d32', 1.0, ALL, 'Radxa A7Z'),
    ('散热器', shrink(load(WORLD / 'sd_heatsink_6530b.stl'), 3000), '#9aa0a6', 1.0, ALL, '6530B 散热器'),
    ('saddle（A 方案，带延长板）', shrink(saddle_v5, 9000), '#f0a050', 0.5, 'ab', 'A 方案：saddle 底板往后伸出 1.9 mm 厚的延长板（z 44.1 到 46.0），托住 USB 插头'),
    ('USB 转接头', boxmesh(*ADAPTER), '#424242', 0.55, ALL, '侧弯 USB 转接头，插在 A7Z 的 USB-C ② 上'),
    ('相机 USB-A 插头', boxmesh(*PLUG), '#212121', 0.55, ALL, '相机线自带的 USB-A 插头，插在转接头里'),
    ('相机线', tube(cam, 2.0), '#00838f', 1.0, ALL, '从头里下来的相机线'),
    ('Charger Pack 外框', shrink(load(WORLD / 'rear_frame.stl')), '#8bc34a', 0.5, CHG, 'Charger Pack 外框，顶面高 43 mm'),
    ('Charger Pack 后盖', shrink(load(WORLD / 'rear_lid.stl')), '#aed581', 0.5, CHG, 'Charger Pack 后盖'),
    ('Charger Pack 里的 PD 板', shrink(load(WORLD / 'pd5991.stl'), 2000), '#5d4037', 1.0, CHG, 'USB-C 取电板（Adafruit 5991）'),
    ('Charger Pack 里的 7 V 降压板', shrink(load(WORLD / 'xl4015_left.stl'), 2000), '#1565c0', 1.0, CHG, 'XL4015，给舵机 7 V'),
    ('Charger Pack 里的 5 V 降压板', shrink(load(WORLD / 'xl4015_right.stl'), 2000), '#1565c0', 1.0, CHG, 'XL4015，给 A7Z 5 V'),
    ('Charger Pack 顶上的两对电源线', tube(wires_ok[0], WR) if len(wires_ok) == 1 else trimesh.util.concatenate([tube(r, WR) for r in wires_ok]),
     '#7b1fa2', 1.0, 'a', '7 V 舵机线和 A7Z 5 V 线：从侧面爬上来，横过 Charger Pack 顶面，从前边的缺口钻进身体'),
    ('saddle（不带延长板）', shrink(saddle_v4, 9000), '#f0a050', 0.5, 'cd', '新提议：saddle 不要底下的延长板'),
    ('新提议：插头上方的挂臂和两根加强筋', arm, '#ef6c00', 1.0, 'cd', '挂臂从 saddle 后墙上沿伸出，3 mm 厚，在插头上方；两根筋把它和后墙连成三角，扛向上的拉力'),
    ('1 mm 泡沫胶', boxmesh(*FOAM), '#fff176', 1.0, 'cd', '插头顶面贴 1 mm 泡沫胶，再顶住挂臂'),
    ('扎带', tube(TIE, 0.6), '#212121', 1.0, 'cd', '一根 2.5 mm 宽的扎带，在 saddle 左后圆角外侧（y 35 到 37.6）把插头和挂臂绑在一起'),
    ('冲突：延长板压在这两对线上', trimesh.util.concatenate([tube(r, WR + 0.05) for r in wires_hit]), '#e53935', 1.0, 'a',
     f'红色这段线（共约 {hit_len:.0f} mm）正好在延长板下面，延长板会压住它们'),
    ('Charger Pack 顶上的两对电源线 ', trimesh.util.concatenate([tube(pw7, WR), tube(pil, WR)]), '#7b1fa2', 1.0, 'c',
     '7 V 舵机线和 A7Z 5 V 线：挂臂在插头上方，碰不到它们'),
    ('电池背包框架（M3）', shrink(load(WORLD / 'bv2_frame.stl')), '#64b5f6', 0.5, BAT, 'M3 电池背包框架，顶面高 43 mm'),
    ('电池背包后盖（M3）', shrink(load(WORLD / 'bv2_cap.stl')), '#90caf9', 0.5, BAT, 'M3 电池背包后盖'),
    ('插头 1', shrink(load(WORLD / 'bv2_plug1.stl'), 1500), '#e0c020', 1.0, BAT, '背包顶上的 XT30'),
    ('平衡插头', shrink(load(WORLD / 'bv2_balance.stl'), 1500), '#fafafa', 1.0, BAT, '电池的白色平衡插头'),
    ('DC5.5 圆头', shrink(load(WORLD / 'bv2_dc5.stl'), 1500), '#616161', 1.0, BAT, '包好的 DC5.5 圆头'),
]

parts = []
for name, m, colour, op, views, note in items:
    m = m.copy()
    m.merge_vertices()
    v = np.asarray(m.vertices, '<f4')
    f = np.asarray(m.faces, '<u4')
    parts.append(dict(name=name, color=colour, opacity=op, views=views, note=note,
                      pos=base64.b64encode(v.tobytes()).decode(), idx=base64.b64encode(f.tobytes()).decode()))

three_js, orbit_js = load_three(DEFAULT_THREE)
VIEWS = {
    'a': dict(title='A 方案 + Charger Pack', text=f'延长板（橙色）本身离 Charger Pack 顶面还有 1.1 mm，不碰外框。但 Charger Pack 的两对电源线（紫色：7 V 舵机线、A7Z 5 V 线）是横过它的顶面、从前边缺口钻进身体的，正好走在延长板下面。红色那段（约 {hit_len:.0f} mm）会被延长板压住。线必须进那个缺口，缺口就在延长板根部下面，所以改延长板形状也让不开。'),
    'b': dict(title='A 方案 + 电池背包', text='同一个 saddle 装在 M3 电池背包上：延长板在背包顶面上方 1.1 mm，下面没有线也没有插头，没有冲突。所以 A 方案只在装电池背包时成立。'),
    'c': dict(title='新提议 + Charger Pack', text='saddle 底下不加延长板，改成在插头上方从后墙上沿伸出一根挂臂（深橙色），两根筋把它和后墙连成三角。插头顶面贴 1 mm 泡沫胶顶住挂臂，再用一根 2.5 mm 宽的扎带在 saddle 左后圆角外侧把插头和挂臂绑在一起。挂臂和扎带都不超出 y 37.5，离飞行背包机翼根部还有 0.4 mm。线往上、往后的拉力走挂臂，不再撬 USB 口。下面的电源线（紫色）完全碰不到。'),
    'd': dict(title='新提议 + 电池背包', text='同一个 saddle 装在电池背包上也一样：挂臂只在插头上方，和背包、插头、线都不碰。换背包时插头和扎带都不用动。'),
}
data = json.dumps(dict(parts=parts, views=VIEWS), ensure_ascii=False)

html = """<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>USB 托板 3D</title>
<link rel="icon" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 16 16'%3E%3Crect x='2' y='6' width='12' height='5' rx='1' fill='%23f0a050'/%3E%3C/svg%3E">
<style>
html,body{margin:0;height:100%;background:#fafafa;color:#222;font-family:-apple-system,"PingFang SC",sans-serif}
#app{display:flex;height:100%}
#view{flex:1;position:relative;min-width:0}
canvas{display:block}
#side{width:340px;min-width:0;overflow:auto;border-left:1px solid #ddd;background:#fff;padding:14px 16px;box-sizing:border-box}
h1{font-size:17px;margin:0 0 10px}
.tabs button{font-size:15px;margin:0 6px 6px 0;padding:7px 10px;border:1px solid #bbb;background:#fff;border-radius:6px;cursor:pointer}
.tabs button.on{background:#f0a050;border-color:#c97a2a;color:#fff}
#desc{font-size:15px;line-height:1.55;margin:8px 0 12px}
.row{display:flex;align-items:center;gap:8px;font-size:14px;margin:4px 0}
.sw{width:14px;height:14px;border-radius:3px;flex:none;border:1px solid #0002}
#pick{font-size:14px;color:#444;min-height:40px;background:#f4f4f4;padding:8px;border-radius:6px}
.hint{font-size:13px;color:#666;margin-top:10px}
@media (max-width:760px){#app{flex-direction:column}#view{height:58vh;flex:none}#side{width:100%;border-left:none;border-top:1px solid #ddd}}
</style></head><body><div id="app"><div id="view"></div><div id="side">
<h1>Saddle 延长板和两种背包</h1><div class="tabs" id="tabs"></div><div id="desc"></div>
<div id="pick">点一个零件看它是什么</div><div id="legend"></div>
<div class="hint">拖动旋转，滚轮缩放，右键拖动平移。坐标：x 向前，y 向左，z 向上（mm）。</div></div></div>
<script>__THREE__</script><script>__ORBIT__</script>
<script>
const DATA=__DATA__;
const view=document.getElementById('view');
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));
view.appendChild(renderer.domElement);
const scene=new THREE.Scene();scene.background=new THREE.Color('#fafafa');
const cam=new THREE.PerspectiveCamera(35,1,1,3000);cam.up.set(0,0,1);
cam.position.set(-150,100,80);
const ctl=new OrbitControls(cam,renderer.domElement);ctl.target.set(-52,8,44);ctl.update();
scene.add(new THREE.HemisphereLight(0xffffff,0x888888,1.6));
const dl=new THREE.DirectionalLight(0xffffff,1.6);dl.position.set(-200,150,300);scene.add(dl);
function dec(b,T){const s=atob(b),u=new Uint8Array(s.length);for(let i=0;i<s.length;i++)u[i]=s.charCodeAt(i);return new T(u.buffer);}
const meshes=[];
for(const p of DATA.parts){const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.BufferAttribute(dec(p.pos,Float32Array),3));
 g.setIndex(new THREE.BufferAttribute(dec(p.idx,Uint32Array),1));g.computeVertexNormals();
 const m=new THREE.Mesh(g,new THREE.MeshStandardMaterial({color:p.color,transparent:p.opacity<1,opacity:p.opacity,roughness:0.7,metalness:0.05,depthWrite:p.opacity>=1}));
 m.userData=p;scene.add(m);meshes.push(m);
 const e=new THREE.LineSegments(new THREE.EdgesGeometry(g,35),new THREE.LineBasicMaterial({color:0x000000,transparent:true,opacity:0.18}));m.add(e);}
const tabs=document.getElementById('tabs');let cur='a';
function show(k){cur=k;for(const m of meshes)m.visible=m.userData.views.includes(k);
 document.getElementById('desc').textContent=DATA.views[k].text;
 for(const b of tabs.children)b.classList.toggle('on',b.dataset.k===k);
 const lg=document.getElementById('legend');lg.innerHTML='';
 for(const p of DATA.parts){if(!p.views.includes(k))continue;const r=document.createElement('div');r.className='row';
  r.innerHTML='<span class="sw" style="background:'+p.color+'"></span>';r.appendChild(document.createTextNode(p.name));lg.appendChild(r);}}
for(const k of Object.keys(DATA.views)){const b=document.createElement('button');b.textContent=DATA.views[k].title;b.dataset.k=k;b.onclick=()=>show(k);tabs.appendChild(b);}
const ray=new THREE.Raycaster(),mp=new THREE.Vector2();let down=null;
renderer.domElement.addEventListener('pointerdown',e=>{down=[e.clientX,e.clientY];});
renderer.domElement.addEventListener('pointerup',e=>{if(!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>4)return;
 const r=renderer.domElement.getBoundingClientRect();mp.set((e.clientX-r.left)/r.width*2-1,-(e.clientY-r.top)/r.height*2+1);
 ray.setFromCamera(mp,cam);const hit=ray.intersectObjects(meshes.filter(m=>m.visible),false)[0];
 document.getElementById('pick').textContent=hit?hit.object.userData.name+'：'+hit.object.userData.note:'点一个零件看它是什么';});
function size(){const w=view.clientWidth,h=view.clientHeight;renderer.setSize(w,h);cam.aspect=w/h;cam.updateProjectionMatrix();}
addEventListener('resize',size);size();show('a');document.body.dataset.sw=document.documentElement.scrollWidth+'/'+innerWidth;
(function loop(){requestAnimationFrame(loop);renderer.render(scene,cam);})();
</script></body></html>"""
html = html.replace('__THREE__', three_js).replace('__ORBIT__', orbit_js).replace('__DATA__', data.replace('</', '<\\/'))
out = HERE / 'USB-SHELF-3D.html'
out.write_text(html, encoding='utf-8')
print(out, f'{len(html) / 1e6:.1f} MB', f'wire length under the shelf {hit_len:.1f} mm in {len(wires_hit)} runs')
