"""Make ~/Downloads/zhengxia_MicroDuck_V1.47 hold all four files (Shawn 2026-11-21: "你把三种打印机的打印切片都做出来好了。
然后X one C的那个光盘和粗糙盘都做一个，一共四种"). Run after make_delivery_folder.py <release> --machines X1C,Elegoo:
- X1C/ (the pipeline's Textured PEI file) is renamed X1C-TexturedPEI/;
- X1C-CoolPlate/ gets <release>/delivery-x1c-cool/ (make_x1c_coolplate.py, passing result.json);
- H2S/ gets the V1.46 H2S file and its plate picture (same parts with the H2S holes; passing run-h2s result.json).
Every copy is sha256-checked; the list of the four files is written to <release>/run/four-files.json.

    ~/.venvs/microduck-cad/bin/python scripts/add_h2s_and_coolplate.py
"""
import hashlib, json, shutil
from pathlib import Path

REL = Path(__file__).resolve().parents[1]; VER = REL.name.split("-", 1)[1]
H2S_REL = REL.parent / "release-V1.46"
OUT = Path.home() / "Downloads" / f"zhengxia_MicroDuck_{VER}"
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert (OUT / "X1C").is_dir() and (OUT / "Elegoo").is_dir(), OUT
if (OUT / "X1C-TexturedPEI").exists(): shutil.rmtree(OUT / "X1C-TexturedPEI")
(OUT / "X1C").rename(OUT / "X1C-TexturedPEI")

res = json.loads((REL / "run-x1c-cool/Orange/result.json").read_text())
assert res["passed"] is True and sha(res["delivered"]["path"]) == res["delivered"]["sha256"]
h2s = json.loads((H2S_REL / "run-h2s/Orange/result.json").read_text())
copies = {"X1C-CoolPlate": sorted((REL / "delivery-x1c-cool").glob("*")), "H2S": sorted((H2S_REL / "delivery-h2s").glob("*"))}
for folder, srcs in copies.items():
    d = OUT / folder
    if d.exists(): shutil.rmtree(d)
    d.mkdir()
    assert any(p.name.endswith(".gcode.3mf") for p in srcs), folder
    for p in srcs:
        shutil.copy2(p, d / p.name); assert sha(p) == sha(d / p.name), p
files = sorted(str(p.relative_to(OUT)) for p in OUT.rglob("*") if p.is_file() and p.name.endswith((".gcode.3mf", ".gcode")))
assert len(files) == 4, files
rec = dict(folder=str(OUT), files={f: sha(OUT / f) for f in files},
           holes={"H2S": "V1.46 geometry: M2 pilot 1.95, clearance 2.5", "X1C/Elegoo": "V1.47 geometry: M2 pilot 1.65, clearance 2.2"})
(REL / "run/four-files.json").write_text(json.dumps(rec, indent=1) + "\n")
for p in sorted(OUT.rglob("*")):
    if p.is_file(): print(p.relative_to(OUT), p.stat().st_size)
