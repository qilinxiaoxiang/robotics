"""Render one stage's Chinese sheet (sheet_zh in TRAIN-CONTRACT.json) as a one-page HTML for Shawn to approve.

Usage, from the flight-20261110 folder: python3 train/sheet_build.py B2R   ->  train/SHEET-B2R.html
The page shows only what the contract holds; edit the contract, never the page.
"""
import html
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
ICON = ("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 32 32'%3E%3Crect width='32' height='32' "
        "rx='7' fill='%23f2b705'/%3E%3Cpath d='M8 21c0-6 4-11 9-11 3 0 5 2 5 4h4l-4 3c0 5-3 8-8 8-3 0-6-1-6-4z' fill='%23fff'/%3E%3C/svg%3E")
CSS = """
:root{--bg:#f6f5f1;--card:#fff;--ink:#1d1d1b;--mute:#62615c;--line:#dedbd2;--ok:#1f7a45;--bad:#b3261e;--warn:#9a6200}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.65 -apple-system,"PingFang SC","Helvetica Neue",sans-serif;overflow-wrap:anywhere}
main{max-width:820px;margin:0 auto;padding:16px 16px 48px}
h1{font-size:21px;margin:6px 0 2px}h2{font-size:16.5px;margin:0 0 6px}
.stamp{color:var(--mute);font-size:13.5px}
section{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px 16px;margin:12px 0}
.ok{border-left:6px solid var(--ok)}.bad{border-left:6px solid var(--bad)}.warn{border-left:6px solid var(--warn)}
p{margin:6px 0}ol,ul{margin:4px 0;padding-left:22px}li{margin:6px 0}
"""
BLOCKS = [("does", "这一单做什么", ""), ("does_not", "不做什么", ""), ("your_part", "要你做的", "warn"),
          ("risks", "风险，先说在前面", "bad"), ("steps", "步骤", ""), ("prediction", "做之前我写下的预测", ""),
          ("pass", "怎样算过", "ok"), ("kill", "怎样当场停", "bad"), ("budget", "花费", "")]


def body(value) -> str:
    if isinstance(value, list):
        return "<ul>" + "".join(f"<li>{html.escape(str(item))}</li>" for item in value) + "</ul>"
    return f"<p>{html.escape(str(value))}</p>"


def main() -> None:
    stage_id = sys.argv[1]
    contract = json.loads((HERE.parent / "TRAIN-CONTRACT.json").read_text())
    stage = next(s for line in contract["lines"] for s in line["stages"] if s["id"] == stage_id)
    sheet = stage["sheet_zh"]
    parts = [f"<h1>{html.escape(sheet['title'])}</h1>",
             f"<div class='stamp'>试验单 {html.escape(stage_id)}，状态：{html.escape(stage['status'])}。"
             "你批之前，机器人上不放任何东西。内容来自合同文件，改合同再重新生成。</div>"]
    for key, title, tone in BLOCKS:
        if key in sheet:
            parts.append(f"<section class='{tone}'><h2>{title}</h2>{body(sheet[key])}</section>")
    page = ("<!doctype html>\n<html lang='zh'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width, initial-scale=1'>"
            f"<title>{html.escape(sheet['title'])}</title><link rel='icon' href=\"{ICON}\"><style>{CSS}</style></head><body><main>"
            + "\n".join(parts) + "</main></body></html>\n")
    out = HERE / f"SHEET-{stage_id}.html"
    out.write_text(page)
    print(f"wrote {out} ({len(page)} bytes)")


if __name__ == "__main__":
    main()
