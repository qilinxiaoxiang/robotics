#!/usr/bin/env python3
"""Build train/OVERVIEW.html from train/overview.json and refuse a page that has grown or lost its evidence.

The page answers, on one screen: is the goal reached, what stands between, what is being done now and why, what each
judgement rests on, and what waits for Shawn. Every statement carries the kind of evidence under it:
  robot       a record taken on the real robot, raw data on disk
  robot_note  taken on the real robot, only a note survives (or the robot has changed since)
  sim         simulation only
  guess       not verified
History does not live here: RUNLOG.md, the contract and the archived page hold it.

Usage: python3 train/overview_build.py            build, exit 1 with the list of violations if any
       python3 train/overview_build.py --check    validate only
       python3 train/overview_build.py --dir DIR  the same for another effort's DIR/overview.json (optional "title")
"""
import html
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
if "--dir" in sys.argv:  # another effort's folder: its overview.json in, its OVERVIEW.html out, same limits
    HERE = pathlib.Path(sys.argv[sys.argv.index("--dir") + 1]).resolve()
SRC, OUT = HERE / "overview.json", HERE / "OVERVIEW.html"
DEFAULT_TITLE = "背包走路模型：一页总览"
KINDS = {"robot": ("真机记录", "ok"), "robot_note": ("真机，只剩笔记", "warn"), "sim": ("仅仿真", "sim"), "guess": ("推测，未验证", "bad")}
STATES = {"done": ("做到了", "ok"), "sim_only": ("仅仿真里做到", "sim"), "unknown": ("判不了", "warn"), "no": ("没开始", "bad")}
LIMITS = {"gap": 4, "now": 3, "asks": 2, "fact_groups": 4, "fact_items": 4, "decided_groups": 4, "decided_items": 4,
          "total_chars": 3200}
FIELD_MAX = {"need": 30, "state_text": 80, "what": 60, "why": 100, "basis": 100, "then": 80, "status": 80, "fact": 100,
             "q": 40, "a": 80, "question": 80, "option": 110, "recommend": 110, "verdict": 60, "cost": 120}


def load():
    return json.loads(SRC.read_text())


def check(d):
    bad = []

    def length(where, text, key):
        if not isinstance(text, str) or not text.strip():
            bad.append(f"{where}: empty")
        elif len(text) > FIELD_MAX[key]:
            bad.append(f"{where}: {len(text)} characters, limit {FIELD_MAX[key]}")

    def count(where, items, key, least=0):
        if not isinstance(items, list) or not least <= len(items) <= LIMITS[key]:
            bad.append(f"{where}: {len(items) if isinstance(items, list) else 'not a list'} entries, allowed {least} to {LIMITS[key]}")
            return []
        return items

    g = d.get("goal", {})
    for k in ("words", "source"):
        if not g.get(k):
            bad.append(f"goal.{k}: empty")
    if not isinstance(g.get("reached"), bool):
        bad.append("goal.reached: must be true or false")
    length("goal.verdict", g.get("verdict"), "verdict")
    for n, r in enumerate(count("gap", d.get("gap"), "gap", 1)):
        length(f"gap[{n}].need", r.get("need"), "need")
        length(f"gap[{n}].now", r.get("now"), "state_text")
        if r.get("state") not in STATES:
            bad.append(f"gap[{n}].state: one of {sorted(STATES)}")
        if r.get("kind") is not None and r.get("kind") not in KINDS:
            bad.append(f"gap[{n}].kind: null or one of {sorted(KINDS)}")
    for n, w in enumerate(count("now", d.get("now"), "now")):
        for k, key in (("what", "what"), ("why", "why"), ("pass_then", "then"), ("fail_then", "then"), ("status", "status")):
            length(f"now[{n}].{k}", w.get(k), key)
        basis = w.get("basis") or []
        if not basis:
            bad.append(f"now[{n}].basis: every action names what it rests on")
        for m, b in enumerate(basis):
            length(f"now[{n}].basis[{m}].text", b.get("text"), "basis")
            if b.get("kind") not in KINDS:
                bad.append(f"now[{n}].basis[{m}].kind: one of {sorted(KINDS)}")
            if not b.get("source"):
                bad.append(f"now[{n}].basis[{m}].source: empty")
        if not isinstance(w.get("gap"), int) or not 1 <= w["gap"] <= len(d.get("gap") or []):
            bad.append(f"now[{n}].gap: the number of the gap row this action removes")
    for n, a in enumerate(count("asks", d.get("asks"), "asks")):
        length(f"asks[{n}].question", a.get("question"), "question")
        length(f"asks[{n}].recommend", a.get("recommend"), "recommend")
        opts = a.get("options") or []
        if len(opts) < 2:
            bad.append(f"asks[{n}].options: at least two")
        for m, o in enumerate(opts):
            for k in ("do", "good", "bad"):
                length(f"asks[{n}].options[{m}].{k}", o.get(k), "option")
    groups = count("facts", d.get("facts"), "fact_groups", 1)
    for n, grp in enumerate(groups):
        if grp.get("kind") not in KINDS:
            bad.append(f"facts[{n}].kind: one of {sorted(KINDS)}")
        for m, f in enumerate(count(f"facts[{n}].items", grp.get("items"), "fact_items", 1)):
            length(f"facts[{n}].items[{m}].text", f.get("text"), "fact")
            if not f.get("source"):
                bad.append(f"facts[{n}].items[{m}].source: empty")
    for n, grp in enumerate(count("decided", d.get("decided"), "decided_groups")):
        if not grp.get("group"):
            bad.append(f"decided[{n}].group: empty")
        for m, it in enumerate(count(f"decided[{n}].items", grp.get("items"), "decided_items", 1)):
            length(f"decided[{n}].items[{m}].q", it.get("q"), "q")
            length(f"decided[{n}].items[{m}].a", it.get("a"), "a")
    length("cost", d.get("cost"), "cost")
    if not d.get("updated"):
        bad.append("updated: empty")
    total = len(text_of(d))
    if total > LIMITS["total_chars"]:
        bad.append(f"page text: {total} characters, limit {LIMITS['total_chars']}; move history to RUNLOG.md, do not shorten by dropping evidence")
    return bad


def text_of(x):
    if isinstance(x, str):
        return x
    if isinstance(x, list):
        return "".join(text_of(i) for i in x)
    if isinstance(x, dict):
        return "".join(text_of(v) for k, v in x.items() if k not in ("source", "kind", "state", "links"))
    return ""


def e(s):
    return html.escape(str(s))


def tag(kind):
    label, cls = KINDS[kind]
    return f'<span class="tag {cls}">{label}</span>'


def render(d):
    g = d["goal"]
    now = d["now"]
    no_robot = [w for w in now if not any(b["kind"] == "robot" for b in w["basis"])]
    guesses = sum(len(grp["items"]) for grp in d["facts"] if grp["kind"] == "guess")
    alarm = []
    if not g["reached"]:
        alarm.append("目标没达成")
    if no_robot:
        alarm.append(f"现在做的 {len(now)} 件事里，{len(no_robot)} 件的依据没有一条完整的真机记录")
    if guesses:
        alarm.append(f"计划还靠 {guesses} 条没验证的推测")
    if d["asks"]:
        alarm.append(f"等你定 {len(d['asks'])} 件")
    p = []
    p.append(f'<h1>{e(d.get("title", DEFAULT_TITLE))}</h1><div class="stamp">更新于 {e(d["updated"])}。只放现状；经过在 RUNLOG.md，旧版页面在归档里。</div>')
    p.append(f'<section class="goal {"okb" if g["reached"] else "badb"}"><div class="lab">你要的</div><p class="q">{e(g["words"])}</p>'
             f'<div class="src">{e(g["source"])}</div><p class="verdict"><b>达成了吗：{"达成" if g["reached"] else "没有"}。</b>{e(g["verdict"])}</p>'
             f'<p class="alarm">自检：{"；".join(alarm) if alarm else "没有要标红的"}。</p></section>')
    p.append('<section><h2>离目标还差什么（按先后）</h2><ol class="gap">')
    for r in d["gap"]:
        label, cls = STATES[r["state"]]
        p.append(f'<li><b>{e(r["need"])}</b> <span class="tag {cls}">{label}</span><div>{e(r["now"])} {tag(r["kind"]) if r.get("kind") else ""}</div></li>')
    p.append("</ol></section>")
    p.append('<section><h2>现在在做</h2>')
    if not now:
        p.append("<p>没有任务在做。</p>")
    for w in now:
        flag = "" if any(b["kind"] == "robot" for b in w["basis"]) else '<div class="flag">依据里没有一条完整的真机记录</div>'
        basis = "".join(f'<li>{tag(b["kind"])}{e(b["text"])} <span class="src">{e(b["source"])}</span></li>' for b in w["basis"])
        p.append(f'<div class="card"><b class="h">{e(w["what"])}</b>{flag}'
                 f'<div class="row"><span class="k">为什么</span><span>为了第 {w["gap"]} 条：{e(w["why"])}</span></div>'
                 f'<div class="row"><span class="k">依据</span><ul>{basis}</ul></div>'
                 f'<div class="row"><span class="k">成了</span><span>{e(w["pass_then"])}</span></div>'
                 f'<div class="row"><span class="k">不成</span><span>{e(w["fail_then"])}</span></div>'
                 f'<div class="row"><span class="k">状态</span><span>{e(w["status"])}</span></div></div>')
    p.append("</section>")
    p.append('<section><h2>等你定</h2>')
    if not d["asks"]:
        p.append("<p>现在没有。</p>")
    for a in d["asks"]:
        opts = "".join(f'<li><b>{n}．{e(o["do"])}</b><div class="good">好：{e(o["good"])}</div><div class="badt">坏：{e(o["bad"])}</div></li>'
                       for n, o in enumerate(a["options"], 1))
        p.append(f'<div class="card"><b class="h">{e(a["question"])}</b><ul class="opts">{opts}</ul><div><b>我推荐：</b>{e(a["recommend"])}</div></div>')
    p.append("</section>")
    p.append('<section><h2>我的判断靠这些事实</h2>')
    for grp in d["facts"]:
        items = "".join(f'<li>{e(f["text"])} <span class="src">{e(f["source"])}</span></li>' for f in grp["items"])
        p.append(f'<div class="fg">{tag(grp["kind"])}<ul>{items}</ul></div>')
    p.append("</section>")
    p.append('<section><h2>已经有结论的</h2>')
    for grp in d["decided"]:
        items = "".join(f'<li>{e(it["q"])} → <b>{e(it["a"])}</b></li>' for it in grp["items"])
        p.append(f'<div class="fg"><b>{e(grp["group"])}</b><ul>{items}</ul></div>')
    links = " · ".join(f'<a href="{e(href)}">{e(name)}</a>' for name, href in d.get("links", []))
    p.append(f'</section><section><h2>花费</h2><p>{e(d["cost"])}</p><p class="src">{links}</p></section>')
    return PAGE.replace("@BODY@", "\n".join(p)).replace("<title>" + DEFAULT_TITLE, "<title>" + e(d.get("title", DEFAULT_TITLE)))


PAGE = """<!doctype html>
<html lang="zh"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>背包走路模型：一页总览</title>
<link rel="icon" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 32 32'%3E%3Crect width='32' height='32' rx='7' fill='%23f2b705'/%3E%3Cpath d='M8 21c0-6 4-11 9-11 3 0 5 2 5 4h4l-4 3c0 5-3 8-8 8-3 0-6-1-6-4z' fill='%23fff'/%3E%3C/svg%3E">
<style>
:root{--bg:#f6f5f1;--card:#fff;--ink:#1d1d1b;--mute:#62615c;--line:#dedbd2;--ok:#1f7a45;--bad:#b3261e;--warn:#9a6200;--acc:#0b5cad}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.6 -apple-system,"PingFang SC","Helvetica Neue",sans-serif;overflow-wrap:anywhere}
main{max-width:820px;margin:0 auto;padding:16px 16px 48px}
h1{font-size:22px;margin:6px 0 2px}h2{font-size:17px;margin:0 0 8px}
.stamp,.src{color:var(--mute);font-size:13.5px}
section{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px 16px;margin:12px 0}
.badb{border-left:6px solid var(--bad)}.okb{border-left:6px solid var(--ok)}
.lab{font-size:13.5px;color:var(--mute)}
.q{border-left:3px solid var(--line);padding-left:10px;margin:4px 0}
.verdict{font-size:17px;margin:10px 0 4px}.alarm{color:var(--bad);margin:4px 0 0;font-size:15px}
p{margin:6px 0}ul,ol{margin:4px 0;padding-left:20px}li{margin:4px 0}
.gap>li{margin:8px 0}
.tag{display:inline-block;font-size:12.5px;font-weight:600;border-radius:6px;padding:0 7px;margin-right:6px;white-space:nowrap}
.ok{background:#e3f3e9;color:var(--ok)}.bad{background:#fbe6e4;color:var(--bad)}.warn{background:#fbf0d9;color:var(--warn)}.sim{background:#e2eefb;color:var(--acc)}
.card{border:1px solid var(--line);border-radius:10px;padding:10px 12px;margin:8px 0;background:#fcfbf8}
.card b.h{display:block;margin-bottom:4px}
.flag{display:inline-block;background:#fbe6e4;color:var(--bad);font-size:13.5px;font-weight:600;border-radius:6px;padding:1px 8px;margin:2px 0 4px}
.row{display:flex;gap:10px;margin:3px 0}.row .k{flex:0 0 3.2em;color:var(--mute);font-size:14px;padding-top:1px}.row ul{padding-left:0;list-style:none;margin:0}.row>span:last-child,.row>ul{flex:1;min-width:0}
.fg{margin:8px 0}.opts{list-style:none;padding-left:0}.good{color:var(--ok)}.badt{color:var(--bad)}
a{color:var(--acc)}
</style></head><body><main>
@BODY@
</main></body></html>
"""


def main():
    d = load()
    bad = check(d)
    if bad:
        print("overview.json is refused:")
        for b in bad:
            print("  -", b)
        return 1
    if "--check" not in sys.argv:
        OUT.write_text(render(d))
    print(f"OK: {len(text_of(d))} of {LIMITS['total_chars']} characters, {len(d['now'])} actions, {len(d['asks'])} asks")
    return 0


if __name__ == "__main__":
    sys.exit(main())
