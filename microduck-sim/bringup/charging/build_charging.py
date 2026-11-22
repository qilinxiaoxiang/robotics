#!/usr/bin/env python3
"""Build the self-contained CHARGING.html (battery and charger quick reference).

Inlines photos/*.jpg into template.html as data URIs and writes CHARGING.html
next to this script and into the guide server folder.
"""
import base64
import re
import shutil
from pathlib import Path

HERE = Path(__file__).resolve().parent
GUIDE = HERE.parents[1] / "build-pack-20260913/redesign-20260913/leg-guide-20261006"


def main() -> None:
    html = (HERE / "template.html").read_text(encoding="utf-8")

    def inline(m: re.Match) -> str:
        data = (HERE / "photos" / f"{m.group(1)}.jpg").read_bytes()
        return "data:image/jpeg;base64," + base64.b64encode(data).decode()

    html, n = re.subn(r"\{\{img:([a-z0-9_]+)\}\}", inline, html)
    out = HERE / "CHARGING.html"
    out.write_text(html, encoding="utf-8")
    shutil.copy2(out, GUIDE / "CHARGING.html")
    print(f"wrote {out} ({out.stat().st_size} bytes, {n} images) and copied to {GUIDE}")


if __name__ == "__main__":
    main()
