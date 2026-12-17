#!/usr/bin/env python3
"""Embed web/index.html into the firmware as a C array (net/web_page.h).

Run after every change to index.html, then rebuild the firmware:
    python firmware/src/comm/web/make_web_page.py
"""
from pathlib import Path

here = Path(__file__).resolve().parent
html = (here / "index.html").read_bytes()
out = here.parent / "net" / "web_page.h"

lines = [
    "// web_page.h - generated from web/index.html by web/make_web_page.py. Do not edit.",
    "#pragma once",
    "#include <stdint.h>",
    "",
    f"static const uint32_t web_page_len = {len(html)};",
    "static const uint8_t web_page[] = {",
]
for i in range(0, len(html), 20):
    lines.append("    " + ", ".join(f"0x{b:02x}" for b in html[i:i + 20]) + ",")
lines.append("};")
out.write_text("\n".join(lines) + "\n", encoding="ascii")
print(f"wrote {out} ({len(html)} bytes of HTML)")
