#!/usr/bin/env python3
"""Contract tests for the viewer's cursors. Two halves.

The static half reads the pages and refuses a fetch that could build a bad URL.
The dynamic half talks to a running viewer and pins what `since` means,
including the trap that broke the range buttons: a cursor taken from one window
answers a longer span with the tail of the old window, so a range change has to
be a whole fetch.

Usage:
    ./tools/cursor_check.py                     # static half only
    ./tools/cursor_check.py http://127.0.0.1:8765

Exit 1 on any failure.
"""

from __future__ import annotations

import json
import re
import sys
import urllib.error
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
STATIC = HERE.parent / "viewer" / "static"

# A fetch URL is safe when it is built by the one helper, or when it is a
# literal that opens its own query.
SAFE = re.compile(r"urlFor\(|request\.url|\.url\b")
LITERAL = re.compile(r"`([^`]*)`")


def fetch_sites(source: str) -> list[str]:
    """The first argument of every `await fetch(` in a page."""
    out = []
    for match in re.finditer(r"await fetch\(", source):
        start = match.end()
        depth = 0
        template = False
        for i in range(start, len(source)):
            char = source[i]
            if template:
                if char == "`":
                    template = False
            elif char == "`":
                template = True
            elif char in "([{":
                depth += 1
            elif char in ")]}":
                if depth == 0:
                    break
                depth -= 1
            elif depth == 0 and char == ",":
                break
        out.append(source[start:i])
    return out


def static_half() -> list[str]:
    """Every fetch URL the pages build, checked without a browser."""
    failures = []
    pages = sorted(STATIC.glob("*.html"))
    if not pages:
        return [f"no pages found under {STATIC}"]
    for page in pages:
        for site in fetch_sites(page.read_text(encoding="utf-8")):
            if SAFE.search(site):
                continue
            for literal in LITERAL.findall(site):
                # An ampersand is only legal once a question mark has opened
                # the query. This is the shape that shipped as a bare
                # /api/snapshot&since= and 404ed every poll but the first.
                if "&" in literal and "?" not in literal.split("&", 1)[0]:
                    failures.append(f"{page.name}: fetch with an unopened query: {literal}")
                if re.search(r"[&?]\s*$", literal):
                    failures.append(f"{page.name}: fetch ends on a separator: {literal}")
    return failures


class Viewer:
    def __init__(self, base: str) -> None:
        self.base = base.rstrip("/")

    def get(self, path: str):
        with urllib.request.urlopen(self.base + path, timeout=30) as handle:
            return json.loads(handle.read())


def dynamic_half(viewer: Viewer) -> list[str]:
    """What `since` means, and the trap that a range change is a whole fetch."""
    failures = []

    def require(name: str, condition: bool, detail: str = "") -> None:
        if not condition:
            failures.append(f"{name}{': ' + detail if detail else ''}")

    for path, key, spans in (("/api/history", "samples", (300, 3600)),
                             ("/api/long", "series", (300, 3600))):
        short = viewer.get(f"{path}?span={spans[0]}")
        points = short[key]
        require(f"{path} returns points", len(points) > 1, f"{len(points)} points")
        require(f"{path} reports a floor", short.get("since") is not None)

        # A cursor answers with the tail, plus the point it names again.
        mid = points[len(points) // 2]["t"]
        tail = viewer.get(f"{path}?span={spans[0]}&since={mid}")[key]
        require(f"{path} cursor drops the past",
                all(p["t"] >= mid for p in tail), f"{len(tail)} points before the cursor")
        require(f"{path} cursor repeats its own point",
                any(p["t"] == mid for p in tail), "the cursor point was not resent")

        # A longer span with no cursor reaches further back. Both answers hold
        # about the same number of points, because both are bucketed down to a
        # fixed count, so the width is what has to grow, not the count.
        long = viewer.get(f"{path}?span={spans[1]}")
        wide = long[key][-1]["t"] - long[key][0]["t"] if len(long[key]) > 1 else 0
        narrow = points[-1]["t"] - points[0]["t"] if len(points) > 1 else 0
        require(f"{path} longer span is wider", wide > narrow, f"{wide:.0f}s vs {narrow:.0f}s")

        # The trap. A cursor taken from the short window answers the long span
        # with the tail of the short one, which is why the page has to drop the
        # cursor when the range changes.
        trapped = viewer.get(f"{path}?span={spans[1]}&since={mid}")[key]
        require(f"{path} a stale cursor on a wider span is the trap",
                len(trapped) <= len(points), f"{len(trapped)} points came back")

    snap = viewer.get("/api/snapshot")
    require("snapshot has satellites", isinstance(snap.get("sats"), list))
    stamp = snap.get("polled_at")
    delta = viewer.get(f"/api/snapshot?since={stamp}")
    require("snapshot delta is not a reset", delta.get("reset") is False)
    require("snapshot delta carries changed paths", "changed" in delta)
    stale = viewer.get("/api/snapshot?since=1")
    require("a stale snapshot cursor comes back whole", "changed" not in stale)
    require("a stale cursor has no reset key", "reset" not in stale)
    return failures


def main() -> int:
    targets = [a for a in sys.argv[1:] if not a.startswith("-")]
    failures = static_half()
    static_count = len(failures)
    for line in failures:
        print(f"FAIL {line}")
    if targets:
        viewer = Viewer(targets[0])
        # Counted in the total, so a failing dynamic half cannot pass the gate.
        failures.extend(dynamic_half(viewer))
        for line in failures[static_count:]:
            print(f"FAIL {line}")
        print(f"dynamic half against {viewer.base}")
    else:
        print("dynamic half skipped, pass a viewer URL to run it")
    print(f"total: {len(failures)}")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())