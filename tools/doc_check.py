#!/usr/bin/env python3
"""Check the docs against the rules in docs/style.md.

The rules are not ours. They are the measurable ones from two published guides:

  Google developer documentation style guide
    https://developers.google.com/style/highlights
    https://developers.google.com/style/paragraph-structure
    https://developers.google.com/style/sentence-structure
      - one idea per paragraph
      - "a paragraph longer than 5 or 6 sentences is often an indication that
        the paragraph is trying to convey too much information"
      - put conditions before instructions
      - bulleted lists for most lists, numbered for sequences
      - sentence case headings, serial commas, no semicolons

  ASD-STE100 Simplified Technical English, issue 5
    https://www.asd-ste100.org
      - 20 words maximum in a procedural sentence
      - 25 words maximum in a descriptive sentence
      - one instruction per sentence

Usage:
    ./tools/doc_check.py            # report
    ./tools/doc_check.py --strict   # exit 1 when anything is over a limit
"""

import re
import sys
from pathlib import Path

MAX_DESCRIPTIVE = 25   # STE descriptive sentence
MAX_PROCEDURAL = 20    # STE procedural sentence
MAX_PARA = 6           # Google: over this is "too much information"

FILES = (["README.md", "viewer/README.md"]
         + [str(p) for p in sorted(Path("docs").glob("*.md"))])


def prose(path):
    """The prose of a markdown file: no code fences, no table rows."""
    out, fence = [], False
    for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith("```"):
            fence = not fence
            continue
        if fence:
            continue
        if line.lstrip().startswith("|"):
            continue
        out.append(line)
    return out


def sentences(text):
    return [s.strip() for s in re.split(r"(?<=[.!?])\s+", text) if s.strip()]


def blocks(lines):
    """List items and headings are units of their own, not part of a paragraph."""
    out, cur = [], []
    for line in lines:
        starts = re.match(r"^(\s*)([-*]|\d+\.|#)", line)
        if starts and cur:
            out.append("\n".join(cur))
            cur = []
        if not line.strip():
            if cur:
                out.append("\n".join(cur))
                cur = []
            continue
        cur.append(line)
    if cur:
        out.append("\n".join(cur))
    return out


def check(path):
    lines = prose(path)
    problems = []

    for block in blocks(lines):
        # Bold markers glue a lead-in like "**Payload.** A body..." into one
        # sentence, because the full stop is followed by "**" rather than a space.
        text = re.sub(r"^\s*([-*]|\d+\.)\s+", "", block).replace("**", "").strip()
        if not text:
            continue
        for s in sentences(text):
            n = len(s.split())
            if n > MAX_DESCRIPTIVE:
                problems.append((n, "sentence", s.replace("\n", " ")[:100]))
        n = len(sentences(text))
        if not block.lstrip().startswith("#") and n > MAX_PARA:
            problems.append((n, "para(>6)", text.replace("\n", " ")[:100]))

    # A character inside `code` is a literal, not prose.
    text = re.sub(r"`[^`\n]*`", "", "\n".join(lines))
    for ch, name in (("\u2014", "em-dash"), (";", "semicolon")):
        for m in re.finditer(re.escape(ch), text):
            line = text[:m.start()].count("\n") + 1
            problems.append((1, name, "line %d" % line))

    problems.sort(reverse=True)
    return problems


def main():
    strict = "--strict" in sys.argv
    total = 0
    for path in FILES:
        if not Path(path).exists():
            continue
        problems = check(path)
        total += len(problems)
        long_s = sum(1 for _, k, _ in problems if k == "sentence")
        print("%-28s %d over the limit (%d long sentences)" % (path, len(problems), long_s))
        for n, kind, where in problems[:8]:
            print("   %-9s %3d  %s" % (kind, n, where))
    print("total: %d" % total)
    return 1 if (strict and total) else 0


if __name__ == "__main__":
    sys.exit(main())
