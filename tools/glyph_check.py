#!/usr/bin/env python3
"""Fail on the em dash anywhere in the repo.

The other gates read comments and page prose. This reads every tracked text
file and looks for one character, U+2014, because it turns up in places the
others do not scan: string literals, shell scripts, test titles, and the
missing-value placeholders in the pages. It is the strongest single signal
that a model wrote the text, so it is banned outright rather than counted.

Usage:
    ./tools/glyph_check.py            # report per file
    ./tools/glyph_check.py --strict   # exit 1 when anything is found
"""

import subprocess
import sys
from pathlib import Path

# docs/style.md quotes the character to name the ban. That is documentation of
# the rule, not a use of it.
ALLOWED = {"docs/style.md"}

DASH = "\u2014"


def tracked():
    out = subprocess.run(["git", "ls-files"], capture_output=True, text=True, check=True).stdout
    return [line for line in out.splitlines() if line]


def main() -> int:
    strict = "--strict" in sys.argv
    hits = 0
    for rel in tracked():
        if rel in ALLOWED:
            continue
        path = Path(rel)
        try:
            text = path.read_text()
        except (UnicodeDecodeError, OSError):
            continue
        for number, line in enumerate(text.splitlines(), 1):
            if DASH in line:
                hits += 1
                print("%s:%d %s" % (rel, number, line.strip()[:70]))
    print("total: %d" % hits)
    if strict and hits:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
