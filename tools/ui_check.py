#!/usr/bin/env python3
"""Check the strings a user reads against the UI limits in docs/style.md.

doc_check.py reads the docs. This reads the page: the text nodes in the static
markup and the string literals the scripts assign to something the user sees.
The two hold different limits, because a label on a strip is not a paragraph
in a manual, and the failure mode is the same in both: a sentence that explains
instead of reporting.

Only prose is checked. A string is prose when it is mostly words and long
enough to be a sentence, which leaves out 'no-store', 'application/json' and
every CSS class name in the file.

Usage:
    ./tools/ui_check.py            # report per file
    ./tools/ui_check.py --strict   # exit 1 when anything is over a limit
"""

import re
import sys
from pathlib import Path

MAX_SENTENCE = 12   # words. A strip cell is a label, not a paragraph.
MAX_SENTENCES = 2   # per string. A note is one line, not three.
MAX_CHARS = 90      # per string, so a note cannot become a paragraph quietly.

# Phrases that have never carried information in this UI.
BANNED = [
    "note that", "worth noting", "it is worth", "essentially", "basically",
    "simply", "in other words", "actually", "as mentioned", "see above",
    "described above", "respectively", "etc.", "and so on",
]

FILES = ([str(p) for p in sorted(Path("viewer/static").glob("*.html"))]
         + ["viewer/app.py"])

SCRIPT = re.compile(r"<script[^>]*>(.*?)</script>", re.S)
STYLE = re.compile(r"<style[^>]*>(.*?)</style>", re.S)
TAG = re.compile(r"<[^>]+>")
# A string literal: single, double or back quoted. Back quotes may hold ${...}.
LITERAL = re.compile(r"'((?:\\.|[^'\\])*)'|\"((?:\\.|[^\"\\])*)\"|`((?:\\.|[^`\\])*)`", re.S)
WORD = re.compile(r"[A-Za-z][A-Za-z'-]*")
# In app.py only the strings bound for the page are checked. SQL, config keys
# and docstrings are prose too, and none of it is read by a user of the page.
PY_SINKS = re.compile(
    r"""notes\.append\(|"name":|"why":|"headline"|RESET_REASONS|"error": """)
CODEY = re.compile(r"[{}()<>=;]|querySelector|createElement|classList|function|=>|var\(|px;|#[0-9a-f]{3}")


def literals(source):
    """Every string literal, with directly concatenated neighbours joined."""
    out, pos = [], 0
    text = source
    while pos < len(text):
        m = LITERAL.search(text, pos)
        if not m:
            break
        pos = m.end()
        raw = m.group(1) or m.group(2) or m.group(3) or ""
        # `${expr}` is a hole, not prose; the words around it are.
        raw = re.sub(r"\$\{[^}]*\}", " ", raw)   # a JS hole
        raw = re.sub(r"\{[^}]*\}", " ", raw)       # and a Python f-string hole
        raw = re.sub(r"\\[nrt]", " ", raw)
        # Join "a bit " + "of string" before looking at it.
        tail = re.match(r"\s*\+\s*", text[pos:])
        if tail:
            nxt = LITERAL.match(text, pos + tail.end())
            if nxt:
                more = nxt.group(1) or nxt.group(2) or nxt.group(3) or ""
                raw += " " + re.sub(r"\$\{[^}]*\}", " ", more)
                pos = nxt.end()
        out.append((text[:m.start()].count("\n") + 1, raw))
    return out


def is_prose(raw):
    words = WORD.findall(raw)
    if len(words) < 4:
        return False
    letters = sum(len(w) for w in words)
    if letters / max(1, len(raw.strip())) < 0.6:
        return False
    return not CODEY.search(raw)


def sentences(text):
    return [s.strip() for s in re.split(r"(?<=[.!?])\s+", text) if s.strip()]


def check_string(line, raw, problems):
    text = " ".join(raw.split())
    if not text:
        return
    for s in sentences(text):
        n = len(s.split())
        if n > MAX_SENTENCE:
            problems.append((n, "sentence", "line %d: %s" % (line, s[:70])))
    count = len(sentences(text))
    if count > MAX_SENTENCES:
        problems.append((count, "sentences", "line %d: %s" % (line, text[:70])))
    if len(text) > MAX_CHARS:
        problems.append((len(text), "chars", "line %d: %s" % (line, text[:70])))
    low = text.lower()
    for phrase in BANNED:
        if phrase in low:
            problems.append((1, "phrase", "line %d: %s" % (line, phrase)))
    # A lone em dash is a placeholder for an unknown value, not punctuation.
    if WORD.findall(text) or len(text.split()) > 1:
        for ch, name in (("\u2014", "em-dash"), (";", "semicolon")):
            if ch in text:
                problems.append((1, name, "line %d" % line))


PY_KEY = re.compile(r'"(?:name|why|headline|error)"\s*:\s*$')


def check_python(source):
    """The literals that reach the page, on a sink line or under a sink key.

    The dict entries in build() put the key on one line and the string on the
    next, so a key ends a line as well as sitting beside its value.
    """
    problems = []
    lines = source.splitlines()
    for number, line in enumerate(lines, 1):
        before = PY_KEY.search(lines[number - 2]) if number > 1 else None
        if not (PY_SINKS.search(line) or before):
            continue
        for _, raw in literals(line):
            if is_prose(raw):
                check_string(number, raw, problems)
    return problems


def check(path):
    source = Path(path).read_text(encoding="utf-8", errors="replace")
    problems = []
    if path.endswith(".py"):
        found = check_python(source)
        found.sort(reverse=True)
        return found
    # The static markup: text the page shows before any script runs.
    static = SCRIPT.sub(" ", source)
    static = TAG.sub("\n", STYLE.sub(" ", static))
    for index, chunk in enumerate(static.split("\n")):
        raw = " ".join(chunk.split())
        if is_prose(raw):
            # The line number is the one in the script-less copy, which is close
            # enough to find it: the text is a heading or a note, not code.
            check_string(source[:source.find(chunk[:40])].count("\n") + 1
                         if chunk[:40] in source else index + 1, raw, problems)
    # The script: literals bound for textContent, title, or a cell helper.
    for block in SCRIPT.findall(source):
        for line, raw in literals(block):
            if is_prose(raw):
                check_string(line, raw, problems)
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
        print("%-28s %d over the limit" % (path, len(problems)))
        for n, kind, where in problems[:10]:
            print("   %-10s %3s  %s" % (kind, n, where))
    print("total: %d" % total)
    return 1 if (strict and total) else 0


if __name__ == "__main__":
    sys.exit(main())