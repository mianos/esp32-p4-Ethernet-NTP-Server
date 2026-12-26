#!/usr/bin/env python3
"""Check the comments in the source against docs/style.md.

A comment reports why the code is the way it is. It does not tell a story about
how it came to be, and it does not justify itself to a reviewer. This measures
the shape of a comment block: sentence length, how many sentences, total length,
em-dashes, and a list of filler that has never carried information here.

It reads the viewer and the firmware. Docstrings count, since a docstring is a
comment the interpreter hands to a reader.

Usage:
    ./tools/comment_check.py            # report
    ./tools/comment_check.py --strict   # exit 1 when anything is over a limit
"""

import re
import sys
from pathlib import Path

MAX_SENTENCE = 40   # words, as in a documentation sentence
MAX_SENTENCES = 5   # per block. More than four is an essay.
MAX_WORDS = 80      # per block. A long one is two blocks or one too many.

BANNED = [
    "note that", "worth noting", "it is worth", "essentially", "basically",
    "simply", "in other words", "actually", "as mentioned", "see above",
    "respectively", "and so on", "this makes", "the point is",
]

SOURCES = ([str(p) for p in sorted(Path("viewer").glob("*.py"))]
           + [str(p) for p in sorted(Path("viewer/static").glob("*.html"))]
           + [str(p) for pattern in ("main", "components")
              for ext in ("*.cpp", "*.h")
              for p in sorted(Path(pattern).rglob(ext))])


def prose_lines(lines):
    """Drop the lines that are a table or a list rather than a sentence.

    A comment that lays out a register map or a route table is data. Counting
    its rows as sentences would nag about a column alignment, so an indented
    block that is not part of the paragraph's own wrapping is set aside.
    """
    body = [line for line in lines]
    filled = [line for line in body if line.strip()]
    if not filled:
        return []
    width = min(len(line) - len(line.lstrip()) for line in filled)
    out = []
    for line in body:
        stripped = line[width:] if len(line) >= width else line.lstrip()
        if stripped.startswith("  ") and line.strip():
            continue
        out.append(stripped)
    return out



def blocks_python(source):
    """Docstrings, and runs of # lines, which is how a comment is written here."""
    out = []
    for m in re.finditer(r'"""(.*?)"""', source, re.S):
        # A usage example is a command, not prose. Counting it would nag about
        # the two lines that tell a reader how to run the thing.
        body = prose_lines([part for part in m.group(1).splitlines()
                            if not part.strip().startswith(("./", "$", "#"))])
        out.append((source[:m.start()].count("\n") + 1,
                    " ".join(" ".join(body).split())))
    lines = source.splitlines()
    run, start = [], 0
    for number, line in enumerate(lines, 1):
        stripped = line.strip()
        if stripped.startswith("#"):
            if not run:
                start = number
            run.append(stripped.lstrip("#"))
            continue
        if len(run) > 1:  # a single # is a label, not a comment
            out.append((start, " ".join(" ".join(prose_lines(run)).split())))
        run = []
    return out


def blocks_c(source):
    """// lines and /* */ blocks, ignoring anything inside a string."""
    out = []
    for m in re.finditer(r"/\*(.*?)\*/", source, re.S):
        # A block comment carries a leading * on its continuation lines. That
        # marker is not a word, and counting it invents long sentences.
        body = prose_lines([part.lstrip().lstrip("*").rstrip()
                            for part in m.group(1).splitlines()])
        body = " ".join(" ".join(body).split())
        if body:
            out.append((source[:m.start()].count("\n") + 1, body))
    for number, line in enumerate(source.splitlines(), 1):
        code, _, rest = line.partition("//")
        if code.count('"') % 2 and rest.strip():
            continue
        if rest.strip() and not rest.startswith("*"):
            out.append((number, rest.strip()))
    return out


def sentences(text):
    return [s.strip() for s in re.split(r"(?<=[.!?])\s+", text) if s.strip()]


def check_block(line, text, problems):
    words = text.split()
    count = len(sentences(text))
    if len(words) > MAX_WORDS:
        problems.append((len(words), "words", "line %d: %s..." % (line, text[:60])))
    if count > MAX_SENTENCES:
        problems.append((count, "sentences", "line %d: %s..." % (line, text[:60])))
    for s in sentences(text):
        n = len(s.split())
        if n > MAX_SENTENCE:
            problems.append((n, "sentence", "line %d: %s" % (line, s[:60])))
    if "\u2014" in text or re.search(r"(?<=\w)--(?=\w)", text):
        problems.append((1, "em-dash", "line %d" % line))
    low = text.lower()
    for phrase in BANNED:
        if phrase in low:
            problems.append((1, "phrase", "line %d: %s" % (line, phrase)))


def check(path):
    source = Path(path).read_text(encoding="utf-8", errors="replace")
    if path.endswith((".py",)):
        blocks = blocks_python(source)
    elif path.endswith(".html"):
        found = []
        for m in re.finditer(r"<script[^>]*>(.*?)</script>", source, re.S):
            found += blocks_c(m.group(1))
        blocks = found
    else:
        blocks = blocks_c(source)
    problems = []
    for line, text in blocks:
        if len(text.split()) < 12:
            continue
        check_block(line, text, problems)
    problems.sort(reverse=True)
    return problems


def main():
    strict = "--strict" in sys.argv
    total = 0
    for path in SOURCES:
        if not Path(path).exists():
            continue
        problems = check(path)
        total += len(problems)
        if problems or "--verbose" in sys.argv:
            print("%-34s %d over the limit" % (path, len(problems)))
            for n, kind, where in problems[:6]:
                print("   %-10s %3s  %s" % (kind, n, where))
    print("total: %d" % total)
    return 1 if (strict and total) else 0


if __name__ == "__main__":
    sys.exit(main())