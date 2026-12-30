# Documentation style

How the docs in this repo are written. The rules are not ours. They are the
measurable ones from two published guides, and `tools/doc_check.py` enforces
them.

## The references

- [Google developer documentation style guide](https://developers.google.com/style/highlights).
  The highlights page: second person, active voice, conditions before
  instructions, sentence case headings, numbered lists for sequences, bulleted
  lists for most other lists, serial commas.
- [Paragraph structure](https://developers.google.com/style/paragraph-structure).
  One idea per paragraph. Put the important thing first. The guide says a
  paragraph over 5 or 6 sentences is usually carrying too much.
- [Sentence structure](https://developers.google.com/style/sentence-structure).
  Mention the condition before the instruction, so a reader can skip it.
- [ASD-STE100 Simplified Technical English](https://www.asd-ste100.org), issue 5.
  The numbers: 20 words maximum in a procedural sentence, 25 in a descriptive
  one, one instruction per sentence, one meaning per word.

## The limits

| Rule | Limit | Where it comes from |
|---|---|---|
| Sentence length | 25 words, aim for 15 | ASD-STE100 |
| Instruction length | 20 words | ASD-STE100 |
| Paragraph | one idea, 6 sentences at most | Google |
| Em-dashes | none | house rule, from having overused them |
| Semicolons | none | Google, and the same reason |
| Headings | sentence case | Google |

## Checker

```console
$ ./tools/doc_check.py            # report per file
$ ./tools/doc_check.py --strict   # exit 1 if anything is over a limit
```

It reads `README.md`, `viewer/README.md` and `docs/*.md`. Code fences and table rows are skipped,
and each list item and heading counts as its own unit. It reports long
sentences, long paragraphs, em-dashes and semicolons.

## The page

The strings a user reads are held tighter than the docs. A cell on a strip is a
label, and a note is one line. `tools/ui_check.py` reads the text
nodes in `viewer/static/*.html`, and the literals `viewer/app.py` hands to the
page. It applies:

| Rule | Limit | Why |
|---|---|---|
| Sentence | 12 words | A label, not a paragraph. The page passes at 10 today. |
| Sentences per string | 2 | A note reports, it does not explain. |
| Characters per string | 90 | The rule that catches a quiet paragraph. |
| Em-dashes, semicolons | none | The house rule above. |
| Filler | banned | "note that", "essentially", "in other words", "etc.". |

```console
$ ./tools/ui_check.py            # report per file
$ ./tools/ui_check.py --strict   # exit 1 if anything is over a limit
```

Only prose is read. A string counts as prose when it has four words or more and
is mostly letters, which leaves out CSS classes, SQL and `no-store`. In
`app.py` only the literals bound for the page are read, so docstrings are not
policed.

The character limit is the one that earns its place. A note that explains what
a counter means rather than reporting it is still three short sentences, and
each of them passes a word count.

## The comments

A comment says why the code is the way it is. It does not tell how a bug was
found, and it does not argue for the design. `tools/comment_check.py` reads
`viewer/*.py`, the script blocks in `viewer/static/*.html`, and `main/**`.

| Rule | Limit | Why |
|---|---|---|
| Sentence | 40 words | A code comment carries more per sentence than a doc. |
| Sentences per block | 5 | Past that it is an essay. |
| Words per block | 80 | A longer one is two blocks, or one too many. |
| Em-dashes, `--` | none | The house rule above. |
| Filler | banned | "actually", "simply", "this makes", "the point is". |

```console
$ ./tools/comment_check.py            # report per file
$ ./tools/comment_check.py --strict   # exit 1 if anything is over a limit
```

### The em dash

`tools/glyph_check.py` fails the commit on any tracked file that contains
U+2014. There is no count and no threshold here. The character is the strongest tell
that a model wrote the text, and it turns up where the other gates do not look.
String literals, shell scripts, test titles, and the missing-value placeholders
in the pages all hide it. A placeholder is a hyphen.

Docstrings count, since a docstring is a comment the interpreter hands to a
reader. A usage example, a register map and a route table are set aside: an
indented list inside a comment is data, not prose.

## Rules that need a reader, not a script

1. **Write the sentence you mean.** The failure this repo kept producing was a
   verb doing no work: "it carries the HTTP surface". If a verb could be
   replaced by *has* or *is*, use one of those. "The PPS line gives the top of
   the second" was the same fault with *gives*.
2. **Name the thing that acts.** Not "the gate decides" but "the lock gate
   returns stratum 16".
3. **No rhetorical closers.** "Which is the point", "that is what makes it a
   clock", "and two of them were bugs first" all go. End on the fact.
4. **Numbers carry units and a source.** 30 ppm, measured on this board. 400 µs,
   from the code rather than measured. If the source is unknown, say so.
5. **Say what breaks.** A section that only says what works has not said enough.
6. **Tables over prose** for anything with more than three items or exact
   syntax. A colon followed by four clauses is a list that has not been written
   as one.
7. **Finish the sentence.** A pronoun needs its noun in the same sentence, or
   the reader has to hunt for it. "It is a bound, not an accuracy" leaves the
   *it* unnamed. Say "That dispersion figure is a bound, not a measured
   accuracy." Finish the comparison too. "A passive one works and sees less"
   leaves *sees less* hanging. Say "a passive antenna also works, with less
   sensitivity." The 25-word cap is not a licence to drop the subject.

## Page template

In this order. Skip a section rather than invent content for it.

    # name
    One paragraph: what it is, what it is made of, what it serves.

    ## What you need
    The parts, and anything that will waste an afternoon if it is missing.

    ## Wiring
    Pins, in a table. Where the table lives in the source.

    ## Build and flash
    The commands, exactly as typed.

    ## First boot
    What good looks like, as a log. Then what to do next.

    ## Configure
    Keys or commands in a table: name, default, effect.

    ## API
    Endpoints in a table: method, path, purpose.

    ## How it works
    The mechanism, for whoever has to change it. Numbers here.

    ## Limits
    What it does not do, and what it does badly.

    ## Troubleshooting
    Symptom, then cause, then fix. One line each.

    ## Layout
    Where the code is.

## Before committing a doc change

- `./tools/doc_check.py` for the docs, `./tools/ui_check.py` for the page, and
  `./tools/glyph_check.py` for the em dash in any tracked file, all three with
  `--strict`. `git config core.hooksPath .githooks` runs them on every commit.
- Read it out loud. If a sentence has no place to pause, split it.
- Search for `—`, `;`, `carries`, `gives`, `is what`, `which is what`. Each is
  either removable or a sign the sentence is doing two jobs.
