# Documentation style

How the docs in this repo are written. It is short on purpose: most of what
makes technical prose hard to read is a small number of habits.

## Voice

Say what the thing does, what it costs, and what breaks. Use plain sentences.
One idea per sentence. If a sentence needs a comma and a dash to survive, it is
two sentences.

Write for someone who has the board in front of them and is looking for the
answer to one question. They are not reading it for pleasure.

## Rules

1. **No em-dashes.** A full stop, or a comma, or a colon. If none of those
   works, the sentence is wrong.
2. **No semicolons.** Split it.
3. **One paragraph, one point.** Four lines is the limit. A fifth line means a
   second paragraph.
4. **No rhetorical closers.** "Which is the point", "that is what makes it a
   clock", "and two of them were bugs first" all go. End on the fact.
5. **Name the thing that acts.** Not "the gate decides" or "the box wants" but
   "the lock gate returns stratum 16", "the servo fits the rate".
6. **Numbers carry units and a source.** `30 ppm`, measured on this board.
   `400 µs`, from the code rather than measured. If the source is not known,
   say so.
7. **Present tense for what it does.** Past tense only for something that
   happened once.
8. **Tables and code blocks over prose** for anything with more than three
   items, more than three steps, or exact syntax.
9. **Link, do not repeat.** A fact belongs in one section. Other sections link
   to it.
10. **Say what breaks.** A section that only says what works has not said
    enough.

## Page template

For a README, in this order. Skip a section rather than invent content for it.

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

For a single feature, the same shape smaller: what it does, how to check it,
the knobs, the limits, the failure modes.

## Before committing a doc change

- Read it aloud. If a sentence has no place to pause, split it.
- Search for `—`, `;`, `which is`, `that is what`, `just`, `simply`, `note that`.
  Each one is either removable or a sign the sentence is doing two jobs.
- Check every number still has its unit and its source.
