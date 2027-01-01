# esp32p4-ntp sky view

A local page for the P4 timing box: satellite sky plot, receiver health, signal
and framing counters, and long-term charts. It reads the box's own JSON and draws
it. It does not configure anything.

![the full page: sky plot, satellite table, stability, long-term charts, health and receiver](preview.png)

The top of the page against a live box:

![the top of the page: sky plot, satellites and stability](preview-top.png)

Long-term offset, lag and servo rate, with span buttons from 5 min to 30 d:

![long-term charts](long-term.png)

Health: fix, clock, PPS age, uptime, heap and the counter summary:

![the health panel](health.png)

Receiver, servo and sparkline detail:

![receiver and servo detail](receiver.png)

The `/clients` page tracks usage over time, per bucket and per client:

![the clients page: summary, charts, top clients, networks, bad actors and the hot table](clients.png)

The top of the clients page:

![the top of the clients page: summary strip, queries per bucket, distinct clients](clients-top.png)

It lives here rather than in its own repository because it reads this firmware's
JSON: a field renamed in `web_server.cpp` breaks it.

## Clients

The Clients panel reads `/clients` from the box on the same poll as the
other views. It lists active hot-table rows first, then current-minute rate
and total queries. A row unseen for `CLIENT_IDLE_S` seconds is idle: it is
faded and sorted below active rows. Its frozen mirror per-minute counter is
treated as zero once the row has not been observed in the current minute.
The summary strip shows the approximate distinct count, active and tracked
entries, cumulative outcomes and evictions. Each row adds the announcing
ASN, country and prefix, plus reverse DNS, beside the address and its NTP
outcome counts.

### The row

The row shows the poll exponent range and the last exponent. It shows a
rolling 15-minute queries-per-minute rate and behaviour flags for faults and
fast or bursty polling. The fast flag compares the rate with what the
client's own fastest poll exponent allows. A legitimate 16-second or
32-second poll is not flagged. A malformed row also gets a "Malformed
detail" text block in the live table. It gives the reason split, the
(version, mode) pairs seen, and the last rejected packet's length and
leading bytes.

The reasons are NTPv1 non-client, another bad version, a wrong mode, and a
frame that is too short. The block is rebuilt on every poll with the row, so
it is recycled whenever the viewer pulls the mirror.

### Recent counts and flags

The board's per-source counters are lifetime. The viewer computes recent
counts from its 5-minute usage bins over the rolling window:
`malformed_15m`, `kod_15m`, `limited_15m` and `failed_15m`. A flag needs a
recent count, so one old KOD does not stay lit for the life of the table
entry. Control requests are the exception: a mode 6 packet is a config probe
and one is worth showing whenever it arrived. The malformed flag and red
detail block stay lit only while recent malformed traffic is present. A row
with only lifetime malformed is muted and says "none recent".

If the history cannot be read, the lifetime count is used rather than hiding
the fault. The detail reason split and sample remain the board's lifetime
evidence.

### Enrichment

Enrichment is optional and cached per address. It uses Team Cymru's DNS origin
service and a reverse lookup. Without `dnspython` or without network access the
counts and addresses still render and the network columns stay empty. A slow
lookup never delays the snapshot. No client address is sent anywhere except
those DNS lookups.

### Source and masking

The board endpoint is read-only and reports `epoch`, `seq` and its age. If the
box still runs firmware without `/clients`, the page keeps the other panels and
says the client table is unavailable. The viewer uses `/clients` for its
bootstrap and resync and `/clients/events` for normal incremental updates.

The full address is shown by default. When the page is public, set
`CLIENT_IPS=masked` to show the IPv4 `/24` or IPv6 `/64` prefix in the panel.
The full address stays in memory for enrichment and in `/clients`.

### Running

    ./setup.sh          # once
    ./run.sh            # http://127.0.0.1:8765/

`BOX_HOST` points it at another box. See [Environment](#environment).

## Hot table mirror

The viewer keeps a full mirror of the board's current 8,000-entry hot table in
memory. Normal polling is incremental. The consumer sends the last sequence it
applied, the device clears events up to that cursor and returns the next page of
sequenced table changes. Each event carries the complete row after the update
and, when an insertion evicted another source, that evicted address. The viewer
upserts or removes rows in sequence order.

Repeated updates for one source are coalesced on the board. The event exposes
`first_seq`, `seq` and `updates`, and the response reports the cumulative
`coalesced` count. The viewer stores those in the mirror metadata as
`coalesced`, `last_events` and `last_updates`. Sequence gaps are normal after
coalescing or an eviction. `gap` means the cursor is ahead or an unacknowledged
event was overwritten.

The full table is read only on startup, after an epoch change or after a `gap`.
The board has no published snapshot copy. `/clients?top=0` reads the live table
under its lock and streams the JSON. The change queue holds 1,000 events and at
most one pending event per source. If the viewer falls behind farther than
that, the response reports a gap and the viewer resynchronises with
`/clients?top=0`. The same full-table path is used for a box running older
firmware that only has the old event endpoint.

The main page shows the top `CLIENT_TOP` rows. The mirror is served at
`/api/clients` and `/api/hot-table`. The `Hot table mirror` section on the
`/clients` page asks for `CLIENT_LIVE_TOP` rows, 200 by default. The board's
table runs to several thousand and most are long-idle scanners. The rows are
the busiest ones, from the top of the ranking the page sorts by.

The sky view reads `/api/snapshot`. It carries the client headline only, not
the rows. Those come from `/api/clients` on the same cursor. Embedding the rows
in the snapshot made it 68 percent larger.

The snapshot answers a `since` cursor. A caller sends the `polled_at` it holds
and gets the paths that moved since then. The paths are dotted, so the caller
splits one string rather than walking a tree. The viewer keeps `SNAPSHOT_KEEP`
snapshots to diff against. A stamp outside that ring comes back whole.

The satellite rows are in the snapshot, trimmed to the eight fields the page
draws. They travel as rows keyed on the constellation and the SV. Every
constellation numbers from one, so the SV alone would pair rows across systems.
Elevation and azimuth hold still for minutes. A row that moved usually carries
a pseudorange residual and nothing else.

Both chart windows answer a `since` cursor as well. `/api/history` and
`/api/long` return the points from the newest one the caller holds. The point
at that second comes back again, because its mean may still be moving. A range
button starts a new window, so the page drops what it held.

`/api/clients` answers with a whole table, or with a delta. A caller sends the
`seq` it last saw as `since`. The viewer replies with the rows that moved, the
addresses that left and the display order of the page. It also carries the
rates and flags that move with the clock.

A caller with no
cursor, one ahead of the mirror, or one behind the change ring gets the whole
table with `reset` set. A delta that has not moved since the last one is
answered with a 304 against its `ETag`. The rate column drifts with the rolling
window, so a drifting rate breaks the 304. It then arrives as a list per
address rather than as the whole table.

The page keeps the rows it has been sent and draws its own page from them.
A size it has not fetched costs one download, and a click back to a size it
has is free.

`/api/clients?top=40` returns a slice. The mirror metadata carries `epoch`,
`seq` (the applied cursor), `observed_at`, `age_s`, `stale`, `rows`,
`restored`, `reset`, `coalesced`, `last_events` and `last_updates`. Each row
adds `idle`, `malformed_15m` and a `per_minute` value zeroed when the row is
idle or was not seen in the current minute.

The latest full mirror is persisted in the `client_mirror` table at most every
`MIRROR_SAVE_S` seconds. On viewer startup the saved mirror is restored before
the first poll, then the cursor is used to fetch only events since that point.
A source inserted and evicted entirely while the viewer is disconnected is not
in the next mirror unless its event survived the queue. This is a mirror of the
current table, not a permanent inventory.

## Client usage page

`/clients` is the dedicated client usage page. It shows queries per bucket with
outcome colours. It also shows active and approximate distinct clients, the top
clients and top ASNs in the window, and the live table. The range buttons cover
1 hour, 6 hours, 24 hours and 7 days. The main page's Clients panel has a link
to it.

The page reads two endpoints. `/api/client-history` returns the buckets, the
summary and the two top tables, and all of it comes from the viewer's own
history. `/api/clients` returns the live table. The two run on separate
timers, because the history is two grouped aggregations over the bins and does
not belong on a 10-second refresh. `/api/client-usage` still returns both in
one payload, for anything that wants them together.

Every `CLIENT_RECORD_S` seconds the viewer writes a cumulative
summary row to `client_samples` and compares each live source with
`client_state`. Only the increase is added to the current 5-minute
`client_usage` bin. A new source's counts are spread across the bins its
first and last seen uptime cover. That keeps a short burst in the history
and stops a long-lived source becoming a fake burst.

A sample that arrives much later than the last one carries a delta covering
the whole gap. That delta is spread across the bins the gap covers rather than
charged to the one bin it lands in. Past `CLIENT_GAP_DROP_S` the traffic
cannot be placed at all, so it is not written.

The same bins supply
the recent malformed count used to separate active malformed traffic from a
lifetime count.

A board reboot, which changes the `epoch`, is kept as new usage. A source
that was evicted and came back is recognised by its counters going
backwards.

Each bin also keeps the fastest and slowest poll exponent the source declared.
That lets a query tell a one-minute poller from a one-hour one after the fact.

The tables retain full source addresses and enrichment for
`CLIENT_RETENTION_D` days. The page respects `CLIENT_IPS=masked` for display,
but masking does not delete the stored address or the enrichment.

History only covers the sources present in the board's 8,000-entry hot table
while the viewer polls it. The mirror follows all table entries through the
change queue. A source that came and went between two polls never entered the table. It is
visible only in the board's approximate distinct estimate and totals.

## Finding bad actors

`bad_actors.sql` is the query. It reads only `client_usage`, so it answers from
the viewer's history and not from the bounded live table. `/api/bad-actors`
runs the same file, so the endpoint and the command line cannot drift apart:

    sqlite3 samples.db < viewer/bad_actors.sql
    curl 'http://127.0.0.1:8765/api/bad-actors?span=604800'

The endpoint drops three columns the query returns and no view reads. The JSON
is therefore smaller than the command line output.

The `/clients` page carries a Bad actors panel over the same endpoint. It has
its own 24 h / 7 d / 30 d buttons and refreshes every 60 s. A query over
5-minute bins does not move on the 10-second page poll. `?span=` picks the
window and replaces the literal the file carries, so a hand run and a browser
run look at the same window.

Every table on the page sorts by column. Click a heading, or focus it and press
Enter. The first click orders worst-first, the second reverses it. Blanks sort
last either way. Durations sort by real seconds rather than as text, and
addresses numerically, so `10.99.0.1` does not land between `131.x` and `92.x`.
The chosen order survives the next poll, because the renderers rebuild their
rows every time and the sort state lives outside them.

One row per source. It carries the totals, a queries-per-minute rate, the
interval that rate implies, the poll interval the client declared and a
`reasons` list. A reason can be faster than a floor, overrunning its own
declared poll. Others are a malformed, KOD, rate-limit or failed *share* of
that source's traffic, plus control requests and a burst in one bin. A fault
has to be a share, not a single event: one KOD in a thousand queries is the
server saying no once. NTP version is not a reason at all.

A client still speaking NTPv3 is answered in its own version, and gets the
same reply as anything else. It is old rather than abusive. `v3` and `v4`
are columns to read, not scores. `severity` counts them, worst first.
`poll_tag` labels the implied interval, so `about_60s` is the one-minute
poller. The thresholds sit in the `params` CTE.

They are judgement calls, not measurements.

The declared poll exponents are written into `client_usage` and `client_state`.
They used to be live-only, so a restart lost them and history could not say
which client asked for a fast poll.

## Offset, slew lag and the residual

The logged offset is GPS minus `CLOCK_REALTIME`, taken just before a once-per-second
correction. `adjtime()` moves the clock and leaves its rate alone, so the sample
always carries a full second of rate error. On a healthy box it therefore reads a
flat +31 µs, which is the correction period times the rate, not an error.

`slew_lag_ns` is the box's own figure for that lag. It is logged beside the offset
and the Long term panel draws `offset less slew lag`, which is the clock's own
error. Rows written before the column existed have no lag, so that chart is empty
for them rather than wrong.

Two figures on the way in and the way out are bounded by `PHASE_LIMIT_NS`. A phase,
tie or lag figure past 10 ms is not a phase. Sentinels out at 1e16 have been seen
in the log, six of them in a seven-day window, and they pulled the phase mean to
-1.4e14 ns.

## Enrichment on disk

ASN and reverse-DNS answers are written to the `enrich` table as they are found
and read back at startup. Without the file every restart threw the cache away
and re-looked-up every address, which is the flicker the network columns show
while they refill.

The TTLs still apply on the way back in. An answer older than the success TTL
is asked for again, exactly as a missing one is. The file makes a restart cheap,
not an answer permanent. `ENRICH_KEEP` bounds the table.

## Counters

The Health panel draws the firmware's counters in two strips, because they
answer different questions.

`Counters` holds the machinery that has no reason to fire. It covers bad frames,
short frames, line rescans, stream recoveries, stale edges, edge spikes, rate
clamps, wire errors, fast-path drops and missing stamps. The cell shows the total and
goes red on any count. The heading names the nonzero ones, and says "all zero"
when there are none.

`Rates` holds the counters that move in normal service. A total cannot say
whether 123 is a Tuesday or a crisis, so each is drawn as a rate. Servo
events and missing pulses run per hour. NTP drops and stamp corrections run
per ten thousand requests. `MOVING_LIMITS` sets where each turns amber and
then red. The limits sit an order of magnitude above what a healthy box
produces, so they catch a changed board rather than a bad afternoon.

`REJECTED_PPS_LIMIT` overrides it for the one counter whose normal rate is
known to be a few an hour. Totals, breakdowns and a one-line reason sit in
the cell's tooltip rather than in prose under the strip.

Those rates run from a baseline, not from power-on. The firmware counts from
boot, and a boot leaves residue in them. The receiver asserts a valid time
before its pulse train is up, so the frames in that gap stay charged
forever. The viewer stores one baseline row per boot in `counter_base`. It
is written the first time the board reports `COUNTER_SETTLE_S` seconds of
uptime and a valid fix. Each rate is the counter's movement since then.

The window is the board's own uptime, so a viewer restart or a gap in
polling does not move it. Until the baseline exists the cells show an em
dash and the heading says settling, because a boot figure is not a rate.

Both lists come from the server, so a counter added there appears without a
change to the page. A moving counter past its limit also raises a note in the
verdict.

`Rejected pulses` is `pps_latency_dropped`: the pulse reached the PPS
interrupt, but a timer or counter read bracket stretched past the probe's
placement budget. The firmware discarded it instead of using an uncertain
timestamp. It is the one quality value for a pulse that did not meet the
standard. The firmware clears it at its first lock, so the total is since the
receiver locked rather than since boot.

The old `missing pulses` figure was removed. It derived a count from `uptime`
less `gps_pps_count`, which mixed startup residue into the same probe
rejections. A baseline written before the probe-drop counter existed is
rolled once.

A per-million rate on an event that happens a few times an hour reads as
several hundred. This one is per hour.

## Counter watch

`/api/counters?span=N` compares the board's lifetime totals, which the viewer
writes to `client_samples` every `CLIENT_RECORD_S`, against the per-source deltas it
adds to `client_usage`. Two readings of the same traffic. A window is 15 minutes.

A reset is a lifetime counter that went backwards. A stall is one that crawled while
its own sources were busy. Both mean one of the two numbers cannot be trusted, and
neither says anything about the clock. The `/clients` page shows the answer above
the Bad actors panel, over the same window. When the two agree the
answer is one line and says so.

The comparison is over windows rather than consecutive samples. A 30-second delta is
dominated by the first-sight spread, which places a returning source's whole life
into the bins that life covers.

## Long-term window and boots

The Long term panel reads `/api/long?span=N`. A span runs from 5 minutes to
`RETENTION_D` days, and the buttons reach 30 days. The deviation comes from the raw
rows, not from the buckets the chart draws. The series carries the offset, the
rate and the PHC phase, each with its bucket minimum and maximum. `res` is the
offset less the slew lag, and the lag on its own is not sent.

Every row in `samples` carries the board's boot counter. The deviation
breaks its runs at each boot change, so no window spans two clocks. A reboot
refits the servo rate and re-anchors the counter. The seconds either side of
that boundary are therefore not the frequency difference of an oscillator,
and pooling them charges the discontinuity to the crystal. Over three
synthetic boots with a rate step between them, the pooled run read 132.8 ppb
at one second. Each boot alone read 2.0 ppb.

On the live log the same split takes the 30-day figure from 154.8 ppb to
33.3 ppb at one second, which is the oldest and longest boot's own answer.

`?boot=N` returns one clock, and `?span=` with no `boot` returns all of them. The
`boots` list in the answer always covers the whole span, so the panel keeps
offering the others after one is picked. `adev.py --by-boot` prints one table per
boot and `--boot N` prints one.

The chart bands stay pooled over the span. Only the deviation is split, because
only the deviation subtracts one sample from another.

## Running as a service

Where it serves a page for other people, run it from a checkout that keeps
itself current. `update.sh` pulls `--ff-only` and restarts the viewer only when
HEAD moved, and `systemd/` carries the oneshot unit and the 15-minute timer that
runs it:

    install -m644 systemd/ntp-status-update.* /etc/systemd/system/
    systemctl daemon-reload
    systemctl enable --now ntp-status-update.timer

The checkout then follows `main` on its own. Without that it drifts. The copy serving the box's status page once sat six
commits behind, so a fixed bug stayed on screen and nothing said so.

## Why a server and not a page that fetches the box directly

The box's httpd has a single worker. A browser hitting it per tab makes the poll
rate depend on how many tabs are open, and the plot changes shape with load.
Here one process polls on a fixed timer and every tab reads the same snapshot, so
the cost against the box is constant.

The last good answer is kept and its age shown when a poll fails. A dropped
poll dims a label instead of blanking the page.

## Environment

| Variable | Default | Purpose |
|---|---|---|
| `BOX_HOST` | `esp32p4-ntp` | board host to poll |
| `BOX_PORT` | `80` | board HTTP port |
| `POLL_S` | `2` | seconds between polls |
| `DB` | `viewer/samples.db` | SQLite history file |
| `RETENTION_D` | `90` | days of samples kept |
| `CLIENT_ENRICH` | `1` | set to `0` to skip ASN and PTR lookups |
| `ENRICH_CACHE` | `16384` | addresses the in-memory cache holds; must exceed the board client table or rows flicker |
| `ENRICH_KEEP` | `32768` | addresses the `enrich` table keeps, so the cache survives a restart |
| `CLIENT_IPS` | `full` | set to `masked` on a public page |
| `CLIENT_TOP` | `40` | client rows sent to the main page |
| `CLIENT_LIVE_TOP` | `200` | live rows the `/clients` page asks for by default |
| `CLIENT_EVENT_RING` | `64` | pages of board changes kept for delta updates, at 64 events a page |
| `CLIENT_RECORD_S` | `30` | seconds between client history samples |
| `CLIENT_GAP_DROP_S` | `21600` | a sampling gap longer than this is not written, because it cannot be placed |
| `CLIENT_RETENTION_D` | `30` | days of client summary and usage history |
| `CLIENT_QPM_WINDOW_S` | `900` | rolling window for rate and recent malformed, aligned to 5-minute bins (15–20 min) |
| `CLIENT_IDLE_S` | `300` | seconds unseen before a hot-table row is faded and sorted as idle |
| `CLIENT_FAST_QPM` | `1.5` | floor queries per minute for the fast flag when no poll exponent explains the rate |
| `CLIENT_BURST_PEAK` | `8` | busiest minute in the current five-minute block for the burst flag |
| `MIRROR_SAVE_S` | `30` | seconds between persisted full mirror saves |
| `COUNTER_SETTLE_S` | `900` | seconds of uptime before a boot's counter baseline is taken |

`setup.sh` installs `dnspython` with the other dependencies. It is only needed
for ASN enrichment. Reverse DNS uses the system resolver. Both lookups cache
successes for six hours and failures for ten minutes. The cache holds `ENRICH_CACHE`
addresses, which must exceed the board client table. A smaller cache evicts live rows and
re-looks them up, so the network columns flicker.

## Tests

    ./viewer/tests/run.sh
    ./viewer/tests/run.sh http://127.0.0.1:8765

`viewer/tests/page_state_test.js` loads the page state block out of `index.html`
between its two markers and drives it with no browser. The block holds the URL
builder, the window fold and the snapshot fold. It touches no DOM, so the test
runs anywhere node runs. A machine without node says so and moves on.

`viewer/tests/ranges_test.js` needs a live viewer. It clicks every range button
on both pages, asks the real server, folds the answer, and prints what the page
would draw. It checks the click carries no cursor, the poll does, and a wider
range reaches further back than a narrower one. It also walks the client
history spans, the live table page sizes and the bad actor spans.

`tools/cursor_check.py` is the gate that runs without node. Its static half
reads the pages and refuses a fetch that could build a bad URL. It failed on the
day that shipped `&since` with no `?`, which is why it exists. Its dynamic half
takes a viewer URL and pins what `since` means on each endpoint, including the
trap that broke the range buttons. A cursor from one span answers a wider span
with only the tail of the old window, so a range change has to fetch whole.

The page keeps that rule in one function. `windowRequest` returns the URL and
the fresh window state together, so a range click cannot send the old cursor
along with the new span.
