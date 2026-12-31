"""Sky view and health for the esp32p4-ntp box.

The box serves plain JSON on six endpoints, and the polling stays server
side, so a tab refresh costs the board one poll and the page never thinks
about CORS. The rate defaults to 2 s, and a failed poll keeps the last good
answer with its age shown.

Run it with ./run.sh, then open http://127.0.0.1:8765/.
"""

from __future__ import annotations

import asyncio
import contextlib
import hashlib
import ipaddress
import json
import math
import os
import statistics
import threading
import sqlite3
import time
from collections import deque
from dataclasses import dataclass, field
from collections.abc import AsyncIterator
from typing import Any

import adev as analysis
import httpx
from enrich import Enricher

# Addresses the enrichment file keeps. Twice the in-memory cache, because the
# point of the file is to outlive the cache it refills.
ENRICH_KEEP = int(os.environ.get("ENRICH_KEEP", "32768"))


class EnrichStore:
    """The enrichment cache on disk, so a restart does not throw it away.

    A lookup costs a DNS round trip and the board's table holds up to 8000
    sources, so each deploy used to blank the network columns for a minute.
    Answers now live in the same database, keyed by address, with the time
    they were asked. TTLs are applied on read, so a stale row is re-asked
    exactly as a missing one is.
    """

    def __init__(self, path: str, keep: int = ENRICH_KEEP) -> None:
        self.keep = max(1000, int(keep))
        self.lock = threading.Lock()
        self.next_prune = 0.0
        self.db = sqlite3.connect(path, check_same_thread=False)
        with self.lock:
            self.db.execute(
                "CREATE TABLE IF NOT EXISTS enrich ("
                " ip TEXT PRIMARY KEY, at REAL, ok INTEGER,"
                " asn TEXT, prefix TEXT, country TEXT, registry TEXT,"
                " as_name TEXT, ptr TEXT)")
            self.db.commit()

    def load(self) -> list[dict[str, Any]]:
        with self.lock:
            rows = self.db.execute(
                "SELECT ip, at, ok, asn, prefix, country, registry, as_name, ptr"
                " FROM enrich ORDER BY at DESC LIMIT ?", (self.keep,)).fetchall()
        names = ("ip", "at", "ok", "asn", "prefix", "country", "registry", "as_name", "ptr")
        return [dict(zip(names, row)) for row in rows]

    def put(self, ip: str, entry: Any) -> None:
        with self.lock:
            self.db.execute("INSERT OR REPLACE INTO enrich VALUES (?,?,?,?,?,?,?,?,?)",
                            (ip, entry.at, int(bool(entry.ok)), entry.asn, entry.prefix,
                             entry.country, entry.registry, entry.as_name, entry.ptr))
            now = time.time()
            if now >= self.next_prune:
                self.next_prune = now + 300.0
                self.db.execute(
                    "DELETE FROM enrich WHERE ip NOT IN"
                    " (SELECT ip FROM enrich ORDER BY at DESC LIMIT ?)", (self.keep,))
            self.db.commit()


def build_enricher() -> Enricher:
    """The enricher, with its cache on disk where the database is writable."""
    enricher = Enricher(CLIENT_ENRICH)
    if not CLIENT_ENRICH:
        return enricher
    try:
        enricher.store = EnrichStore(DB_PATH)
    except sqlite3.Error:
        # No file, no persistence. The lookups still work, they just do not
        # survive a restart, which is what happened before this existed.
        return enricher
    enricher.restore(enricher.store.load())
    return enricher
from fastapi import FastAPI, Request, Response
from fastapi.responses import JSONResponse

HERE = os.path.dirname(os.path.abspath(__file__))

BOX_HOST = os.environ.get("BOX_HOST", "esp32p4-ntp")
BOX_PORT = int(os.environ.get("BOX_PORT", "80"))
POLL_S = float(os.environ.get("POLL_S", "2"))
# Client origins are personal data in the live table. Set CLIENT_IPS=masked
# when the viewer is exposed publicly; the board table and history keep the
# full address for enrichment.
CLIENT_IPS = os.environ.get("CLIENT_IPS", "full").strip().lower()
CLIENT_ENRICH = os.environ.get("CLIENT_ENRICH", "1").strip().lower() not in ("0", "false", "no")
CLIENT_TOP = int(os.environ.get("CLIENT_TOP", "40"))
# The board's hot table holds thousands of entries, most of them long-idle
# scanners, and a browser table does not want all of them. This is how many the
# usage endpoint sends by default, taken from the top of the same ranking the
# page sorts by. Pass top=0 to ask for the whole table.
CLIENT_LIVE_TOP = int(os.environ.get("CLIENT_LIVE_TOP", "200"))
# Pages of board changes the viewer keeps for delta updates. A page is at most
# 64 events, so 64 pages is about two minutes of change at a 2 s poll, which is
# longer than a tab is likely to sit without asking. A browser further behind
# than the ring is sent the whole table instead of a wrong delta.
CLIENT_EVENT_RING = int(os.environ.get("CLIENT_EVENT_RING", "64"))
# Client usage history: one summary sample and per-client delta rollup every
# CLIENT_RECORD_S, with per-client rows kept in 5-minute bins. Full addresses
# stay in the board's RAM only; the viewer's history is its own copy.
CLIENT_RECORD_S = float(os.environ.get("CLIENT_RECORD_S", "30"))
# A sample this many CLIENT_RECORD_S after the last one is a gap, not a step.
# The delta it carries covers the whole gap. Charge that delta to the bin the
# sample lands in and a restart makes every quiet source look like it burst.
# So spread it over the bins the gap spans. Past the drop bound the traffic
# cannot be placed, so it is not written, because a wrong bin is worse than a
# missing one.
CLIENT_GAP_SPREAD = 4
CLIENT_GAP_DROP_S = float(os.environ.get("CLIENT_GAP_DROP_S", "21600"))
CLIENT_RETENTION_D = int(os.environ.get("CLIENT_RETENTION_D", "30"))
# A full hot-table snapshot is large, so the persisted mirror is refreshed at
# most this often; the in-memory mirror is replaced on every poll.
MIRROR_SAVE_S = float(os.environ.get("MIRROR_SAVE_S", "30"))
CLIENT_USAGE_BIN_S = 300
# How long a stretch of history the counter watch compares at a time, and the
# least recorded traffic a window needs before a crawl is worth reporting.
COUNTER_WINDOW_S = 900
COUNTER_MIN_USAGE = 200
CLIENT_USAGE_SPANS = {3600: 60, 21600: 180, 86400: 300, 604800: 1800}
# Rolling rate and behaviour flags for the live clients table. The rolling
# average is over the recent usage bins, not the board's per-minute counter
# (which resets every minute and is 0 for most of it).
CLIENT_QPM_WINDOW_S = int(os.environ.get("CLIENT_QPM_WINDOW_S", "900"))
# A hot-table row the board has not observed for longer than this is idle.
# The mirror keeps it until the board evicts it, so the viewer fades it and
# does not let a frozen per-minute counter sort it above active clients.
# Matches the board's active window (kWindowS).
CLIENT_IDLE_S = int(os.environ.get("CLIENT_IDLE_S", "300"))
# The board's per-minute counter resets every minute. A mirror row carries
# the value from its last event, so it is only current if seen this recently.
CLIENT_CURRENT_MINUTE_S = 60
CLIENT_FAST_QPM = float(os.environ.get("CLIENT_FAST_QPM", "1.5"))
# Headroom over the rate a client's own poll exponent explains. A poll of 4
# asks for 16 s, or 3.75 queries/min, and is legitimate traffic.
CLIENT_FAST_MARGIN = 1.25
CLIENT_BURST_PEAK = int(os.environ.get("CLIENT_BURST_PEAK", "8"))
# Cap on bins written when a first-seen source is spread over its life.
CLIENT_FIRST_SPREAD_BINS = 24
QPM_CACHE_S = 10.0
HISTORY_S = 300  # span of the recent-activity ring, its length follows POLL_S
RECENT_S = 300  # window over which a cumulative fault counter is judged
MIN_BASELINE_S = 30  # below this much history, claim nothing
# The board counts its moving counters from power-on, and the first minutes of a
# boot carry residue, since the receiver asserts a valid time before its pulse
# train is up. Rates are measured from a baseline taken once the box has been up
# COUNTER_SETTLE_S and holds a valid fix, and COUNTER_MIN_S is the least window
# long enough to quote a rate over.
COUNTER_SETTLE_S = int(os.environ.get("COUNTER_SETTLE_S", "900"))
COUNTER_MIN_S = 300

# Long-term recording, past the sparkline's 300 s. sqlite: one writer, one
# reader, no server. RECORD_S floors the interval between receiver
# observations; device epochs are not throttled by it. At 86 400 rows and
# about 5 MB a day, RETENTION_D can be generous.
DB_PATH = os.environ.get("DB", os.path.join(HERE, "samples.db"))
RECORD_S = float(os.environ.get("RECORD_S", "1"))
RETENTION_D = int(os.environ.get("RETENTION_D", "90"))

# No phase, tie or lag figure of this size is a phase. The loop reports tens of
# nanoseconds and the 24 h worst is a few hundred, yet sentinels have been seen at
# 1e16 and dragged the phase mean to -1.4e14 ns. Six bad rows in 490,000 is
# nothing in a count and four orders of magnitude in a mean, so the bound is
# applied on the way in and again at read time.
PHASE_LIMIT_NS = 10_000_000
PRUNE_S = 3600.0
# Long-span transport: never more than this many buckets in one reply, and a
# reply is reused for LONG_CACHE_S rather than recomputed per view.
LONG_BUCKETS = 600
SPARK_BUCKETS = 300
LONG_CACHE_S = 30.0
LONG_SPANS = (300, 3600, 21600, 86400, 604800)
# The satellite fields the sky plot and the table draw. clean_sat resolves a
# few more, and they rode out on every snapshot poll for nothing.
SAT_FIELDS = ("constellation", "sv", "cno", "elev", "azim", "prres_cm", "used", "healthy")
# How many snapshots the viewer keeps, each held against the poll stamp it was
# built from. That ring is what lets a caller be answered with the leaves that
# moved since the stamp it names. At the poll rate it is a few minutes of grace
# for a tab the browser has throttled.
SNAPSHOT_KEEP = 120
# Bad-actor columns the query returns and no view reads. The SQL is meant to be
# runnable by hand, so the projection happens here rather than in the file.
BAD_ACTOR_DROP = frozenset({"malformed_pct", "poll_last", "span_h"})

# gnssId as the receiver numbers it. 255 is the receiver's "no slot" value,
# which shows up on the GLONASS rows here.
GNSS = {0: "GPS", 1: "SBAS", 2: "Galileo", 3: "BeiDou", 4: "IMES", 5: "QZSS", 6: "GLONASS", 7: "NavIC"}

# UBX-NAV-SAT flags, only the bits that change what the page says. ephAvail is
# bit 11; bit 8 is the low bit of orbitSource and says something else.
FLAG_USED = 1 << 3
FLAG_HEALTHY = 1 << 4
FLAG_EPH = 1 << 11


class Recorder:
    """Append-only sample log, with the gaps written down as gaps.

    The point of a gap row is that a failed poll is not the same as a clock
    that did not move. Interpolating across an outage makes a clean-looking
    series whose longest averaging times are fiction, so the writer says so and
    the reader is left to drop the run.
    """

    def __init__(self, path: str) -> None:
        self.path = path
        self.db: sqlite3.Connection | None = None
        self.last_t = 0.0
        self.next_prune = time.time() + PRUNE_S
        self.last_client_t = 0.0
        # The last polled tie, stamped onto whatever epoch is written next.
        self.phase_ns: int | None = None
        self.tie_ns: int | None = None
        self.lag_ns: int | None = None

    def open(self) -> None:
        if not self.path:
            return
        self.db = sqlite3.connect(self.path, isolation_level=None)
        # WAL so the analysis can read while this keeps writing; NORMAL sync is
        # enough because losing the last second of a stability series to a power
        # cut costs one sample, not a file.
        self.db.execute("PRAGMA journal_mode=WAL")
        self.db.execute("PRAGMA synchronous=NORMAL")
        self.db.execute(
            "CREATE TABLE IF NOT EXISTS samples ("
            " epoch INTEGER PRIMARY KEY, boot INTEGER, seq INTEGER,"
            " kind INTEGER NOT NULL, offset_ns INTEGER,"
            " rate_ppm REAL, jitter_ns INTEGER, flags INTEGER, sats INTEGER,"
            " dispersion_ns INTEGER)"
        )
        # Our own observations, not the box's: the receiver statistics are a
        # reading taken at poll time and have no epoch of their own.
        self.db.execute(
            "CREATE TABLE IF NOT EXISTS rx ("
            " t REAL PRIMARY KEY, noise_dbm REAL, agc REAL, cn0_mean REAL, cn0_used REAL)"
        )
        self.db.execute("CREATE TABLE IF NOT EXISTS cursor (id INTEGER PRIMARY KEY, seq INTEGER)")
        # Client usage history. The board reports a bounded hot table; these
        # tables remember what each source did over time. client_state is the
        # last cumulative count seen per source, so a viewer restart does not
        # turn one long-lived client into a fake burst of its whole lifetime.
        self.db.execute(
            "CREATE TABLE IF NOT EXISTS client_samples ("
            " t INTEGER PRIMARY KEY, epoch TEXT,"
            " distinct_est INTEGER, tracked INTEGER, active INTEGER, evictions INTEGER,"
            " requests INTEGER, answered INTEGER, kod INTEGER, limited INTEGER,"
            " malformed INTEGER, failed INTEGER, control INTEGER)"
        )
        self.db.execute(
            "CREATE TABLE IF NOT EXISTS client_state ("
            " ip TEXT PRIMARY KEY, epoch TEXT,"
            " queries INTEGER, answered INTEGER, kod INTEGER, limited INTEGER,"
            " malformed INTEGER, failed INTEGER, control INTEGER,"
            " v3 INTEGER, v4 INTEGER, last_t REAL)"
        )
        self.db.execute(
            "CREATE TABLE IF NOT EXISTS client_usage ("
            " bin INTEGER NOT NULL, ip TEXT NOT NULL, family INTEGER,"
            " queries INTEGER NOT NULL DEFAULT 0, answered INTEGER NOT NULL DEFAULT 0,"
            " kod INTEGER NOT NULL DEFAULT 0, limited INTEGER NOT NULL DEFAULT 0,"
            " malformed INTEGER NOT NULL DEFAULT 0, failed INTEGER NOT NULL DEFAULT 0,"
            " control INTEGER NOT NULL DEFAULT 0, v3 INTEGER NOT NULL DEFAULT 0,"
            " v4 INTEGER NOT NULL DEFAULT 0, first_t REAL, last_t REAL,"
            " asn TEXT, as_name TEXT, prefix TEXT, country TEXT, ptr TEXT,"
            " PRIMARY KEY (bin, ip))"
        )
        self.db.execute("CREATE INDEX IF NOT EXISTS client_usage_ip ON client_usage(ip)")
        # The client's own declared poll exponents, which say whether it asked
        # for a response every 16 s or every hour. The board reports them and
        # the live page uses them, but they were never written down, so a
        # restart lost them and no query could ask history "who polls fast".
        # Same reasoning as the receiver columns above: bring an old file up.
        for table in ("client_usage", "client_state"):
            have_columns = {row[1] for row in self.db.execute(f"PRAGMA table_info({table})")}
            for column in ("poll_last", "poll_min", "poll_max"):
                if column not in have_columns:
                    self.db.execute(f"ALTER TABLE {table} ADD COLUMN {column} INTEGER")
        # The manager's current hot-table mirror. One row holds the latest full
        # snapshot so a viewer restart can show it before the first poll.
        self.db.execute(
            "CREATE TABLE IF NOT EXISTS client_mirror ("
            " id INTEGER PRIMARY KEY CHECK (id = 1), epoch TEXT, seq INTEGER,"
            " observed_at REAL, payload TEXT)"
        )
        # Where the moving counters are measured from, one row per boot. See
        # watch_counters().
        self.db.execute(
            "CREATE TABLE IF NOT EXISTS counter_base ("
            " boot INTEGER PRIMARY KEY, at REAL, uptime REAL, vals TEXT)")
        # The receiver statistics were added after the table existed, so bring
        # an older file up rather than dropping the history in it.
        have = {row[1] for row in self.db.execute("PRAGMA table_info(samples)")}
        for column in ("noise_dbm", "agc", "cn0_mean", "cn0_used"):
            if column not in have:
                self.db.execute(f"ALTER TABLE samples ADD COLUMN {column} REAL")
        # The bound the box stated for that second, which an offset has to be
        # read against.
        if "dispersion_ns" not in have:
            self.db.execute("ALTER TABLE samples ADD COLUMN dispersion_ns INTEGER")
        # The two tie figures the phase loop is judged on: the counter's phase at
        # the edge and the fit's residual. Read at poll time, so the row carries
        # the poll's value; logged because the live ring is lost on restart.
        for column in ("phc_phase_ns", "tie_rms_ns"):
            if column not in have:
                self.db.execute(f"ALTER TABLE samples ADD COLUMN {column} INTEGER")
        # The lag the servo says is sitting in CLOCK_REALTIME right now. Logged
        # because it is the only way to tell the offset's sawtooth from an error:
        # the logged offset is the rate error of one correction period, and
        # without the lag beside it the chart plots the correction cycle.
        if "slew_lag_ns" not in have:
            self.db.execute("ALTER TABLE samples ADD COLUMN slew_lag_ns INTEGER")

    def _prune(self) -> None:
        if time.time() < self.next_prune or self.db is None:
            return
        self.next_prune = time.time() + PRUNE_S
        horizon = time.time() - RETENTION_D * 86400.0
        self.db.execute("DELETE FROM samples WHERE epoch < ?", (int(horizon),))
        self.db.execute("DELETE FROM rx WHERE t < ?", (horizon,))
        client_horizon = time.time() - CLIENT_RETENTION_D * 86400.0
        self.db.execute("DELETE FROM client_samples WHERE t < ?", (int(client_horizon),))
        self.db.execute("DELETE FROM client_usage WHERE bin < ?", (int(client_horizon),))
        self.db.execute("DELETE FROM client_state WHERE last_t < ?", (client_horizon,))

    def put(self, epoch: int, row: tuple[Any, ...]) -> None:
        """One device record, keyed on epoch, so a re-fetch is free.

        The box records ppb and the column is ppm, so it is divided here. The
        charts, the bursts and adev.py all treat the column as ppm.

        A gap row stands in for a second the ring said it dropped, and a later
        page can still carry it. INSERT OR IGNORE let the placeholder win the
        key and lose the second, costing 156 rows here.
        """
        if self.db is None:
            return
        self.db.execute(
            "INSERT INTO samples"
            " (epoch, boot, seq, kind, offset_ns, rate_ppm, jitter_ns, flags, sats,"
            "  dispersion_ns, phc_phase_ns, tie_rms_ns, slew_lag_ns)"
            " VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?)"
            " ON CONFLICT(epoch) DO UPDATE SET boot = excluded.boot, seq = excluded.seq,"
            "  kind = excluded.kind, offset_ns = excluded.offset_ns,"
            "  rate_ppm = excluded.rate_ppm, jitter_ns = excluded.jitter_ns,"
            "  flags = excluded.flags, sats = excluded.sats,"
            "  dispersion_ns = excluded.dispersion_ns,"
            "  phc_phase_ns = excluded.phc_phase_ns, tie_rms_ns = excluded.tie_rms_ns,"
            "  slew_lag_ns = excluded.slew_lag_ns"
            " WHERE samples.kind = 1",
            (epoch,) + row[:4] + (row[4] / 1000.0,) + row[5:]
            + (self.phase_ns, self.tie_ns, self.lag_ns))
        self._prune()

    def gap(self, first_epoch: int, count: int) -> None:
        """Epochs the ring dropped before reaching our cursor.

        Distinct from our own downtime, which the ring absorbs: these are
        seconds the box held and no longer has, so they go in as gaps rather
        than being closed over.
        """
        if self.db is None or count <= 0:
            return
        for offset in range(count):
            self.db.execute(
                "INSERT OR IGNORE INTO samples (epoch, kind) VALUES (?, 1)",
                (first_epoch + offset,))
        self._prune()

    def watch_counters(self, health: dict[str, Any], info: dict[str, Any]) -> None:
        """Keep one baseline per boot, taken well after the box is up.

        The firmware's counters run from power-on, so a boot that waits a minute
        for the pulse train leaves residue in them forever. A baseline taken
        after COUNTER_SETTLE_S, once the box is locked, sets that aside.

        It is keyed to the board's own uptime rather than wall time, so a viewer
        restart does not move it. The row is written once per boot.
        """
        if self.db is None:
            return
        boot = integer(health.get("boots"))
        uptime = num(health.get("uptime"))
        if boot is None or uptime is None or uptime < COUNTER_SETTLE_S:
            return
        if self.counter_base(boot) is not None:
            return  # settled once for this boot; the baseline does not move
        locked = bool(health.get("gps_anchored")) and bool(health.get("gps_time_valid"))
        if not locked:
            return
        self.db.execute(
            "INSERT OR REPLACE INTO counter_base VALUES (?,?,?,?)",
            (boot, time.time(), uptime, json.dumps(counter_snapshot(health, info))))
        self.db.execute("DELETE FROM counter_base WHERE boot < ?", (boot,))

    def counter_base(self, boot: int | None) -> tuple[float, dict[str, Any]] | None:
        """The stored baseline for a boot, as (uptime, values), or None."""
        if self.db is None or boot is None:
            return None
        row = self.db.execute(
            "SELECT uptime, vals FROM counter_base WHERE boot = ?", (boot,)).fetchone()
        if row is None:
            return None
        try:
            values = json.loads(row[1])
        except (TypeError, ValueError):
            return None
        if not isinstance(values, dict):
            return None
        # Baselines written before the probe-drop counter existed cannot
        # separate dropped edges from absent pulses; roll a new one.
        if "probe_drops" not in values:
            return None
        return float(row[0]), values

    def observe(self, info: dict[str, Any]) -> None:
        """Receiver statistics as read at poll time."""
        if self.db is None:
            return
        # Stashed every poll, before the RECORD_S gate, which is about the rx
        # table's cadence rather than about what the next epoch should carry.
        self.phase_ns = plausible_ns(info.get("phc_phase_ns"))
        self.tie_ns = plausible_ns(info.get("tie_rms_ns"))
        # The lag in CLOCK_REALTIME the box attributes to its own correction
        # cycle. Read here rather than in put() because the epoch a row lands in
        # is the second being described, and the lag describing it is the one
        # from this poll.
        self.lag_ns = plausible_ns(info.get("slew_lag_ns"))
        now = time.time()
        if now - self.last_t < RECORD_S:
            return
        self.last_t = now
        self.db.execute(
            "INSERT OR REPLACE INTO rx VALUES (?,?,?,?,?)",
            (now, num(info.get("noise_dbm")), num(info.get("agc")),
             num(info.get("cn0_mean")), num(info.get("cn0_used"))))
        self._prune()

    def record_clients(self, clients: dict[str, Any], enricher: Any) -> None:
        """Roll the board's hot table into history without double counting.

        Each CLIENT_RECORD_S this compares a source with its last known counts
        and adds only the delta to the current 5-minute bin. A first sight, an
        evicted source or a reboot has counts covering the whole entry, and
        those are spread over first_seen_s to last_seen_s so a burst stays a
        burst. The summary row keeps cumulative totals for differencing.
        """
        if self.db is None or not isinstance(clients, dict):
            return
        now = time.time()
        if now - self.last_client_t < CLIENT_RECORD_S:
            return
        self.last_client_t = now
        epoch = str(clients.get("epoch") or "")
        bin_t = int(now // CLIENT_USAGE_BIN_S * CLIENT_USAGE_BIN_S)
        rows = clients.get("clients") or []
        uptime = integer(clients.get("uptime_s")) or 0
        totals = clients.get("totals") if isinstance(clients.get("totals"), dict) else {}
        try:
            self.db.execute("BEGIN")
            self.db.execute(
                "INSERT OR REPLACE INTO client_samples"
                " (t, epoch, distinct_est, tracked, active, evictions, requests, answered,"
                "  kod, limited, malformed, failed, control)"
                " VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?)",
                (int(now), epoch,
                 integer(clients.get("distinct")) or 0,
                 integer(clients.get("tracked")) or 0,
                 integer(clients.get("active")) or 0,
                 integer(clients.get("evictions")) or 0,
                 integer(totals.get("requests")) or 0,
                 integer(totals.get("answered")) or 0,
                 integer(totals.get("kod")) or 0,
                 integer(totals.get("limited")) or 0,
                 integer(totals.get("malformed")) or 0,
                 integer(totals.get("failed")) or 0,
                 integer(totals.get("control")) or 0),
            )
            for row in rows:
                if not isinstance(row, dict):
                    continue
                ip = text(row.get("ip"))
                if not ip:
                    continue
                family = integer(row.get("family")) or 0
                counts = (
                    integer(row.get("requests")) or 0,
                    integer(row.get("answered")) or 0,
                    integer(row.get("kod")) or 0,
                    integer(row.get("limited")) or 0,
                    integer(row.get("malformed")) or 0,
                    integer(row.get("failed")) or 0,
                    integer(row.get("control")) or 0,
                    integer(row.get("v3")) or 0,
                    integer(row.get("v4")) or 0,
                )
                # Declared poll exponents, not counters: a source's poll is a
                # setting it can change, so the bin keeps the fastest and slowest
                # it declared rather than a delta. NULL stays NULL when the board
                # did not report one.
                polls = (
                    integer(row.get("last_poll")),
                    integer(row.get("poll_min")),
                    integer(row.get("poll_max")),
                )
                first_s = integer(row.get("first_seen_s"))
                last_s = integer(row.get("last_seen_s"))
                if uptime > 0 and first_s is not None and last_s is not None:
                    wall_first = now - max(0, uptime - first_s)
                    wall_last = now - max(0, uptime - last_s)
                else:
                    wall_first = wall_last = now
                prev = self.db.execute(
                    "SELECT epoch, queries, answered, kod, limited, malformed, failed, control,"
                    " v3, v4, last_t FROM client_state WHERE ip = ?", (ip,)
                ).fetchone()
                if prev is not None and prev[0] == epoch and counts[0] >= prev[1]:
                    delta = tuple(max(0, count - old) for count, old in zip(counts, prev[1:]))
                    last_t = num(prev[10])
                    gap_s = 0.0 if last_t is None else max(0.0, now - last_t)
                    if gap_s > CLIENT_GAP_DROP_S:
                        # The traffic happened somewhere in a stretch this long
                        # and there is no honest bin to put it in. Writing it
                        # into one bin would call a quiet source a burster.
                        writes = []
                    elif gap_s > CLIENT_RECORD_S * CLIENT_GAP_SPREAD:
                        writes = _gap_rows(delta, now - gap_s, now)
                    else:
                        writes = [(bin_t, delta, now, now)] if any(delta) else []
                else:
                    # First sight, a new board epoch or an entry that was
                    # evicted and returned. The counts cover the entry's whole
                    # life, so place them where that life ran.
                    writes = _first_sight_rows(counts, wall_first, wall_last, now)
                self.db.execute(
                    "INSERT INTO client_state"
                    " (ip, epoch, queries, answered, kod, limited, malformed, failed, control,"
                    "  v3, v4, last_t, poll_last, poll_min, poll_max)"
                    " VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)"
                    " ON CONFLICT(ip) DO UPDATE SET epoch = excluded.epoch,"
                    "  queries = excluded.queries, answered = excluded.answered,"
                    "  kod = excluded.kod, limited = excluded.limited,"
                    "  malformed = excluded.malformed, failed = excluded.failed,"
                    "  control = excluded.control, v3 = excluded.v3, v4 = excluded.v4,"
                    "  last_t = excluded.last_t, poll_last = excluded.poll_last,"
                    " poll_min = excluded.poll_min, poll_max = excluded.poll_max",
                    (ip, epoch) + counts + (now,) + polls,
                )
                if not writes:
                    continue
                origin = enricher.get(ip) if enricher is not None else None
                origin = origin if isinstance(origin, dict) else {}
                for delta_bin, delta, first_t, last_t in writes:
                    self.db.execute(
                        "INSERT INTO client_usage"
                        " (bin, ip, family, queries, answered, kod, limited, malformed, failed,"
                        "  control, v3, v4, first_t, last_t, asn, as_name, prefix, country, ptr,"
                        "  poll_last, poll_min, poll_max)"
                        " VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)"
                        " ON CONFLICT(bin, ip) DO UPDATE SET"
                        "  family = excluded.family,"
                        "  queries = client_usage.queries + excluded.queries,"
                        "  answered = client_usage.answered + excluded.answered,"
                        "  kod = client_usage.kod + excluded.kod,"
                        "  limited = client_usage.limited + excluded.limited,"
                        "  malformed = client_usage.malformed + excluded.malformed,"
                        "  failed = client_usage.failed + excluded.failed,"
                        "  control = client_usage.control + excluded.control,"
                        "  v3 = client_usage.v3 + excluded.v3,"
                        "  v4 = client_usage.v4 + excluded.v4,"
                        "  first_t = COALESCE(client_usage.first_t, excluded.first_t),"
                        "  last_t = excluded.last_t,"
                        "  asn = COALESCE(excluded.asn, client_usage.asn),"
                        "  as_name = COALESCE(excluded.as_name, client_usage.as_name),"
                        "  prefix = COALESCE(excluded.prefix, client_usage.prefix),"
                        "  country = COALESCE(excluded.country, client_usage.country),"
                        "  ptr = COALESCE(excluded.ptr, client_usage.ptr),"
                        # A bin can collect writes from several spread rows and
                        # from a source that changed its poll, so the bin keeps
                        # the fastest and slowest exponent it declared. MIN and
                        # MAX are the two-argument scalar forms, which return
                        # NULL when either side is NULL, hence the explicit
                        # COALESCE-first ordering.
                        "  poll_last = excluded.poll_last,"
                        "  poll_min = CASE"
                        "    WHEN client_usage.poll_min IS NULL THEN excluded.poll_min"
                        "    WHEN excluded.poll_min IS NULL THEN client_usage.poll_min"
                        "    ELSE MIN(client_usage.poll_min, excluded.poll_min) END,"
                        "  poll_max = CASE"
                        "    WHEN client_usage.poll_max IS NULL THEN excluded.poll_max"
                        "    WHEN excluded.poll_max IS NULL THEN client_usage.poll_max"
                        "    ELSE MAX(client_usage.poll_max, excluded.poll_max) END",
                        (delta_bin, ip, family) + delta[:7] + delta[7:9]
                        + (first_t, last_t, origin.get("asn"), origin.get("as_name"),
                           origin.get("prefix"), origin.get("country"), origin.get("ptr"))
                        + polls,
                    )
            self.db.execute("COMMIT")
        except sqlite3.Error:
            with contextlib.suppress(sqlite3.Error):
                self.db.execute("ROLLBACK")
            return
        self._prune()

    def save_mirror(self, clients: dict[str, Any], observed_at: float) -> None:
        if self.db is None or not isinstance(clients, dict):
            return
        try:
            payload = json.dumps(clients, separators=(",", ":"))
            self.db.execute(
                "INSERT OR REPLACE INTO client_mirror (id, epoch, seq, observed_at, payload)"
                " VALUES (1, ?, ?, ?, ?)",
                (text(clients.get("epoch")), integer(clients.get("seq")), observed_at, payload),
            )
        except (sqlite3.Error, TypeError, ValueError):
            return

    def load_mirror(self) -> tuple[dict[str, Any] | None, float]:
        if self.db is None:
            return None, 0.0
        try:
            row = self.db.execute(
                "SELECT observed_at, payload FROM client_mirror WHERE id = 1"
            ).fetchone()
        except sqlite3.Error:
            return None, 0.0
        if row is None or not row[1]:
            return None, 0.0
        try:
            doc = json.loads(row[1])
        except (TypeError, ValueError):
            return None, 0.0
        if not isinstance(doc, dict):
            return None, 0.0
        return doc, float(row[0] or 0.0)

    def cursor(self) -> int:
        if self.db is None:
            return 0
        row = self.db.execute("SELECT seq FROM cursor WHERE id = 1").fetchone()
        return int(row[0]) if row else 0

    def set_cursor(self, seq: int) -> None:
        if self.db is not None:
            self.db.execute("INSERT OR REPLACE INTO cursor VALUES (1, ?)", (seq,))

    def close(self) -> None:
        if self.db is not None:
            self.db.close()
            self.db = None


@dataclass
class Poller:
    """One shared snapshot, refreshed on a timer, never on demand."""

    doc: dict[str, Any] = field(default_factory=dict)
    history: deque[dict[str, Any]] = field(
        default_factory=lambda: deque(maxlen=max(30, int(HISTORY_S / max(0.5, POLL_S))))
    )
    last_ok: float = 0.0
    last_try: float = 0.0
    error: str | None = "not polled yet"
    polls: int = 0
    # Serialised once per poll, not per request: the cost of a snapshot then
    # depends on the poll rate rather than on how many clients are watching.
    body: bytes = b'{}'
    etag: str = '"0"'
    built: int = 0
    versions: deque[tuple[float, dict[str, Any]]] = field(
        default_factory=lambda: deque(maxlen=SNAPSHOT_KEEP))
    failures: int = 0
    consecutive_failures: int = 0
    task: asyncio.Task[None] | None = None
    recorder: Recorder = field(default_factory=lambda: Recorder(DB_PATH))
    boot: int = -1
    clients: dict[str, Any] | None = None
    clients_last_ok: float = 0.0
    clients_error: str | None = "not polled yet"
    mirror_restored: bool = False
    mirror_reset: bool = False
    client_cursor: int = 0
    # The pages of board changes we applied most recently, in order. A browser
    # that reports the sequence it last saw is answered from here instead of
    # being sent the whole table again. The ring is cleared on a resync, so a
    # cursor that fell off the end gets a full table rather than a wrong delta.
    client_events: deque[dict[str, Any]] = field(
        default_factory=lambda: deque(maxlen=CLIENT_EVENT_RING))
    # Where the change history starts. A resync replaces the whole table, so
    # nothing before that point can be described as a delta. Held separately
    # from the ring because the ring is empty for the first few polls after
    # one, and an empty ring still has to answer a cursor at the floor.
    client_floor: dict[str, Any] = field(default_factory=dict)
    last_mirror_save: float = 0.0
    enricher: Enricher = field(default_factory=build_enricher)

    async def _get(self, path: str) -> dict[str, Any]:
        """GET through httpx.

        This used to shell out to nc: on the Mac python and curl both failed to
        reach a LAN address with EHOSTUNREACH while nc worked, so nc was the
        only thing that ran. On a container that quirk is gone, and every poll
        was paying for a fork, so the client library does it now. The failure is
        still a RuntimeError so the caller and the page need not know.
        """
        try:
            reply = await CLIENT.get(f"http://{BOX_HOST}:{BOX_PORT}{path}")
        except httpx.HTTPError as exc:
            raise RuntimeError(f"{path}: {type(exc).__name__}") from exc
        if reply.status_code != 200:
            raise RuntimeError(f"{path}: {reply.status_code}")
        try:
            decoded = reply.json()
        except ValueError as exc:
            raise RuntimeError(f"{path}: not JSON") from exc
        if not isinstance(decoded, dict):
            raise RuntimeError(f"{path}: not an object")
        return decoded

    async def drain(self, health: dict[str, Any]) -> None:
        """Take every epoch the box still holds, from our cursor.

        The cursor is what makes a viewer restart cheap: the ring keeps the
        epochs, and the box says how many it dropped before reaching us, so our
        own downtime leaves no hole and its overrun leaves an honest one.
        """
        boots = int(health.get("boots") or 0)
        if boots != self.boot:
            # A different boot numbers its sequences from the start again, so
            # the stored cursor means nothing. The epochs are absolute, so no
            # rows collide and only the cursor resets.
            self.boot = boots
            self.recorder.set_cursor(0)
        cursor = self.recorder.cursor()
        for _ in range(8):
            page = await self._get(f"/gps/samples?since={cursor + 1}&max=120")
            rows = page.get("samples") or []
            lost = int(page.get("lost") or 0)
            if lost and rows:
                self.recorder.gap(int(rows[0][1]) - lost, lost)
            for record in rows:
                # Nine fields since the bound was recorded; eight from a box
                # that predates it, so the tail is read by index.
                seq, epoch, offset, rate, jitter, flags, sats, kind = record[:8]
                disp = record[8] if len(record) > 8 else None
                self.recorder.put(epoch, (self.boot, seq, kind,
                                          offset if kind == 0 else None,
                                          rate, jitter, flags, sats, disp))
            # Advance to the last seq handed over, not to the ring's end, since
            # a capped page would otherwise jump the cursor past every row it
            # did not carry.
            last = int(page.get("lastSeq") or 0)
            if not rows:
                break
            cursor = int(rows[-1][0])
            self.recorder.set_cursor(cursor)
            if len(rows) < 120 or cursor >= last:
                break

    def restore_mirror(self) -> None:
        """Load the last persisted hot table before the first poll completes."""
        doc, observed = self.recorder.load_mirror()
        if doc is None:
            return
        self.clients = doc
        self.clients_last_ok = observed
        self.clients_error = None
        self.mirror_restored = True
        self.mirror_reset = False
        self.client_cursor = integer(doc.get("seq")) or 0
        self.mark_resync(text(doc.get("epoch")), self.client_cursor)
        self.enricher.schedule([row.get("ip") for row in doc.get("clients", [])
                                if isinstance(row, dict) and row.get("ip")])

    def mark_resync(self, epoch: str | None, seq: int) -> None:
        """Say the change history starts over here, so nothing is delta'd across.

        A resync replaces the whole table and drops the pages held before it.
        A browser whose cursor is older than this point has to be sent the
        whole table, and this is what tells it so.
        """
        self.client_events.clear()
        self.client_floor = {"epoch": epoch, "from": seq}

    def apply_mirror(self, doc: dict[str, Any], observed_at: float,
                     force_reset: bool = False) -> bool:
        """Replace the mirror with one full hot-table snapshot.

        This is the bootstrap and resync path. Normal polling uses the
        sequenced change queue, so the whole table is fetched only on startup,
        an epoch change or an event gap. A newer snapshot replaces the table;
        an older snapshot in the same epoch is ignored.
        """
        previous = self.clients if isinstance(self.clients, dict) else None
        epoch = text(doc.get("epoch"))
        seq = integer(doc.get("seq"))
        previous_epoch = text(previous.get("epoch")) if previous else None
        previous_seq = integer(previous.get("seq")) if previous else None
        if (previous is not None and previous_epoch == epoch and
                previous_seq is not None and seq is not None and seq < previous_seq):
            return False
        self.mirror_reset = force_reset or previous is None or previous_epoch != epoch
        self.client_cursor = integer(doc.get("seq")) or 0
        self.clients = doc
        self.mark_resync(epoch, self.client_cursor)
        self.clients_last_ok = observed_at
        self.clients_error = None
        self.mirror_restored = False
        self.enricher.schedule([row.get("ip") for row in doc.get("clients", [])
                                if isinstance(row, dict) and row.get("ip")])
        self.recorder.record_clients(doc, self.enricher)
        if self.mirror_reset or observed_at - self.last_mirror_save >= MIRROR_SAVE_S:
            self.recorder.save_mirror(doc, observed_at)
            self.last_mirror_save = observed_at
        return True

    def apply_events(self, response: dict[str, Any], observed_at: float) -> bool:
        """Apply one page of sequenced table changes to the mirror.

        The response carries a complete row for each changed source, so an
        upsert replaces that row and replaying it is safe. An old source named
        in `evicted` is removed first. Event order is the sequence order.
        """
        previous = self.clients if isinstance(self.clients, dict) else None
        if previous is None:
            return False
        prev_seq = integer(previous.get("seq")) or 0
        epoch = text(response.get("epoch"))
        if epoch is None or text(previous.get("epoch")) != epoch:
            return False
        if response.get("gap"):
            return False
        rows: dict[str, dict[str, Any]] = {}
        for row in previous.get("clients", []):
            if isinstance(row, dict):
                ip = text(row.get("ip"))
                if ip:
                    rows[ip] = row
        events = response.get("events") or []
        updates = 0
        moved: dict[str, dict[str, Any]] = {}
        evicted: list[str] = []
        for event in events:
            if not isinstance(event, dict):
                continue
            updates += max(1, integer(event.get("updates")) or 1)
            evicted_ip = text(event.get("evicted"))
            if evicted_ip:
                rows.pop(evicted_ip, None)
                evicted.append(evicted_ip)
            client = event.get("client")
            if isinstance(client, dict):
                ip = text(client.get("ip"))
                if ip:
                    rows[ip] = client
                    moved[ip] = client
        next_seq = integer(response.get("next_seq"))
        if next_seq is None:
            next_seq = self.client_cursor
        doc = dict(previous)
        doc["clients"] = list(rows.values())
        for key in ("epoch", "uptime_s", "window_s", "table_slots", "tracked", "active",
                    "distinct", "evictions", "totals"):
            if key in response:
                doc[key] = response[key]
        doc["seq"] = next_seq
        # Supporting metadata for coalesced pages. `coalesced` is cumulative
        # since the board booted; last_events/last_updates describe this page.
        doc["coalesced"] = integer(response.get("coalesced")) or 0
        doc["last_events"] = len(events)
        doc["last_updates"] = updates
        self.clients = doc
        self.client_cursor = next_seq
        self.client_events.append({
            "epoch": epoch, "from": prev_seq, "to": next_seq,
            "upserts": moved, "evicted": evicted,
        })
        self.clients_last_ok = observed_at
        self.clients_error = None
        self.mirror_restored = False
        self.enricher.schedule([row.get("ip") for row in doc.get("clients", [])
                                if isinstance(row, dict) and row.get("ip")])
        self.recorder.record_clients(doc, self.enricher)
        if observed_at - self.last_mirror_save >= MIRROR_SAVE_S:
            self.recorder.save_mirror(doc, observed_at)
            self.last_mirror_save = observed_at
        return True

    async def _snapshot_mirror(self, observed_at: float, force_reset: bool = False) -> None:
        doc = await self._get("/clients?top=0")
        self.apply_mirror(doc, observed_at, force_reset=force_reset)

    async def _sync_clients(self) -> None:
        """Keep the mirror current with sequenced events, not full fetches.

        Normal polling sends the last applied sequence and receives the next
        page of changes. The whole table is fetched only when there is no
        mirror yet, the box rebooted (epoch changed), the queue reports a gap,
        or an older box has no /clients/events endpoint.
        """
        observed = time.time()
        try:
            if self.clients is None:
                await self._snapshot_mirror(observed)
                return
            cursor = self.client_cursor or integer(self.clients.get("seq")) or 0
            # 64 events per page; 16 pages drains the whole 1,000-event
            # queue before falling back to a resync.
            for _ in range(16):
                try:
                    response = await self._get(f"/clients/events?since={cursor}")
                except RuntimeError as exc:
                    if "/clients/events" in str(exc) and "404" in str(exc):
                        await self._snapshot_mirror(observed, force_reset=True)
                        return
                    raise
                epoch = text(response.get("epoch"))
                mirror_epoch = text(self.clients.get("epoch"))
                # next_seq identifies the sequenced change-queue format. An
                # older firmware had only the new-source ring; fall back to the
                # snapshot path until it is flashed.
                if (response.get("gap") or "next_seq" not in response or
                        epoch is None or epoch != mirror_epoch):
                    await self._snapshot_mirror(observed, force_reset=True)
                    return
                if not self.apply_events(response, observed):
                    await self._snapshot_mirror(observed, force_reset=True)
                    return
                cursor = self.client_cursor
                if (integer(response.get("remaining")) or 0) <= 0:
                    break
        except RuntimeError as exc:
            self.clients_error = str(exc)

    async def once(self) -> None:
        self.polls += 1
        self.last_try = time.time()
        try:
            # Concurrent: the three are independent, and the box's httpd has a
            # single worker, so serialising them only adds latency.
            health, info, sats, _ = await asyncio.gather(
                self._get("/healthz"), self._get("/gps/info"), self._get("/gps/sats"),
                self._sync_clients(),
            )
            await self.drain(health)
        except RuntimeError as exc:
            self.failures += 1
            self.consecutive_failures += 1
            self.error = str(exc)
            self.recorder.gap(int(time.time()), 1)
            # Rebuilt on failure too, so a client that arrives mid-outage gets
            # the stale-but-honest view rather than the last good one silently.
            self.rebuild()
            return

        self.consecutive_failures = 0
        self.error = None
        self.last_ok = time.time()
        self.doc = {"health": health, "info": info, "sats": sats}
        self.history.append(
            {
                "t": self.last_ok,
                "cn0_mean": num(sats.get("mean")),
                "noise_dbm": num(info.get("noise_dbm")),
                "agc": num(info.get("agc")),
                "offset_ns": num(info.get("offset_ns")),
                "rate_ppm": num(info.get("rate_ppm")),
                "fix": num(health.get("gps_fix")),
                "used": num(sats.get("used")),
                # Cumulative since boot, so the delta over the window is what
                # says whether a fault is still happening.
                "crc": num(health.get("gps_dropped_crc")),
                "spikes": num(info.get("edge_spikes")),
                "clamps": num(info.get("servo_clamps")),
                "rescans": num(health.get("gps_rescans")),
                # The paths that are supposed to stay at zero: the receiver byte
                # stream recovering, edges the anchor path threw away, the rate
                # fit being reset, the NTP fast ring dropping, and the serial
                # errors. None of them is a reading on its own; a movement is.
                "recoveries": num(health.get("gps_stream_recoveries")),
                "anchor_no_pulse": num(health.get("gps_anchor_no_pulse")),
                "anchor_stale": num(health.get("gps_anchor_stale")),
                "anchor_gap_refused": num(health.get("gps_anchor_gap_refused")),
                "rate_resets": num(health.get("gps_rate_resets")),
                "fast_drops": num(health.get("ntp_fast_drops")),
                "dropped": num(health.get("ntp_dropped")),
                "io_errors": sum(integer(info.get(name)) or 0 for name in
                                 ("io_parity", "io_framing", "io_overrun", "tbuf_errors")),
                "io_rx": num(info.get("io_rx_bytes")),
                "io_tx": num(info.get("io_tx_bytes")),
                "skipped": num(info.get("msg_skipped")),
                "ubx": num(info.get("msg_ubx")),
                # A step at boot and a step a minute ago both read "1", so the
                # steps get the same window treatment as the faults above.
                "steps": num(info.get("servo_steps")),
                "phc_steps": num(info.get("phc_steps")),
                # Replies that took the software transmit lag instead of a
                # hardware stamp, and stamps the hardware did not deliver.
                "tx_corrected": num(health.get("ntp_tx_corrected")),
                "tx_missing": num(health.get("hw_tx_missing")),
            }
        )
        self.recorder.observe(info)
        # Takes the moving-counter baseline the first time this boot has been
        # up long enough to be settled and locked, and reads it back after.
        self.recorder.watch_counters(health, info)
        # After the append: build() reads the history this poll just added.
        self.rebuild()

    def rebuild(self) -> None:
        """Serialise the snapshot once. Called from the poller only."""
        payload = build(self)
        self.body = json.dumps(payload, separators=(",", ":")).encode()
        self.built += 1
        self.versions.append((payload.get("polled_at") or 0.0, payload))
        # The poll identity, not a hash of the bytes: two polls with identical
        # content (a quiet box) still represent different observations, and a
        # client should get its age updated.
        self.etag = f'"{payload.get("polled_at") or 0}-{self.built}"'

    def snapshot_since(self, since: float) -> dict[str, Any] | None:
        """The leaves that moved since one snapshot, or None.

        The stamp has to match a snapshot the viewer still holds exactly. A
        caller that fell off the end of the ring, or one that names a stamp
        between two polls, gets None and is answered with the whole payload.
        """
        held = list(self.versions)
        if not held:
            return None
        chosen = next((payload for stamp, payload in reversed(held) if stamp == since), None)
        if chosen is None:
            return None
        current = held[-1][1]
        changed = snapshot_delta(chosen, current)
        if changed is None:
            return None
        return {"reset": False, "since": since, "polled_at": current.get("polled_at"),
                "changed": changed}

    def recent_activity(self) -> dict[str, Any]:
        """How much the cumulative fault counters have moved lately.

        Those counters only ever climb, so a single CRC error at boot would
        otherwise keep a boot-long "warnings" badge lit with nothing behind it.
        The window is whatever history exists, up to RECENT_S; with less than
        MIN_BASELINE_S of it every field is None and nothing is claimed either
        way, because "no errors in 3 seconds" is not a clean bill of health.
        """
        now = time.time()
        if not self.history:
            return {"window_s": None, "crc": None, "spikes": None, "clamps": None,
                    "rescans": None, "io_rx": None, "io_tx": None, "skipped": None,
                    "ubx": None, "steps": None, "phc_steps": None, "tx_corrected": None,
                    "tx_missing": None, "recoveries": None, "anchor_no_pulse": None,
                    "anchor_stale": None, "anchor_gap_refused": None, "rate_resets": None,
                    "fast_drops": None, "dropped": None, "io_errors": None}
        keys = ("crc", "spikes", "clamps", "rescans", "io_rx", "io_tx", "skipped", "ubx",
                "steps", "phc_steps", "tx_corrected", "tx_missing", "recoveries",
                "anchor_no_pulse", "anchor_stale", "anchor_gap_refused", "rate_resets",
                "fast_drops", "dropped", "io_errors")
        activity: dict[str, Any] = {"window_s": None}
        activity.update({k: None for k in keys})

        # A baseline per key, not one for the whole snapshot: after a reboot the
        # oldest in-window sample predates fields that have since appeared, and a
        # shared baseline would refuse to report anything for five minutes.
        current = self.history[-1]
        window = 0.0
        for key in keys:
            base = None
            for sample in self.history:
                if now - sample["t"] <= RECENT_S and sample.get(key) is not None:
                    base = sample
                    break
            if base is None or current.get(key) is None:
                continue
            span = now - base["t"]
            if span < MIN_BASELINE_S:
                continue
            activity[key] = max(0, int(current[key] - base[key]))
            window = max(window, span)
        if window == 0.0:
            return activity
        activity["window_s"] = round(window)
        return activity

    async def loop(self) -> None:
        while True:
            started = time.monotonic()
            with contextlib.suppress(RuntimeError):
                await self.once()
            await asyncio.sleep(max(0.0, POLL_S - (time.monotonic() - started)))


def num(value: Any) -> float | None:
    if isinstance(value, bool) or value is None:
        return None
    if isinstance(value, (int, float)):
        return float(value)
    return None


def integer(value: Any) -> int | None:
    got = num(value)
    return None if got is None else int(got)


def plausible_ns(value: Any) -> int | None:
    """A nanosecond figure that could be a phase, or None.

    Applied to the PHC phase, the tie residual and the slew lag: all three are
    small by construction, and a sentinel out at 1e16 passes through every
    average it joins. See PHASE_LIMIT_NS.
    """
    got = integer(value)
    return None if got is None or abs(got) > PHASE_LIMIT_NS else got


def dop(value: Any) -> float | None:
    """A DOP the firmware could not compute.

    The box reports 0 for unknown (a real DOP is never below 0.5), and 0 would
    otherwise print as a perfect figure rather than as no figure at all.
    """
    got = num(value)
    return got if got else None


def text(value: Any, limit: int = 200) -> str | None:
    if not isinstance(value, str):
        return None
    return value[:limit]


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def bucket_grid(span: int, buckets: int, now: float | None = None) -> tuple[int, int]:
    """Where one span's bucket boundaries sit, in absolute seconds.

    They sit on multiples of the width rather than on the moment of the query,
    so a bucket label means the same seconds to every caller and on every poll.
    A label measured from the query time drifts by the poll interval, and a
    cursor comparing labels then matches nothing.
    """
    width = max(1, int(span) // max(1, buckets))
    clock = int(now if now is not None else time.time())
    return ((clock - int(span)) // width) * width, width


def sat_key(row: dict[str, Any]) -> tuple[str, Any]:
    """What makes one satellite row the same satellite as another.

    The SV alone is not enough. GPS, GLONASS, Galileo and QZSS all number from
    one, so keying on it pairs a GLONASS row with a GPS row and every satellite
    looks like it moved.
    """
    return (row["constellation"], row["sv"])


def sat_rows_delta(old: list[dict[str, Any]], new: list[dict[str, Any]]) -> tuple[list, list]:
    """Satellite rows that moved, and satellites that left, keyed on both.

    A row that moved travels as only the fields that moved. Elevation and
    azimuth hold still for minutes, so the usual row carries a pseudorange
    residual and nothing else. A satellite that appears travels whole, because
    the caller has never seen it, and so does one that leaves.
    """
    keys_new = {sat_key(row) for row in new}
    held = {sat_key(row): row for row in old}
    moved = []
    for row in new:
        before = held.get(sat_key(row))
        if before is None:
            moved.append(row)
            continue
        diff = {key: value for key, value in row.items() if before.get(key) != value}
        if diff:
            moved.append(dict(diff, constellation=row["constellation"], sv=row["sv"]))
    gone = [row for row in old if sat_key(row) not in keys_new]
    return moved, gone


def snapshot_delta(old: dict[str, Any], new: dict[str, Any]) -> dict[str, Any] | None:
    """The leaves that moved between two snapshots, or None if they differ in shape.

    Paths are dotted, so the caller splits one string rather than walking a
    tree it does not hold. The satellite rows are the one list in the payload,
    so they travel as rows keyed on the satellite instead of as a path.
    """
    changed: dict[str, Any] = {}

    def walk(prefix: str, left: Any, right: Any) -> bool:
        if isinstance(left, dict) and isinstance(right, dict):
            if set(left) != set(right):
                return False
            for key in left:
                if not walk(prefix + key + ".", left[key], right[key]):
                    return False
            return True
        if left != right:
            changed[prefix[:-1]] = right
        return True

    rows_old = old.get("sats")
    rows_new = new.get("sats")
    if rows_old is None or rows_new is None:
        return None
    scalars_old = {k: v for k, v in old.items() if k != "sats"}
    scalars_new = {k: v for k, v in new.items() if k != "sats"}
    if not walk("", scalars_old, scalars_new):
        return None
    moved, gone = sat_rows_delta(rows_old, rows_new)
    if moved or gone:
        changed["sats"] = {"rows": moved, "removed": gone}
    return changed


def sat_table(poller: "Poller") -> list[dict[str, Any]]:
    """Every satellite row, cleaned, strongest signal first.

    The full row shape, because the CSV export names fields no view draws. The
    JSON endpoint projects it down to SAT_FIELDS on the way out.
    """
    raw = (poller.doc.get("sats") or {}).get("sats") or []
    rows = [row for row in (clean_sat(s) for s in raw) if row is not None]
    rows.sort(key=lambda s: (-(s["cno"] or 0), s["constellation"], s["sv"]))
    return rows


def clean_sat(raw: Any) -> dict[str, Any] | None:
    """One satellite row, with the receiver's sentinels resolved.

    Elevation -91 is what NAV-SAT carries before there is a fix: the field is
    an int8 and the receiver leaves the azimuth at 0 too. It is not a real
    geometry, so the row gets no sky position and the page says so, rather than
    stacking every satellite on the horizon at due north.
    """
    if not isinstance(raw, dict):
        return None

    gnss = integer(raw.get("gnss"))
    sv = integer(raw.get("sv"))
    if gnss is None or sv is None:
        return None

    flags = integer(raw.get("flags")) or 0
    elevation = num(raw.get("elev"))
    azimuth = num(raw.get("azim"))

    has_geometry = elevation is not None and elevation >= -90.0 and azimuth is not None
    cno = num(raw.get("cno"))

    return {
        "gnss": gnss,
        "constellation": GNSS.get(gnss, f"gnss {gnss}"),
        "sv": sv,
        "cno": None if cno is None else round(clamp(cno, 0, 99), 1),
        "elev": None if not has_geometry else round(clamp(elevation, 0, 90), 1),
        "azim": None if not has_geometry else round(clamp(azimuth, 0, 359.9), 1),
        "has_geometry": has_geometry,
        "prres_cm": num(raw.get("prres_cm")),
        "used": bool(flags & FLAG_USED),
        "healthy": bool(flags & FLAG_HEALTHY),
        "ephemeris": bool(flags & FLAG_EPH),
        "quality": flags & 0x07,
    }


def verdict(doc: dict[str, Any], healthy: bool, recent: dict[str, Any]) -> tuple[str, str, list[str]]:
    """The one-line answer, and the reasons behind it.

    State notes come from the current fields; fault counts come from `recent`
    deltas, not the boot totals, so a transient at start-up stops being an
    accusation once it stops happening.
    """
    health = doc.get("health", {})
    info = doc.get("info", {})
    sats_doc = doc.get("sats", {})
    notes: list[str] = []

    if not health.get("link_up"):
        notes.append("link down")
    if health.get("time_set") is False:
        notes.append("clock not set")
    if health.get("gps_time_valid") is False:
        notes.append("time not valid")
    if info.get("ant_short"):
        notes.append("antenna short")
    if info.get("ant") not in (None, "ok"):
        notes.append(f"antenna {info.get('ant')}")
    if info.get("jam") not in (None, "unknown", "ok"):
        notes.append(f"jamming {info.get('jam')}")
    if sats_doc.get("age_ms") is not None and num(sats_doc["age_ms"]) > 10000:
        notes.append("satellite data stale")
    # These notes report states rather than counts. A state is true while it
    # holds and gone when it does not, so it needs no window.
    if health.get("gps_stream_stalled"):
        notes.append("receiver stream stalled")
    silent = num(health.get("gps_task_silent_s")) or 0.0
    if silent > 5.0:
        notes.append(f"receiver task silent {silent:.0f} s")
    if health.get("ntp_demoted"):
        notes.append("demoted by the dispersion gate")
    if health.get("gps_fallback"):
        notes.append(f"on fallback for {integer(health.get('fallback_age_s')) or 0} s")

    baud = num(info.get("baud")) or 9600.0
    window = recent.get("window_s")
    if window and recent.get("io_tx") is not None:
        # Ten bits on the wire per byte, 8N1. Warn only well into the range
        # where a NAV-SAT burst starts queueing behind other traffic.
        util = (recent["io_tx"] * 10.0) / (window * max(1200.0, baud))
        if util > 0.75:
            notes.append(f"link at {util * 100:.0f}%")
    # This used to sum recent["io_parity"], "io_framing" and "io_overrun", and
    # none of those three was ever a key of recent_activity, so the sum was
    # always zero and the note never fired. io_errors is the same figure, keyed.
    wire = recent.get("io_errors") or 0
    if wire:
        notes.append(f"{wire} wire errors")
    # The counters that are meant to stay at zero. Reported as a movement, not a
    # total: a box that dropped one reply at boot should not stay accused.
    for key, label in (("recoveries", "receiver stream recoveries"),
                       ("anchor_gap_refused", "edges refused after a gap"),
                       ("anchor_stale", "stale edges"),
                       ("rate_resets", "rate fit resets"),
                       ("fast_drops", "NTP fast-path drops"),
                       ("tx_missing", "missing hardware stamps")):
        moved = recent.get(key) or 0
        if moved:
            notes.append(f"{moved} {label} in {round(window or 0)} s")
    # rbuf_peak is the boot high-water mark, not a state: one byte queued during
    # the start-up burst kept the headline at "Locked, with warnings" for the
    # life of the boot. The current backlog is the state; the peak is in the
    # details and is no longer an accusation.
    if (num(info.get("rbuf_pending")) or 0) > 0:
        notes.append(f"{integer(info['rbuf_pending'])} B waiting in the receive buffer")

    if window:
        for key, label in (("crc", "bad frames"), ("spikes", "edge spikes"),
                           ("clamps", "rate clamps"), ("rescans", "line rescans")):
            if recent.get(key):
                notes.append(f"{recent[key]} {label} in {window} s")

    fix = integer(health.get("gps_fix")) or 0
    if not healthy:
        return "bad", "Box unreachable", notes
    if not health.get("ntp_synced"):
        if fix >= 2:
            return "warn", "Fix, but PPS not locked", notes
        return "warn", "No fix", notes
    if notes:
        return "warn", "Locked, with warnings", notes
    return "good", "Locked", notes


def _mask_ip(ip: str) -> str:
    try:
        addr = ipaddress.ip_address(ip)
        if addr.version == 4:
            parts = ip.split(".")
            return ".".join(parts[:3] + ["x"])
        net = ipaddress.ip_network((addr, 64), strict=False)
        return f"{net.network_address}/64"
    except ValueError:
        return ip


_rates_cache: dict[str, Any] = {"t": 0.0, "qpm": {}, "malformed": {}, "faults": {}}


def rolling_rates(
    now: float,
) -> tuple[dict[str, float], dict[str, int] | None, dict[str, dict[str, int]] | None]:
    """Recent queries per minute, malformed count and other faults per source.

    All of it comes from the 5-minute usage bins, so the window sits on the bin
    grid and lands between 15 and 20 minutes.

    The board's counters are lifetime, so an old KOD would flag a source for the
    life of its entry. Malformed and faults are None when the history cannot be
    read, and the callers then fall back to the lifetime count.
    """
    if now - _rates_cache["t"] < QPM_CACHE_S:
        return _rates_cache["qpm"], _rates_cache["malformed"], _rates_cache["faults"]
    qpm: dict[str, float] = {}
    malformed: dict[str, int] | None = {}
    faults: dict[str, dict[str, int]] | None = {}
    try:
        bin_s = CLIENT_USAGE_BIN_S
        start = int((now - CLIENT_QPM_WINDOW_S) // bin_s * bin_s)
        minutes = max(1.0, (now - start) / 60.0)
        db = sqlite3.connect(f"file:{DB_PATH}?mode=ro", uri=True)
        rows = db.execute(
            "SELECT ip, SUM(queries), SUM(malformed), SUM(kod), SUM(limited), SUM(failed)"
            " FROM client_usage WHERE bin >= ? GROUP BY ip",
            (start,),
        ).fetchall()
        db.close()
        for ip_value, queries, malformed_count, kod, limited, failed in rows:
            ip = text(ip_value)
            if not ip:
                continue
            if queries and queries > 0:
                qpm[ip] = float(queries) / minutes
            if malformed_count and malformed_count > 0:
                malformed[ip] = int(malformed_count)
            recent = {name: int(value or 0)
                      for name, value in (("kod", kod), ("limited", limited), ("failed", failed))
                      if value}
            if recent:
                faults[ip] = recent
    except sqlite3.Error:
        qpm = {}
        malformed = None
        faults = None
    _rates_cache["t"] = now
    _rates_cache["qpm"] = qpm
    _rates_cache["malformed"] = malformed
    _rates_cache["faults"] = faults
    return qpm, malformed, faults


def client_flags(row: dict[str, Any]) -> list[str]:
    """Behaviour flags for one client row: faults first, then rate shape.

    Fast compares the rolling rate with the rate the client's own poll
    exponent explains. A fixed floor alone flagged legitimate poll 4 and 5
    clients, which ask for 16 s or 32 s intervals.
    """
    flags: list[str] = []

    def recent(name: str, lifetime_key: str) -> bool:
        """Whether a lifetime counter is also a current fault.

        The board counts these for the life of the table entry. Only flag while
        the rolling window has any, so one old rejected packet or one old KOD
        does not stay lit until the entry is evicted. When the history cannot
        be read (None) the lifetime count is kept rather than hidden.
        """
        window = row.get(f"{name}_15m")
        return bool(row.get(lifetime_key)) and (window is None or window > 0)

    if recent("kod", "kod"):
        flags.append("kod")
    if recent("limited", "limited"):
        flags.append("limited")
    if recent("malformed", "malformed"):
        flags.append("malformed")
    if recent("failed", "failed"):
        flags.append("failed")
    # Control requests are not counted per window: a mode 6 packet is a config
    # probe, and one is worth showing whichever minute it arrived in.
    if row.get("control"):
        flags.append("control")
    if (row.get("qpm_15m") or 0.0) > fast_qpm_limit(row):
        flags.append("fast")
    if (row.get("peak_minute") or 0) >= CLIENT_BURST_PEAK:
        flags.append("burst")
    return flags


def client_rows(poller: Poller) -> tuple[list[dict[str, Any]], dict[str, dict[str, Any]],
                                        dict[str, Any]]:
    """Every mirror row, decorated, sorted into display order, and indexed.

    The index is keyed by the real address, so a delta can find the decorated
    row for an address that just moved without walking the list. The caller has
    to check the mirror exists first.
    """
    raw = poller.clients
    now = time.time()
    uptime = integer(raw.get("uptime_s")) or 0
    qpm_by_ip, malformed_by_ip, faults_by_ip = rolling_rates(now)
    rows: list[dict[str, Any]] = []
    # Keyed by the real address, not the masked one the page shows, so a delta
    # can match the addresses the board reported against the rows it built.
    by_ip: dict[str, dict[str, Any]] = {}
    for row in raw.get("clients") or []:
        if not isinstance(row, dict):
            continue
        ip = text(row.get("ip"))
        if not ip:
            continue
        origin = poller.enricher.get(ip) or {}
        first = integer(row.get("first_seen_s"))
        last = integer(row.get("last_seen_s"))
        last_age = None if last is None else max(0, uptime - last)
        idle = last_age is not None and last_age > CLIENT_IDLE_S
        # The mirror holds the row's last event snapshot, including a
        # per-minute counter that resets on the board every minute. Zero it
        # once the row has gone a minute without an observation or is idle.
        per_minute = integer(row.get("per_minute")) or 0
        if idle or (last_age is not None and last_age >= CLIENT_CURRENT_MINUTE_S):
            per_minute = 0
        malformed_15m = None if malformed_by_ip is None else int(malformed_by_ip.get(ip, 0))
        recent_faults = {} if faults_by_ip is None else (faults_by_ip.get(ip) or {})
        shapes = row.get("malformed_shapes")
        shapes = [text(shape, 8) for shape in shapes if isinstance(shape, str)] \
            if isinstance(shapes, list) else []
        malformed_last = row.get("malformed_last")
        if isinstance(malformed_last, dict):
            malformed_last = {
                "len": integer(malformed_last.get("len")) or 0,
                "b0": integer(malformed_last.get("b0")) or 0,
                "head": text(malformed_last.get("head"), 16) or "",
            }
        else:
            malformed_last = None
        entry: dict[str, Any] = {
            "ip": _mask_ip(ip) if CLIENT_IPS == "masked" else ip,
            "family": integer(row.get("family")),
            "queries": integer(row.get("requests")) or 0,
            "answered": integer(row.get("answered")) or 0,
            "kod": integer(row.get("kod")) or 0,
            "limited": integer(row.get("limited")) or 0,
            "malformed": integer(row.get("malformed")) or 0,
            "malformed_short": integer(row.get("malformed_short")) or 0,
            "malformed_v1": integer(row.get("malformed_v1")) or 0,
            "malformed_version": integer(row.get("malformed_version")) or 0,
            "malformed_mode": integer(row.get("malformed_mode")) or 0,
            "malformed_shapes": shapes,
            "malformed_last": malformed_last,
            "failed": integer(row.get("failed")) or 0,
            "control": integer(row.get("control")) or 0,
            "v3": integer(row.get("v3")) or 0,
            "v4": integer(row.get("v4")) or 0,
            "per_minute": per_minute,
            "idle": idle,
            "last_poll": integer(row.get("last_poll")),
            "poll_min": integer(row.get("poll_min")),
            "poll_max": integer(row.get("poll_max")),
            "peak_minute": integer(row.get("peak_minute")) or 0,
            "qpm_15m": round(qpm_by_ip.get(ip, 0.0), 2),
            "malformed_15m": malformed_15m,
            "kod_15m": None if faults_by_ip is None else int(recent_faults.get("kod", 0)),
            "limited_15m": None if faults_by_ip is None else int(recent_faults.get("limited", 0)),
            "failed_15m": None if faults_by_ip is None else int(recent_faults.get("failed", 0)),
            "first_seen_age_s": None if first is None else max(0, uptime - first),
            "last_seen_age_s": last_age,
            "asn": origin.get("asn"),
            "as_name": origin.get("as_name"),
            "prefix": origin.get("prefix"),
            "country": origin.get("country"),
            "ptr": origin.get("ptr"),
        }
        entry["flags"] = client_flags(entry)
        rows.append(entry)
        by_ip[ip] = entry
    rows.sort(key=lambda r: (1 if r["idle"] else 0, -r["per_minute"], -r["queries"],
                            r["last_seen_age_s"] if r["last_seen_age_s"] is not None else 1e9))
    age = None if not poller.clients_last_ok else round(now - poller.clients_last_ok, 1)
    stale = poller.clients_last_ok == 0 or (now - poller.clients_last_ok) > max(10.0, POLL_S * 4)
    return rows, by_ip, {
        "available": True,
        "error": poller.clients_error,
        "age_s": age,
        "stale": stale,
        "epoch": text(raw.get("epoch")),
        "seq": integer(raw.get("seq")),
        "uptime_s": uptime,
        "window_s": integer(raw.get("window_s")),
        "idle_s": CLIENT_IDLE_S,
        "malformed_window_s": CLIENT_QPM_WINDOW_S,
        "table_slots": integer(raw.get("table_slots")) or 256,
        "tracked": integer(raw.get("tracked")) or 0,
        "active": integer(raw.get("active")) or 0,
        "distinct": integer(raw.get("distinct")) or 0,
        "evictions": integer(raw.get("evictions")) or 0,
        "totals": raw.get("totals") if isinstance(raw.get("totals"), dict) else {},
    }


def build_clients(poller: Poller, limit: int | None = None) -> dict[str, Any]:
    """The whole table, or a slice of it, in the shape the pages expect."""
    raw = poller.clients
    now = time.time()
    if raw is None:
        return {
            "available": False,
            "error": poller.clients_error,
            "age_s": None if not poller.clients_last_ok else round(now - poller.clients_last_ok, 1),
            "stale": True,
        }
    rows, _by_ip, payload = client_rows(poller)
    fetched = len(rows)
    if limit is not None and limit > 0:
        rows = rows[:limit]
    payload["fetched"] = fetched
    payload["top"] = len(rows)
    payload["mirror"] = {
        "epoch": text(raw.get("epoch")),
        "seq": integer(raw.get("seq")),
        "observed_at": poller.clients_last_ok or None,
        "age_s": payload["age_s"],
        "stale": payload["stale"],
        "rows": fetched,
        "restored": poller.mirror_restored,
        "reset": poller.mirror_reset,
        "coalesced": integer(raw.get("coalesced")) or 0,
        "last_events": integer(raw.get("last_events")) or 0,
        "last_updates": integer(raw.get("last_updates")) or 0,
    }
    payload["clients"] = rows
    return payload


def client_summary(poller: Poller, limit: int = CLIENT_TOP) -> dict[str, Any]:
    """The client headline for the sky view, with no row list.

    The rows belong to /api/clients, which answers a `since` cursor. Embedding
    them in the snapshot made that payload 68 percent larger and handed the
    browser the same table twice, once as a delta and once whole.
    """
    out = build_clients(poller, limit)
    out.pop("clients", None)
    return out


def clients_delta(poller: Poller, since: int, limit: int | None) -> dict[str, Any] | None:
    """What moved since `since`, or None when a delta cannot answer it.

    The caller reports the sequence it last saw. Everything the viewer applied
    after that is folded here into one change set: the rows that moved, the
    addresses that left the table, and the display order of the page. A busy
    table then costs the addresses that moved plus a list of order keys,
    instead of the whole table again.

    Three things mean the answer has to be a whole table instead: the cursor is
    ahead of the mirror, the epoch changed, or the cursor fell off the end of
    the ring. Each returns None and the caller sends the table.
    """
    raw = poller.clients
    if raw is None:
        return None
    epoch = text(raw.get("epoch"))
    seq = integer(raw.get("seq"))
    if seq is None or since > seq:
        return None
    ring = poller.client_events
    floor = poller.client_floor
    if text(floor.get("epoch")) != epoch:
        return None
    if ring:
        if text(ring[0].get("epoch")) != epoch:
            return None
        # Older than the oldest page we still hold. Answering from the rest
        # would show a table that is quietly wrong, so it answers whole.
        if since < (integer(ring[0].get("from")) or 0):
            return None
        # The newest page has to reach the present. A gap here means changes
        # were applied without being recorded, and the delta would be short.
        if (integer(ring[-1].get("to")) or 0) < seq:
            return None
    elif since < (integer(floor.get("from")) or 0):
        return None
    moved: dict[str, dict[str, Any]] = {}
    gone: dict[str, None] = {}
    for page in ring:
        if text(page.get("epoch")) != epoch:
            continue
        if (integer(page.get("to")) or 0) <= since:
            continue
        for address, row in (page.get("upserts") or {}).items():
            moved[address] = row
        for address in page.get("evicted") or []:
            gone[address] = None
    rows, by_ip, payload = client_rows(poller)
    page_rows = rows[:limit] if limit is not None and limit > 0 else rows
    changed = [by_ip[address] for address in moved if address in by_ip]
    masked = CLIENT_IPS == "masked"
    # The rolling rate, the zeroed per-minute counter and the flags all move
    # with the clock rather than with the board, so a row can change on the
    # page without the mirror moving. They travel as one compact list per
    # address, and the caller has the row already for everything else.
    rates = {row["ip"]: [
        row["qpm_15m"], row["per_minute"], row["malformed_15m"], row["kod_15m"],
        row["limited_15m"], row["failed_15m"], row["flags"],
    ] for row in page_rows}
    return {
        "reset": False,
        "box": BOX_HOST,
        "generated": time.time(),
        "epoch": epoch,
        "seq": seq,
        "since": since,
        "fetched": len(rows),
        "top": len(page_rows),
        "changed": len(changed),
        "rows": changed,
        # Removals are applied before the rows, so an address that left and
        # came back inside the same change set ends up present, which is the
        # state the board reported.
        "removed": [(text(ip) and (_mask_ip(ip) if masked else ip)) for ip in gone],
        "order": [row["ip"] for row in page_rows],
        "rates": rates,
        "meta": payload,
    }


def _spread_bins(counts: tuple[int, ...], bins: list[int], wall_first: float,
                 span: float, bin_s: int = CLIENT_USAGE_BIN_S
                 ) -> list[tuple[int, tuple[int, ...], float, float]]:
    """Cut a set of counts across the named bins, in proportion to the time
    each bin covers. A bin that gets nothing is not written."""
    rows: list[tuple[int, tuple[int, ...], float, float]] = []
    for b in bins:
        lo = max(0.0, b - wall_first)
        hi = min(span, b + bin_s - wall_first)
        if hi <= lo:
            continue
        delta = tuple(int(c * hi / span) - int(c * lo / span) for c in counts)
        if any(delta):
            rows.append((b, delta, wall_first + lo, wall_first + hi))
    return rows


def _first_sight_rows(
    counts: tuple[int, ...], wall_first: float, wall_last: float, now: float
) -> list[tuple[int, tuple[int, ...], float, float]]:
    """Place a source's first-seen counts in the bins it was active in.

    The board reports counts for the entry's whole life. Dumping them in the
    bin of the first sample lost a short burst and made a long-lived source
    look like a burst. Spreading them over first_seen_s to last_seen_s gives
    the average rate the source ran at, and the bin count is capped so an old
    entry cannot write a long history of empty bins.
    """
    bin_s = CLIENT_USAGE_BIN_S
    wall_first = min(wall_first, now)
    wall_last = min(max(wall_last, wall_first), now)
    last_bin = int(wall_last // bin_s * bin_s)
    span = wall_last - wall_first
    if span < 1.0:
        return [(last_bin, tuple(counts), wall_first, wall_last)]
    bins = list(range(int(wall_first // bin_s * bin_s), last_bin + bin_s, bin_s))
    capped = len(bins) > CLIENT_FIRST_SPREAD_BINS
    if capped:
        window_start = int((now - CLIENT_QPM_WINDOW_S) // bin_s * bin_s)
        if last_bin >= window_start:
            bins = [b for b in bins if b >= window_start]
        else:
            bins = bins[-CLIENT_FIRST_SPREAD_BINS:]
    rows = _spread_bins(counts, bins, wall_first, span)
    if not rows and not capped:
        rows.append((last_bin, tuple(counts), wall_first, wall_last))
    return rows


def _gap_rows(counts: tuple[int, ...], gap_first: float,
              gap_last: float) -> list[tuple[int, tuple[int, ...], float, float]]:
    """Place a delta over the bins the gap it covers spans, with no cap.

    The counts really did arrive across the gap, so they go across the gap.
    The cap in the first-sight path does not apply here: it exists to stop an
    old entry writing a long history, and a gap is a known stretch of time
    rather than a lifetime.
    """
    bin_s = CLIENT_USAGE_BIN_S
    span = gap_last - gap_first
    if span < 1.0:
        return [(int(gap_last // bin_s * bin_s), tuple(counts), gap_first, gap_last)]
    bins = list(range(int(gap_first // bin_s * bin_s),
                      int(gap_last // bin_s * bin_s) + bin_s, bin_s))
    return _spread_bins(counts, bins, gap_first, span)


def fast_qpm_limit(row: dict[str, Any]) -> float:
    """Queries per minute the client's own fastest poll exponent explains."""
    poll = row.get("poll_min")
    if poll is None:
        return CLIENT_FAST_QPM
    try:
        expected = 60.0 / (2.0 ** max(0, min(255, int(poll))))
    except (TypeError, ValueError, OverflowError):
        return CLIENT_FAST_QPM
    return max(CLIENT_FAST_QPM, expected * CLIENT_FAST_MARGIN)


def _usage_delta(row: tuple[Any, ...], prev: tuple[Any, ...] | None) -> list[int]:
    counters = [int(value or 0) for value in row[6:13]]
    if prev is None:
        return [0] * 6 + [0]
    if prev[1] == row[1] and counters[0] >= int(prev[6] or 0):
        return [max(0, value - int(old or 0)) for value, old in zip(counters, prev[6:13])]
    return counters


def build_client_history(span: int) -> dict[str, Any]:
    """Bucketed client usage from the viewer's own samples and usage bins.

    The board's hot table is authoritative for live state. This function reads
    the viewer's history: summary samples every CLIENT_RECORD_S for the overall charts,
    and 5-minute per-source deltas for the top-clients and top-ASN tables. It
    never touches the board, and it never touches the live table either. That
    split is the point: two grouped aggregations over a week of bins are not
    work a 10-second live refresh should be paying for.
    """
    if span not in CLIENT_USAGE_SPANS:
        span = min(CLIENT_USAGE_SPANS, key=lambda candidate: abs(candidate - span))
    bucket_s = CLIENT_USAGE_SPANS[span]
    now = time.time()
    since = int(now - span)
    samples: list[tuple[Any, ...]] = []
    usage: list[tuple[Any, ...]] = []
    previous: tuple[Any, ...] | None = None
    try:
        db = sqlite3.connect(f"file:{DB_PATH}?mode=ro", uri=True)
        previous = db.execute(
            "SELECT t, epoch, distinct_est, tracked, active, evictions, requests, answered,"
            " kod, limited, malformed, failed, control FROM client_samples"
            " WHERE t < ? ORDER BY t DESC LIMIT 1", (since,)
        ).fetchone()
        samples = db.execute(
            "SELECT t, epoch, distinct_est, tracked, active, evictions, requests, answered,"
            " kod, limited, malformed, failed, control FROM client_samples"
            " WHERE t >= ? ORDER BY t", (since,)
        ).fetchall()
        usage = db.execute(
            "SELECT ip, family, SUM(queries), SUM(answered), SUM(kod), SUM(limited),"
            " SUM(malformed), SUM(failed), SUM(control), SUM(v3), SUM(v4),"
            " MIN(first_t), MAX(last_t), MAX(asn), MAX(as_name), MAX(prefix),"
            " MAX(country), MAX(ptr) FROM client_usage WHERE bin >= ? GROUP BY ip"
            " ORDER BY SUM(queries) DESC", (since - CLIENT_USAGE_BIN_S,)
        ).fetchall()
        db.close()
    except sqlite3.Error:
        samples = []
        usage = []

    grouped: dict[int, dict[str, Any]] = {}
    prev_t: float | None = None
    for row in samples:
        deltas = _usage_delta(row, previous)
        # A gap in sampling charges the whole jump to the bucket the next
        # sample lands in, which puts a spike on the chart wherever the viewer
        # was restarted. The traffic arrived across the gap, so it is spread
        # across the buckets that gap covers. The bucket list is already one
        # entry per bucket across the span, so this does not change its size.
        gap_s = 0.0 if prev_t is None else max(0.0, float(row[0]) - prev_t)
        prev_t = float(row[0])
        previous = row
        if gap_s > bucket_s:
            first = float(row[0]) - gap_s
            parts = _spread_bins(deltas, list(range(int(first // bucket_s * bucket_s),
                                                    int(float(row[0]) // bucket_s * bucket_s)
                                                    + bucket_s, bucket_s)),
                                 first, gap_s, bucket_s)
            pairs = [(key, part) for key, part, _first, _last in parts]
        else:
            pairs = [(int(float(row[0]) // bucket_s * bucket_s), deltas)]
        for key, part in pairs:
            bucket = grouped.setdefault(key, {
                "t": key, "queries": 0, "answered": 0, "kod": 0, "limited": 0,
                "malformed": 0, "failed": 0, "control": 0,
                "distinct": None, "active": None, "tracked": None,
            })
            for name, value in zip(("queries", "answered", "kod", "limited", "malformed", "failed", "control"), part):
                bucket[name] += value
        for name, index in (("distinct", 2), ("tracked", 3), ("active", 4)):
            value = integer(row[index])
            if value is not None:
                bucket[name] = value if bucket[name] is None else max(bucket[name], value)

    buckets: list[dict[str, Any]] = []
    if grouped:
        start = min(grouped)
        end = int(now // bucket_s * bucket_s)
        for key in range(start, end + bucket_s, bucket_s):
            bucket = grouped.get(key)
            if bucket is None:
                bucket = {"t": key, "queries": 0, "answered": 0, "kod": 0, "limited": 0,
                          "malformed": 0, "failed": 0, "control": 0,
                          "distinct": None, "active": None, "tracked": None}
            buckets.append(bucket)

    clients: list[dict[str, Any]] = []
    for row in usage:
        full_ip = text(row[0]) or ""
        if not full_ip:
            continue
        origin = poller.enricher.get(full_ip) or {}
        clients.append({
            "ip": _mask_ip(full_ip) if CLIENT_IPS == "masked" else full_ip,
            "family": integer(row[1]),
            "queries": integer(row[2]) or 0,
            "answered": integer(row[3]) or 0,
            "kod": integer(row[4]) or 0,
            "limited": integer(row[5]) or 0,
            "malformed": integer(row[6]) or 0,
            "failed": integer(row[7]) or 0,
            "control": integer(row[8]) or 0,
            "v3": integer(row[9]) or 0,
            "v4": integer(row[10]) or 0,
            "first_t": num(row[11]),
            "last_t": num(row[12]),
            "last_seen_age_s": None if row[12] is None else max(0, round(now - float(row[12]), 1)),
            "asn": origin.get("asn") or text(row[13]),
            "as_name": origin.get("as_name") or text(row[14]),
            "prefix": origin.get("prefix") or text(row[15]),
            "country": origin.get("country") or text(row[16]),
            "ptr": origin.get("ptr") or text(row[17]),
        })

    groups: dict[str, dict[str, Any]] = {}
    for client in clients:
        asn = client.get("asn") or "unknown"
        group = groups.setdefault(asn, {
            "asn": client.get("asn") or "unknown",
            "as_name": client.get("as_name"),
            "country": client.get("country"),
            "clients": 0,
            "queries": 0,
            "answered": 0,
            "limited": 0,
            "malformed": 0,
        })
        group["clients"] += 1
        group["queries"] += client["queries"]
        group["answered"] += client["answered"]
        group["limited"] += client["limited"]
        group["malformed"] += client["malformed"]
        if not group.get("as_name") and client.get("as_name"):
            group["as_name"] = client["as_name"]
        if not group.get("country") and client.get("country"):
            group["country"] = client["country"]
    top_asns = sorted(groups.values(), key=lambda item: -item["queries"])[:20]

    totals = {
        name: sum(bucket[name] for bucket in buckets)
        for name in ("queries", "answered", "kod", "limited", "malformed", "failed", "control")
    }
    distinct_peak = max((integer(row[2]) or 0 for row in samples), default=0)
    observed_s = max(1, samples[-1][0] - samples[0][0]) if len(samples) > 1 else 0
    summary = {
        "queries": totals["queries"],
        "answered": totals["answered"],
        "kod": totals["kod"],
        "limited": totals["limited"],
        "malformed": totals["malformed"],
        "failed": totals["failed"],
        "control": totals["control"],
        "clients": len(clients),
        "distinct_peak": distinct_peak,
        "avg_per_min": round(totals["queries"] / (observed_s / 60.0), 2) if observed_s else 0.0,
        "observed_s": observed_s,
        "top_asn": top_asns[0]["asn"] if top_asns else None,
        "samples": len(samples),
    }
    return {
        "box": BOX_HOST,
        "generated": now,
        "span": span,
        "bucket_s": bucket_s,
        "masked": CLIENT_IPS == "masked",
        "summary": summary,
        "buckets": buckets,
        "top_clients": clients[:20],
        "top_asns": top_asns,
    }


def build_client_usage(span: int, top: int = 0) -> dict[str, Any]:
    """History and the live table in one payload, for a caller that wants both.

    The clients page does not use this any more. It asks for the halves
    separately, so the live table can be refreshed by delta on a short timer
    while the history waits on a longer one.
    """
    payload = build_client_history(span)
    live = build_clients(poller, top)
    payload["live"] = live
    payload["summary"]["active_now"] = live.get("active")
    payload["summary"]["tracked_now"] = live.get("tracked")
    return payload


# Names for the firmware's rate-reset reasons, so the page can say "gap" instead
# of "2". The firmware numbers them in gps_time.h and nothing else names them.
RESET_REASONS = {
    1: "three edges refused in a row",
    2: "no edge for more than 3 s",
    3: "the reference jumped",
    4: "the system clock was stepped",
}

# Rate limits for the moving counters, per the unit each is quoted in. They sit
# an order of magnitude above what a healthy box produces, since the aim is to
# catch a board that has changed character rather than a bad day.
MOVING_LIMITS = {
    "per hour": 2.0,
    "per 10k requests": 500.0,
}

# A missing pulse is not a per-million event: this box produces three or four
# an hour, which reads as a few thousand per million and tells the reader
# nothing. Counted per hour with its own limit, three an hour is a Tuesday and
# thirty is a fault.
REJECTED_PPS_LIMIT = 12.0


def counter_snapshot(health: dict[str, Any], info: dict[str, Any]) -> dict[str, int]:
    """The counters a baseline stores, with the denominators they run against.

    Self-contained on purpose: a row can be read later and turned back into a
    rate without asking the board what it counted.
    """
    return {
        "rate_resets": integer(health.get("gps_rate_resets")) or 0,
        "steps": integer(info.get("servo_steps")) or 0,
        "dropped": integer(health.get("ntp_dropped")) or 0,
        "tx_corrected": integer(health.get("ntp_tx_corrected")) or 0,
        # The two the missing-pulse count is derived from, since it is not a
        # counter of its own.
        "pps": integer(health.get("gps_pps_count")) or 0,
        "uptime_s": int(num(health.get("uptime")) or 0),
        # Edges the latency probe discarded; they are part of the shortfall,
        # not absent GPS pulses.
        "probe_drops": integer(info.get("pps_latency_dropped")) or 0,
    }


def _reset_reason(code: int | None) -> str | None:
    """The firmware's last rate-reset reason, in words."""
    if not code:
        return None
    return RESET_REASONS.get(int(code), f"unknown ({code})")


def _moving(key: str, name: str, total: Any, base: float, why: str,
            *, per_hour: bool = False, per_10k: bool = False,
            parts: dict[str, int] | None = None, since: int | None = None,
            window_s: float | None = None, settled: bool = True,
            limit: float | None = None, origin: str = "boot") -> dict[str, Any]:
    """One counter that is expected to move, with its rate and its limit.

    `base` is the lifetime denominator: seconds of uptime for the servo
    counters, PPS edges for the receiver ones, requests or replies for the NTP
    ones. `since` is the counter at the baseline and `window_s` the seconds
    since, which give the rate after the box settled rather than while it came
    up. With no window there is no rate, and boot_rate keeps the boot figure
    for the tooltip.
    """
    got = integer(total) or 0
    if per_hour:
        unit, suffix, step = "per hour", "/h", 3600.0
    elif per_10k:
        unit, suffix, step = "per 10k requests", "/10k", 1e4
    else:
        unit, suffix, step = "per million edges", "/M", 1e6
    boot_rate = round(got * step / base, 2) if base else None
    rate, moved = boot_rate, got
    if since is not None and window_s:
        moved = max(0, got - int(since))
        rate = round(moved * step / float(window_s), 2)
    elif not settled:
        # No baseline yet. A figure from power-on includes the startup residue
        # this whole mechanism exists to set aside, so it is not offered as a
        # rate; it stays in the payload as boot_rate and the tooltip can use it.
        rate, moved = None, None
    return {
        "key": key,
        "name": name,
        "total": got,
        "moved": moved,
        "why": why,
        "rate": rate,
        "boot_rate": boot_rate,
        "rate_unit": unit,
        "rate_suffix": suffix,
        "limit": MOVING_LIMITS.get(unit) if limit is None else limit,
        "parts": parts,
        "origin": origin,
    }


def build(poller: Poller) -> dict[str, Any]:
    # `have_data` is "there is something to draw"; `ok` is "the box answered just
    # now". They differ while a poll is failing: the numbers are then real but
    # old, so the page keeps them, dims them, and says how old they are rather
    # than blanking out.
    if not poller.doc:
        return {
            "ok": False,
            "have_data": False,
            "error": poller.error,
            "box": BOX_HOST,
            "polled_at": poller.last_ok or None,
            "polls": poller.polls,
            "failures": poller.failures,
            "consecutive_failures": poller.consecutive_failures,
            "verdict": {"state": "bad", "headline": "Box unreachable", "notes": [poller.error or "no response"]},
            "clients": client_summary(poller),
        }

    health = poller.doc["health"]
    info = poller.doc["info"]
    sats_doc = poller.doc["sats"]
    sats = sat_table(poller)

    healthy = poller.error is None
    recent = poller.recent_activity()
    # Denominators for the moving counters below. All three come from the box,
    # so the rates stay correct across a viewer restart.
    uptime = num(health.get("uptime")) or 0.0
    edges = integer(health.get("gps_pps_count")) or 0
    requests = integer(health.get("ntp_requests")) or 0
    answered = integer(health.get("ntp_answered")) or 0
    # Where the moving counters below are measured from. A baseline row exists
    # once this boot has been up long enough and holds a fix; the window is the
    # board's own elapsed uptime, so it does not move with a viewer restart.
    base = poller.recorder.counter_base(integer(health.get("boots")))
    if base is None or uptime - base[0] < COUNTER_MIN_S:
        base, window_s, snap = None, None, None
    else:
        window_s = uptime - base[0]
        snap = base[1]
    settled = window_s is not None
    # One quality value: a pulse arrived but the timing probe could not place
    # it. The old uptime-minus-pps_count derivation mixed in boot residue and
    # this same rejection, so it was removed.
    rejected_now = integer(info.get("pps_latency_dropped")) or 0
    rejected_base = None if snap is None else (integer(snap.get("probe_drops")) or 0)

    def since_of(key: str) -> int | None:
        """The counter as it stood at the baseline, or None if there is none."""
        if snap is None:
            return None
        was = integer(snap.get(key))
        return None if was is None else int(was)

    state, headline, notes = verdict(poller.doc, healthy, recent)
    if poller.error is not None:
        # While the box is unreachable the per-field notes are read off old data
        # and would restate a problem that may already be gone; only the poll
        # failure is current.
        notes = [poller.error]

    by_constellation: dict[str, dict[str, int]] = {}
    for sat in sats:
        bucket = by_constellation.setdefault(sat["constellation"], {"seen": 0, "used": 0})
        bucket["seen"] += 1
        bucket["used"] += 1 if sat["used"] else 0

    pps_age_ms = num(health.get("gps_pps_age_ms"))
    target_s = num(info.get("svin_target_s"))
    elapsed_s = num(info.get("svin_dur_s"))
    limit_mm = num(info.get("svin_limit_mm"))
    acc_mm = num(info.get("svin_acc_mm"))

    # Two lists, because "meant to stay still" and "meant to move" are
    # different claims. The first group never fires in service, so any count is
    # a fault and the total is the story. The second fires in normal service,
    # where a bare total cannot say whether 123 is a Tuesday or a crisis, so
    # each carries a rate and a limit the page colours against.
    faults = {
        "window_s": recent.get("window_s"),
        "uptime_s": uptime,
        "since_s": None if window_s is None else round(window_s),
        "edges": edges,
        "requests": requests,
        "answered": answered,
        "still": [
            {"key": "crc", "name": "bad frames", "total": integer(health.get("gps_dropped_crc"))},
            {"key": None, "name": "short frames", "total": integer(health.get("gps_dropped_len"))},
            {"key": "rescans", "name": "line rescans", "total": integer(health.get("gps_rescans"))},
            {"key": "recoveries", "name": "stream recoveries",
             "total": integer(health.get("gps_stream_recoveries"))},
            {"key": "anchor_stale", "name": "stale edges",
             "total": integer(health.get("gps_anchor_stale"))},
            {"key": "spikes", "name": "edge spikes", "total": integer(info.get("edge_spikes"))},
            {"key": "clamps", "name": "rate clamps", "total": integer(info.get("servo_clamps"))},
            {"key": "io_errors", "name": "wire errors",
             "total": sum(integer(info.get(name)) or 0 for name in
                          ("io_parity", "io_framing", "io_overrun", "tbuf_errors"))},
            {"key": "fast_drops", "name": "fast-path drops",
             "total": integer(health.get("ntp_fast_drops"))},
            {"key": "tx_missing", "name": "missing stamps",
             "total": integer(health.get("hw_tx_missing"))},
        ],
        "moves": [
            # One event, not two. A pulse that never arrives costs the frame of
            # that second its only edge to pair with, and then the next second's
            # edge lands about two seconds after the one before it and fails the
            # spacing gate. The firmware counts both, under names that read like
            # extra signals, so the panel shows the physical fact instead: how
            # many pulses the board is short of. The two counters go in the
            # tooltip as the pair they are.
            _moving("rejected_pulses", "rejected pulses", rejected_now, uptime,
                    "pulse arrived but failed the timing-quality probe",
                    per_hour=True, since=rejected_base, window_s=window_s,
                    settled=settled, limit=REJECTED_PPS_LIMIT, origin="lock"),
            _moving("rate_resets", "rate fit resets", health.get("gps_rate_resets"),
                    uptime, "rate window refitted",
                    per_hour=True, since=since_of("rate_resets"),
                    window_s=window_s, settled=settled),
            _moving("steps", "servo steps", info.get("servo_steps"), uptime,
                    "clock stepped, not slewed", per_hour=True,
                    since=since_of("steps"), window_s=window_s,
                    settled=settled),
            _moving("dropped", "NTP dropped", health.get("ntp_dropped"), requests,
                    "malformed, rate limited or queue full", per_10k=True,
                    since=since_of("dropped"), window_s=window_s, settled=settled,
                    parts={
                        "malformed": integer(health.get("ntp_malformed")) or 0,
                        "rate limited": integer(health.get("ntp_limited")) or 0,
                        "queue": integer(health.get("ntp_fast_drops")) or 0,
                    }),
            _moving("tx_corrected", "stamps corrected", health.get("ntp_tx_corrected"),
                    answered, "reply took the software tx lag", per_10k=True,
                    since=since_of("tx_corrected"), window_s=window_s, settled=settled),
        ],
        "reset_reason": _reset_reason(integer(health.get("gps_rate_reset_reason"))),
    }

    # A moving counter over its limit earns a line in the verdict, because the
    # strip below is easy to walk past and a rate is not obvious from a total.
    # The still counters need no test here, since any count in them already
    # raises a note of its own.
    for item in faults["moves"]:
        rate, limit = item["rate"], item["limit"]
        if rate is not None and limit and rate > limit:
            origin = "since lock" if item.get("origin") == "lock" else "since boot"
            span = f"since settling ({origin})" if faults["since_s"] else origin
            notes.append(f"{item['name']} {rate:g} {item['rate_unit']} {span}, past the "
                         f"{limit:g} limit ({item['total']} {origin})")

    return {
        "ok": poller.error is None,
        "have_data": True,
        "box": BOX_HOST,
        "polled_at": poller.last_ok,
        "age_s": None if not poller.last_ok else round(time.time() - poller.last_ok, 1),
        "stale": poller.consecutive_failures > 0,
        "error": poller.error,
        "consecutive_failures": poller.consecutive_failures,
        "polls": poller.polls,
        "failures": poller.failures,
        "verdict": {"state": state, "headline": headline, "notes": notes},
        "device": {
            "hostname": text(health.get("hostname")),
            "ip": text(health.get("ip")),
            "version": text(health.get("version")),
            "partition": text(health.get("partition")),
            "reset_reason": text(health.get("reset_reason")),
            "boots": integer(health.get("boots")),
            "uptime_s": int(uptime),
            "heap_free": integer(health.get("heap_free")),
            "link_up": health.get("link_up"),
        },
        "time": {
            "synced": health.get("ntp_synced"),
            # What is configured, and which reference holds the clock. The two
            # differ on an auto box that has fallen back.
            "source": text(health.get("ntp_source")),
            "owner": text(health.get("time_owner")) or "gps",
            "client": text(health.get("ntp_client")),
            "fallback": bool(health.get("gps_fallback")),
            "fallback_s": integer(health.get("fallback_age_s")),
            "fix": integer(health.get("gps_fix")),
            "stratum": integer(health.get("ntp_stratum")),
            "refid": text(health.get("ntp_refid")),
            "pps_age_ms": pps_age_ms,
            "pps_count": integer(health.get("gps_pps_count")),
            "time_valid": health.get("gps_time_valid"),
            "anchored": health.get("gps_anchored"),
            "time": text(health.get("time")),
            # The receiver's byte stream and the anchor path. Neither is a
            # reading; both are supposed to stay still, so a movement is the
            # news and the lifetime total is only context.
            "stream_stalled": health.get("gps_stream_stalled"),
            "stream_age_ms": num(health.get("gps_stream_age_ms")),
            "stream_recoveries": integer(health.get("gps_stream_recoveries")),
            "task_silent_s": num(health.get("gps_task_silent_s")),
            "anchor_calls": integer(health.get("gps_anchor_calls")),
            "anchor_pushed": integer(health.get("gps_anchor_pushed")),
            "anchor_no_pulse": integer(health.get("gps_anchor_no_pulse")),
            "anchor_stale": integer(health.get("gps_anchor_stale")),
            "anchor_gap_refused": integer(health.get("gps_anchor_gap_refused")),
            "rate_resets": integer(health.get("gps_rate_resets")),
            "rate_reset_reason": integer(health.get("gps_rate_reset_reason")),
        },
        "ntp": {
            "serving": health.get("serve_ntp"),
            "leap": integer(health.get("ntp_leap")),
            "root_delay_us": num(health.get("ntp_root_delay_us")),
            "root_dispersion_us": num(health.get("ntp_root_dispersion_us")),
            "answered": integer(health.get("ntp_answered")),
            "kod": integer(health.get("ntp_kod")),
            "dropped": integer(health.get("ntp_dropped")),
            "per_minute": num(health.get("ntp_rate_per_min")),
            "clients": integer(health.get("ntp_clients")),
            "last_served_s": num(health.get("ntp_last_served_s")),
            # Locked, but held back by the dispersion gate: the reply still goes
            # out at stratum 1 and the box is still serving, which is exactly why
            # this needs saying somewhere rather than living in a counter.
            "demoted": health.get("ntp_demoted"),
            # The fast path's own ring. A drop here is a reply the box had no
            # room to send, which is a capacity fact and not a client's fault.
            "fast_drops": integer(health.get("ntp_fast_drops")),
            "fast_max_depth": integer(health.get("ntp_fast_max_depth")),
            # Interleaved replies: tried, and of those the ones whose origin
            # matched a saved receive stamp.
            "interleaved_try": integer(health.get("ntp_il_try")),
            "interleaved_hit": integer(health.get("ntp_il_hit")),
            "interleaved_saved": integer(health.get("ntp_il_saved")),
        },
        "receiver": {
            "module": text(info.get("module"), 300),
            "gnss": text(info.get("gnss")),
            "gnss_cfg": text(info.get("gnss_cfg")),
            "time_mode": text(info.get("time_mode")),
            "tp5_ok": info.get("tp5_ok"),
            "timtp": text(info.get("timtp")),
            "offset_ns": integer(info.get("offset_ns")),
            "rate_ppm": num(info.get("rate_ppm")),
            "dispersion_us": num(info.get("dispersion_us")),
            "lock_window_s": num(info.get("lock_window_s")),
            "tp_jitter_ns": num(info.get("tp_jitter_ns")),
            "root_delay_ns": num(info.get("root_delay_ns")),
            "servo_steps": integer(info.get("servo_steps")),
            # Where the counter's own second sits against the GPS edge, and the
            # bias walking it in. The offset above is the receiver's anchor; this
            # is what the slew controls.
            "phc_phase_ns": num(info.get("phc_phase_ns")),
            "phc_slew_ppb": num(info.get("phc_slew_ppb")),
            "phc_steps": integer(info.get("phc_steps")),
            "servo_clamps": integer(info.get("servo_clamps")),
            "edge_spikes": integer(info.get("edge_spikes")),
            "gdop": dop(info.get("gdop")),
            "pdop": dop(info.get("pdop")),
            "hdop": dop(info.get("hdop")),
            "vdop": dop(info.get("vdop")),
            "dop_age_s": num(info.get("dop_age_s")),
            "clk_bias_ns": num(info.get("clk_bias_ns")),
            "clk_drift_ns_s": num(info.get("clk_drift_ns_s")),
            "t_acc_ns": num(info.get("t_acc_ns")),
            "f_acc_ps_s": num(info.get("f_acc_ps_s")),
            "ttff_ms": num(info.get("ttff_ms")),
            "rf_bands": num(info.get("rf_bands")),
            "rf_jam_worst": num(info.get("rf_jam_worst")),
            "rf_agc_min": num(info.get("rf_agc_min")),
            "baud": num(info.get("baud")),
            "io_parity": num(info.get("io_parity")),
            "io_framing": num(info.get("io_framing")),
            "io_overrun": num(info.get("io_overrun")),
            "rbuf_pending": num(info.get("rbuf_pending")),
            "rbuf_peak": num(info.get("rbuf_peak")),
            "tbuf_pending": num(info.get("tbuf_pending")),
            "tbuf_peak": num(info.get("tbuf_peak")),
            "tbuf_errors": num(info.get("tbuf_errors")),
            "rf_cfg": text(info.get("rf_cfg")),
            "bridge_active": info.get("bridge_active"),
            "bridge_clients": integer(info.get("bridge_clients")),
            "recent_frames": text(info.get("recent_frames"), 200),
            "nav_status_flags": integer(info.get("nav_status_flags")),
            "nav_status_flags2": integer(info.get("nav_status_flags2")),
            "leap_pending": info.get("leap_pending"),
            "leap_in_s": num(info.get("leap_in_s")),
            "last_holdover_s": num(info.get("last_holdover_s")),
            "last_holdover_error_us": num(info.get("last_holdover_error_us")),
            "msgpp_hex": text(info.get("msgpp_hex"), 300),
            "tie_max_ns": num(info.get("tie_max_ns")),
            "tie_rms_ns": num(info.get("tie_rms_ns")),
            "io_hex": text(info.get("io_hex"), 300),
        },
        "stability": {
            # How many anchors the fit window holds. It is the servo's own
            # state, and a window that keeps dropping back is a gap or a step.
            "rate_n": integer(info.get("rate_n")),
        },
        "signal": {
            "ant": text(info.get("ant")),
            "ant_power": text(info.get("ant_power")),
            "ant_bias": text(info.get("ant_bias")),
            "ant_short": info.get("ant_short"),
            "ant_delay_ns": num(info.get("ant_delay_ns")),
            "noise_dbm": num(info.get("noise_dbm")),
            "agc": num(info.get("agc")),
            "jam": text(info.get("jam")),
            "jam_ind": num(info.get("jam_ind")),
            "cn0_mean": num(sats_doc.get("mean")),
            "cn0_max": num(sats_doc.get("max")),
            "cn0_used": integer(sats_doc.get("used")),
            "sats_age_ms": num(sats_doc.get("age_ms")),
        },
        "survey": {
            "running": info.get("time_mode") == "survey" and not info.get("svin_valid"),
            "valid": info.get("svin_valid"),
            "elapsed_s": elapsed_s,
            "target_s": target_s,
            "progress": None
            if not target_s or elapsed_s is None
            else round(clamp(elapsed_s / target_s, 0.0, 1.0), 4),
            "observations": integer(info.get("svin_obs")),
            "accuracy_mm": acc_mm,
            "limit_mm": limit_mm,
            "variance_mm2": num(info.get("svin_var_mm2")),
        },
        "sats": [{key: sat[key] for key in SAT_FIELDS} for sat in sats],
        "geometry_ready": any(sat["has_geometry"] for sat in sats),
        "residual_ready": any(sat["prres_cm"] is not None for sat in sats),
        "constellations": by_constellation,
        "recent": recent,
        "link": {
            "baud": num(info.get("baud")),
            "tx_bps": None if not recent.get("window_s") or recent.get("io_tx") is None
            else round(recent["io_tx"] / recent["window_s"], 1),
            "rx_bps": None if not recent.get("window_s") or recent.get("io_rx") is None
            else round(recent["io_rx"] / recent["window_s"], 1),
            "util_pct": None
            if not recent.get("window_s") or recent.get("io_tx") is None
            else round(100.0 * recent["io_tx"] * 10.0 / (recent["window_s"] * max(1200.0, num(info.get("baud")) or 9600.0)), 1),
            "skipped_total": integer(info.get("msg_skipped")),
            "skipped_delta": (recent or {}).get("skipped"),
            "ubx_total": integer(info.get("msg_ubx")),
            "parity": integer(info.get("io_parity")),
            "framing": integer(info.get("io_framing")),
            "overrun": integer(info.get("io_overrun")),
            "rbuf_peak": integer(info.get("rbuf_peak")),
            "tbuf_peak": integer(info.get("tbuf_peak")),
            "tbuf_errors": integer(info.get("tbuf_errors")),
        },
        "frames": {
            "good": integer(health.get("gps_frames")),
            "dropped_crc": integer(health.get("gps_dropped_crc")),
            "dropped_len": integer(health.get("gps_dropped_len")),
            "rescans": integer(health.get("gps_rescans")),
        },
        # Who stamped the frames. `hardware` false means the figures above came
        # from software timestamps; `tx_corrected` counts the replies that took
        # the software transmit lag instead of a hardware stamp, so it stays 0
        # on a clean path.
        "clients": client_summary(poller),
        "stamps": {
            "hardware": health.get("phc"),
            "mode": text(health.get("ptp_mode")),
            "rx": integer(health.get("hw_rx_stamps")),
            "tx": integer(health.get("hw_tx_stamps")),
            "tx_missing": integer(health.get("hw_tx_missing")),
            "tx_errors": integer(health.get("hw_tx_errors")),
            "tx_lag_us": num(health.get("ntp_tx_lag_us")),
            "tx_corrected": integer(health.get("ntp_tx_corrected")),
            "bound_us": num(health.get("ntp_serve_bound_us")),
        },
        "faults": faults,
    }



poller: Poller
CLIENT = httpx.AsyncClient(timeout=8.0)
LONG_CACHE: dict[tuple[int, int | None], tuple[float, dict[str, Any]]] = {}


@contextlib.asynccontextmanager
async def lifespan(_: FastAPI) -> AsyncIterator[None]:
    """Start the one poller, and stop it on the way out."""
    global poller
    if not BOX_HOST:
        raise SystemExit("BOX_HOST is empty")
    poller = Poller()
    poller.recorder.open()
    poller.restore_mirror()
    poller.task = asyncio.create_task(poller.loop())
    try:
        yield
    finally:
        poller.recorder.close()
        await CLIENT.aclose()
        if poller.task:
            poller.task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await poller.task



app = FastAPI(title="esp32p4-ntp sky view", docs_url=None, redoc_url=None, lifespan=lifespan)


PAGE = os.path.join(HERE, "static", "index.html")
CLIENTS_PAGE = os.path.join(HERE, "static", "clients.html")


def not_modified(request: Request, etag: str) -> bool:
    """True when the caller already holds this exact version."""
    return etag in [tag.strip() for tag in request.headers.get("if-none-match", "").split(",")]


def serve_page(request: Request, path: str) -> Response:
    """A static HTML page, cached by the browser but always revalidated."""
    stat = os.stat(path)
    etag = f'"{stat.st_mtime_ns:x}-{stat.st_size:x}"'
    if not_modified(request, etag):
        return Response(status_code=304, headers={"etag": etag})
    with open(path, "rb") as handle:
        body = handle.read()
    return Response(body, media_type="text/html",
                    headers={"etag": etag, "cache-control": "no-cache"})


@app.get("/")
async def index(request: Request) -> Response:
    return serve_page(request, PAGE)


@app.get("/clients")
async def clients_page(request: Request) -> Response:
    return serve_page(request, CLIENTS_PAGE)


@app.get("/api/snapshot")
async def snapshot(request: Request, since: float | None = None) -> Response:
    """The cached snapshot, whole or as the leaves that moved.

    A caller sends the `polled_at` it holds and is answered with the paths that
    moved since then. The viewer keeps SNAPSHOT_KEEP snapshots to diff against,
    so the answer is a few percent of the payload on a quiet box.

    Without a cursor, or with one the ring no longer holds, the whole payload
    comes back. That is the reset, and the caller throws its copy away.

    The etag carries the poll identity, so a whole-payload client polling at the
    poll rate always gets the body. Cache-Control is no-cache, never no-store,
    or a client could not revalidate at all.
    """
    if since is not None:
        delta = poller.snapshot_since(since)
        if delta is not None:
            etag = f'"d{delta["polled_at"]}-{delta["since"]}"'
            if not_modified(request, etag):
                return Response(status_code=304,
                                headers={"etag": etag, "cache-control": "no-cache"})
            return JSONResponse(delta, headers={"etag": etag, "cache-control": "no-cache"})
    if not_modified(request, poller.etag):
        return Response(status_code=304, headers={"etag": poller.etag, "cache-control": "no-cache"})
    return Response(poller.body, media_type="application/json",
                    headers={"etag": poller.etag, "cache-control": "no-cache"})


def build_long(span: int, boot: int | None = None) -> dict[str, Any]:
    """Bucket the log and take an ADEV over it, for one span.

    Buckets carry min and max as well as the mean, since averaging alone hides
    the spikes the page exists to show. The ADEV comes from the raw rows, since
    downsampling first floors the short octaves, and a gap row breaks the band
    instead of joining it. A boot is a different clock, so boots travel on as
    run boundaries and their two sides are not pooled. The span is clamped to
    the retention here as well as at the route, so a caller cannot ask for more
    history than the log keeps.
    """
    span = max(1, min(int(span), RETENTION_D * 86400))
    since, width = bucket_grid(span, LONG_BUCKETS)
    db = sqlite3.connect(f"file:{DB_PATH}?mode=ro", uri=True)
    # Over the whole span, not the filter: this is what the boot picker lists.
    boots = [
        {"boot": row[0], "rows": row[1], "first": row[2], "last": row[3]}
        for row in db.execute(
            "SELECT boot, COUNT(*), MIN(epoch), MAX(epoch) FROM samples"
            " WHERE kind = 0 AND epoch >= ? AND boot IS NOT NULL"
            " GROUP BY boot ORDER BY MIN(epoch)", (since,))
    ]
    # A file written before a column existed still has to answer, and this
    # connection is read-only, so it cannot add the column itself. NULL keeps the
    # row shape and leaves the chart empty rather than raising.
    columns = {row[1] for row in db.execute("PRAGMA table_info(samples)")}
    select = [name if name in columns else "NULL"
              for name in ("phc_phase_ns", "slew_lag_ns")]
    sql = ("SELECT epoch, boot, offset_ns, rate_ppm,"
           f" {select[0]}, {select[1]} FROM samples"
           " WHERE kind = 0 AND epoch >= ?")
    args: list[Any] = [since]
    if boot is not None:
        sql += " AND boot = ?"
        args.append(boot)
    # Stream the cursor: at retention scale this is most of the log, and the
    # buckets only need each row once.
    query = db.execute(sql + " ORDER BY epoch", args)
    buckets: dict[int, list[tuple[Any, ...]]] = {}
    kept: list[tuple[Any, ...]] = []
    row_count = 0
    for epoch, row_boot, offset, rate, phase, lag in query:
        row_count += 1
        if rate is not None:
            kept.append((epoch, row_boot, rate))
        # plausible_ns again, because the sentinels are already in old rows and
        # the bound has to hold where the average is taken, not only where the
        # row was written.
        buckets.setdefault((epoch - since) // width, []).append(
            (epoch, offset / 1000.0, rate,
             plausible_ns(phase),
             # Microseconds, like the offset it is subtracted from: the column
             # is nanoseconds and the chart is not.
             None if plausible_ns(lag) is None else plausible_ns(lag) / 1000.0))

    series = []
    for key in sorted(buckets):
        group = buckets[key]
        point: dict[str, Any] = {"t": since + (key + 0.5) * width}
        for name, index in (("off", 1), ("rate", 2), ("phase", 3)):
            values = [g[index] for g in group if g[index] is not None]
            if values:
                point[name] = round(sum(values) / len(values), 3)
                point[f"{name}lo"] = round(min(values), 3)
                point[f"{name}hi"] = round(max(values), 3)
        # The offset the box logs is GPS minus CLOCK_REALTIME taken just before a
        # once-per-second correction, so it carries a full second of rate error
        # and reads as a flat +31 us on a healthy box. The lag is that figure,
        # measured. Subtracting it leaves the clock's own error, which is what a
        # reader of this chart wants. Only the difference travels, because the
        # lag on its own is drawn nowhere.
        lags = [g[4] for g in group if g[4] is not None]
        if point.get("off") is not None and lags:
            point["res"] = round(point["off"] - sum(lags) / len(lags), 3)
        series.append(point)

    # One tau per octave, out to an eighth of the span: past that there are too
    # few independent windows for the answer to mean anything.
    deviation = []
    pairs = [(float(epoch), float(rate)) for epoch, _, rate in kept]
    # Parallel to pairs: a change of boot ends the run here, so no window spans
    # two clocks.
    parts = analysis.runs(pairs, [row_boot for _, row_boot, _ in kept])
    tau0 = analysis.sample_interval(pairs)
    if parts and tau0 > 0:
        m = 1
        while m * tau0 <= span / 8.0:
            numbers: list[float] = []
            for run in parts:
                numbers.extend(analysis.adev_freq(run, m))
            if numbers:
                sigma = math.sqrt(0.5 * statistics.fmean(numbers)) * 1e3
                deviation.append({"tau": round(m * tau0, 2), "sigma": round(sigma, 4),
                                  "pairs": len(numbers)})
            m *= 2

    db.close()
    return {"span": span, "boot": boot, "since": since, "series": series,
            "adev": deviation, "rows": row_count, "boots": boots, "runs": len(parts)}


async def clients_reply(request: Request, top: int, since: int | None) -> Response:
    """/api/clients and /api/hot-table: the whole table once, changes after.

    A caller that sends the sequence it last saw is answered from the change
    ring with the rows that moved, the addresses that left and the display
    order. A caller with no cursor, one ahead of the mirror, or one behind the
    ring gets the whole table with `reset` set, which is what tells it to throw
    its copy away and start again.
    """
    limit = top if top > 0 else None
    if since is not None:
        delta = await asyncio.to_thread(clients_delta, poller, since, limit)
        if delta is not None:
            # The rate and flag columns move with the clock, so the identity of
            # a delta is the mirror version plus the rates it carries. A quiet
            # board with a steady rate is a 304. A board whose rate is drifting
            # is not, and it gets the rates instead of the whole table.
            rates = json.dumps(delta["rates"], sort_keys=True).encode()
            digest = hashlib.sha1(rates).hexdigest()[:10]
            etag = f'"c{delta["epoch"]}-{delta["seq"]}-{since}-{top}-{digest}"'
            if not_modified(request, etag):
                return Response(status_code=304,
                                headers={"etag": etag, "cache-control": "no-cache"})
            return JSONResponse(delta, headers={
                "etag": etag,
                # no-cache, never no-store. The browser has to ask every time,
                # but it may keep its copy and hear that it is still the right
                # one. The identity is the mirror version rather than the body,
                # so the ages inside are the caller's to age locally.
                "cache-control": "no-cache"})
    body = await asyncio.to_thread(build_clients, poller, limit)
    body["reset"] = True
    return JSONResponse(body, headers={"cache-control": "no-store"})


@app.get("/api/clients")
async def clients_view(request: Request, top: int = 0, since: int | None = None) -> Response:
    return await clients_reply(request, top, since)


@app.get("/api/hot-table")
async def hot_table(request: Request, top: int = 0, since: int | None = None) -> Response:
    """The same table and the same cursor. Kept as the older name."""
    return await clients_reply(request, top, since)


@app.get("/api/client-history")
async def client_history(span: int = 86400) -> JSONResponse:
    """The slow half of the clients page: the viewer's own SQLite history.

    Buckets, the summary and the two top tables. None of it comes from the
    board, so it is served on its own and on its own slower timer.
    """
    payload = await asyncio.to_thread(build_client_history, span)
    return JSONResponse(payload, headers={"cache-control": "no-store"})


@app.get("/api/client-usage")
async def client_usage(span: int = 86400, top: int | None = None) -> JSONResponse:
    """History and the live table in one payload.

    `top` caps the live table. Omitted means the default, and zero asks for
    every row the board publishes. The clients page asks for the halves
    separately now, so this is the combined form for anything else.
    """
    limit = CLIENT_LIVE_TOP if top is None else top
    payload = await asyncio.to_thread(build_client_usage, span, limit)
    return JSONResponse(payload, headers={"cache-control": "no-store"})


# The window the query looks at. bad_actors.sql carries the default as a
# literal so it also runs by hand under sqlite3, which has no parameters. The
# marker is the one place the endpoint edits, and a missing marker is an error
# rather than a silently different window.
SPAN_MARKER = "86400 /* span_s */"


def counter_watch(db: sqlite3.Connection, since: float) -> dict[str, Any]:
    """Cross-check the board's lifetime counters against the viewer's own deltas.

    Two measurements of the same traffic. client_samples keeps the board's
    cumulative totals and client_usage keeps what the per-source deltas added
    in the same time. They should agree to within the sources the hot table did
    not hold. When they do not, one is wrong, and a 19-hour stretch here had the
    lifetime counter advance 1,728 while the history recorded 65,877.
    """
    rows = db.execute(
        "SELECT t, epoch, requests FROM client_samples WHERE t >= ? ORDER BY t",
        (int(since),)).fetchall()
    usage = dict(db.execute(
        "SELECT bin, SUM(queries) FROM client_usage WHERE bin >= ? GROUP BY bin",
        (int(since),)).fetchall())

    resets: list[dict[str, Any]] = []
    stalls: list[dict[str, Any]] = []
    checked = 0
    grouped: dict[int, list[tuple[Any, Any, Any]]] = {}
    for t, epoch, requests in rows:
        if requests is None:
            continue
        grouped.setdefault(int(t // COUNTER_WINDOW_S), []).append((t, epoch, requests))

    for key in sorted(grouped):
        group = grouped[key]
        # A boot inside the window: the totals count from different beginnings,
        # so the comparison would be meaningless rather than merely unkind.
        if len(group) < 2 or group[0][1] != group[-1][1]:
            continue
        start, boot, first = group[0]
        end, _, last = group[-1]
        total_delta = last - first
        # Bins are aligned epochs, not indices: stepping by one over the range of
        # a bin number would find nothing and report every window as agreeing.
        first_bin = int(start // CLIENT_USAGE_BIN_S) * CLIENT_USAGE_BIN_S
        last_bin = int(end // CLIENT_USAGE_BIN_S) * CLIENT_USAGE_BIN_S
        usage_delta = sum(usage.get(value, 0) for value in
                          range(first_bin, last_bin + 1, CLIENT_USAGE_BIN_S))
        checked += 1
        entry = {"t": int(end), "boot": boot, "minutes": round((end - start) / 60.0, 1),
                 "total_delta": total_delta, "usage_delta": usage_delta}
        if total_delta < 0:
            resets.append(entry)
        elif usage_delta >= COUNTER_MIN_USAGE and 2 * total_delta < usage_delta:
            stalls.append(entry)

    return {"available": True, "windows": checked, "resets": resets, "stalls": stalls,
            "clean": not resets and not stalls,
            "note": ("the board's totals and the recorded deltas agree"
                     if not resets and not stalls else
                     f"{len(resets)} reset(s), {len(stalls)} window(s) where the "
                     "recorded traffic outran the board's counter")}


@app.get("/api/counters")
async def counters(span: int = 86400) -> JSONResponse:
    def run() -> dict[str, Any]:
        window_s = max(3600, min(int(span), CLIENT_RETENTION_D * 86400))
        db = sqlite3.connect(f"file:{DB_PATH}?mode=ro", uri=True)
        try:
            payload = counter_watch(db, time.time() - window_s)
        finally:
            db.close()
        return {"span_s": window_s, **payload}

    return JSONResponse(await asyncio.to_thread(run),
                        headers={"cache-control": "no-store"})


@app.get("/api/bad-actors")
async def bad_actors(span: int = 86400, limit: int = 200) -> JSONResponse:
    """The bad-actor query, run against the viewer's own client history.

    The SQL lives in bad_actors.sql next to this file, so the same query can be
    run by hand with sqlite3 on the box and the page cannot drift from it.
    Nothing here contacts the board: the answer is what the history recorded.
    """
    def run() -> dict[str, Any]:
        try:
            with open(os.path.join(HERE, "bad_actors.sql"), encoding="utf-8") as handle:
                sql = handle.read()
        except OSError as exc:
            return {"available": False, "error": str(exc)}
        # The local is not named span, because assigning the closure's own
        # parameter inside run() would make it local to run() and unbound on
        # first read.
        window_s = max(3600, min(int(span), max(3600, CLIENT_RETENTION_D * 86400)))
        if SPAN_MARKER not in sql:
            return {"available": False, "error": "bad_actors.sql has no span marker"}
        sql = sql.replace(SPAN_MARKER, f"{window_s} /* span_s */", 1)
        db = sqlite3.connect(f"file:{DB_PATH}?mode=ro", uri=True)
        try:
            cursor = db.execute(sql)
            names = [description[0] for description in cursor.description]
            rows = [dict(zip(names, row)) for row in cursor.fetchall()]
        except sqlite3.Error as exc:
            return {"available": False, "error": str(exc)}
        finally:
            db.close()
        if limit > 0:
            rows = rows[:limit]
        clients = [{k: v for k, v in row.items() if k not in BAD_ACTOR_DROP} for row in rows]
        return {"available": True, "span_s": window_s, "count": len(clients), "clients": clients}

    return JSONResponse(await asyncio.to_thread(run), headers={"cache-control": "no-store"})


@app.get("/api/long")
async def long_window(span: int = 3600, boot: int | None = None,
                      since: float | None = None) -> JSONResponse:
    """The long window, or the part of it a cursor has not seen.

    `since` is the newest point the caller holds. The point at that second is
    sent again, because its mean may have moved. The cache still holds the whole
    window, so a cursor is a filter on the way out and not a second query.
    """
    # The floor is the shortest span the page offers, and LONG_SPANS holds it.
    span = max(min(LONG_SPANS), min(span, RETENTION_D * 86400))
    # A boot is part of the key: the same span over one clock and over several
    # are different answers, and the second one is the one that used to be wrong.
    key = (span, boot)
    cached = LONG_CACHE.get(key)
    now = time.time()
    if cached is None or now - cached[0] >= LONG_CACHE_S:
        payload = await asyncio.to_thread(build_long, span, boot)
        LONG_CACHE[key] = (now, payload)
    else:
        payload = cached[1]
    if since is not None:
        payload = dict(payload,
                       series=[p for p in payload["series"] if p["t"] >= since])
    return JSONResponse(payload, headers={"cache-control": "no-store"})


def build_history(span: int) -> dict[str, Any]:
    """Sparkline series over the span, averaged into at most SPARK_BUCKETS.

    Means rather than the min-max bands the big charts use: these strips are a
    few pixels tall and the value is the shape, not the extremes.

    Two sources, because they are two kinds of thing: the receiver statistics
    are our own observation at poll time, the offset and rate are the box's
    epochs. Both land in the same buckets so the strips line up.

    `since` is the floor of the window. A caller holding a copy compares the
    newest point it has against it, and the route answers with the points from
    there, so a poll carries the new seconds rather than the whole strip.
    """
    since, width = bucket_grid(span, SPARK_BUCKETS)
    db = sqlite3.connect(f"file:{DB_PATH}?mode=ro", uri=True)
    observed = db.execute(
        "SELECT CAST(t AS INTEGER), noise_dbm, agc, cn0_mean FROM rx WHERE t >= ?", (since,)
    ).fetchall()
    measured = db.execute(
        "SELECT epoch, offset_ns, rate_ppm FROM samples WHERE kind = 0 AND epoch >= ?", (since,)
    ).fetchall()
    db.close()
    if not observed and not measured:
        return {"since": since, "samples": []}

    buckets: dict[int, dict[str, list[float]]] = {}
    for t, noise, agc, cn0 in observed:
        b = buckets.setdefault((t - since) // width, {})
        for name, value, scale in (("noise_dbm", noise, 1.0), ("agc", agc, 1.0),
                                   ("cn0_mean", cn0, 1.0)):
            if value is not None:
                b.setdefault(name, []).append(value)
    for epoch, offset, rate in measured:
        b = buckets.setdefault((epoch - since) // width, {})
        if offset is not None:
            b.setdefault("offset_ns", []).append(offset)
        if rate is not None:
            b.setdefault("rate_ppm", []).append(rate)

    out = []
    for key in sorted(buckets):
        point: dict[str, Any] = {"t": since + (key + 0.5) * width}
        for name, values in buckets[key].items():
            point[name] = round(sum(values) / len(values), 1)
        out.append(point)
    return {"since": since, "samples": out}


@app.get("/api/history")
async def history(span: int = 300, since: float | None = None) -> JSONResponse:
    """The sparkline window, or the part of it a cursor has not seen.

    `since` is the newest point the caller holds. The point at that exact
    second is sent again, because it was the last one and its mean may have
    moved. Anything older stays with the caller.
    """
    span = max(120, min(span, RETENTION_D * 86400))
    payload = await asyncio.to_thread(build_history, span)
    if since is not None:
        payload = dict(payload, samples=[p for p in payload["samples"] if p["t"] >= since])
    return JSONResponse({"box": BOX_HOST, "span": span, **payload},
                        headers={"cache-control": "no-store"})


@app.get("/healthz")
async def healthz() -> JSONResponse:
    """This viewer's own health, distinct from the box's."""
    fresh = bool(poller.last_ok) and (time.time() - poller.last_ok) < max(10.0, POLL_S * 4)
    body = {
        "ok": poller.error is None and fresh,
        "box": BOX_HOST,
        "last_ok_age_s": None if not poller.last_ok else round(time.time() - poller.last_ok, 1),
        "error": poller.error,
        "polls": poller.polls,
        "failures": poller.failures,
    }
    return JSONResponse(body, status_code=200 if body["ok"] else 503)


@app.get("/api/sats.csv")
async def sats_csv() -> JSONResponse:
    rows = sat_table(poller) if poller.doc else []
    lines = ["gnss,sv,cno,elev,azim,used,healthy,ephemeris"]
    for sat in rows:
        lines.append(
            ",".join(
                str(sat[key]) for key in ("constellation", "sv", "cno", "elev", "azim", "used", "healthy", "ephemeris")
            )
        )
    return JSONResponse({"csv": "\n".join(lines) + "\n"}, headers={"cache-control": "no-store"})
