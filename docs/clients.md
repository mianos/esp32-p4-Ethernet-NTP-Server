# The client table and its event queue

Malformed requests are kept as a breakdown rather than one opaque counter.
The reasons are too short (< 48 bytes), NTPv1 in a non-client mode (legacy mode 0), or a version outside 1-4.
A wrong mode in versions 2-4 is the other reason.
A version-1 client-mode request is answered instead of being malformed.

Each entry also keeps a bitmask of the (version, mode) pairs seen in rejected packets.
It keeps the last rejected packet's length, first byte and first four bytes too.
The total and per-reason counts are in the `/clients` and `/clients/events` `totals` object.
Each row carries `malformed_short`, `malformed_v1`, `malformed_version`, `malformed_mode`, `malformed_shapes` and `malformed_last`.

## Eviction and distinct counts

When the table is full, the least recently seen probe is evicted. A small HyperLogLog
over five one-minute bins estimates distinct sources when eviction makes the
table an incomplete count. The estimate is exposed as `distinct` and is
approximate.

## Reading the table

There is no published snapshot copy. `GET /clients` reads the live table under
its table lock and streams the JSON. The table copy blocks updates only for one
copy of the entry array. `GET /clients?top=64` returns the requested rows plus
`epoch`, `seq`, totals, tracked and active counts, evictions and the approximate
distinct count. `top=0` returns the whole table through an 832 KB PSRAM copy
buffer. The full read is the bootstrap and resync path, not the normal poll.

## The event queue

Every observation also appends one event to a 1,000-entry sequenced change queue.
An event carries its `seq`, the complete row after the update and the address
of any entry it evicted. `GET /clients/events?since=N` treats `N` as the last
sequence the consumer processed. The device clears events at or below `N` and
returns the next page with sequences, plus `first_seq`, `last_seq`, `next_seq`,
`coalesced`, `remaining`, `dropped` and `gap`. A normal viewer poll sends its
cursor and applies the returned rows, so it does not fetch the whole table.

Repeated updates for one source are coalesced into a single queued event.
The event keeps the first observation's sequence in `first_seq`, the latest in
`seq` and the number folded in `updates`. Its row is the complete latest state,
so the consumer can apply it directly. An eviction removes the victim's older
queued event and is carried by the new source's event. The queue therefore
holds at most one pending event per source. When more sources change than the
queue holds, the oldest events are overwritten and `dropped` says how many.

## Cursors and resync

`epoch` changes when the responder starts. `seq` climbs within an epoch on every
observation. Coalescing and evictions leave normal gaps in the returned
sequences, so a gap in numbers is not an error. `gap` is set only when the
cursor is past the latest event or an unacknowledged event was overwritten.
If `gap` is true, if the epoch changed, or if there is no mirror yet, the
consumer resyncs with `GET /clients?top=0`. A reader that cannot take the hot
table for a census should use `distinct` and the totals, not `tracked`.
