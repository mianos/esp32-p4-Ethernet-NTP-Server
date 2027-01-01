# Accuracy

What the board measures, and what it only bounds. The first group is the
stamp path: how the edge is read and how the fixed part of it is learned.
The rest is what the board serves, and what root dispersion claims.

## The edge stamp


- The edge is stamped in the interrupt handler, with the variable part of the
interrupt latency measured and removed (below). The stamp is the dedicated
GPTimer's count, 25 ns, not `esp_timer`'s microseconds.

Reading the same counter a step finer took the fit residual from about 293 ns
rms to 48-72 ns rms. The worst case went from 568 ns to 139-176 ns. Both over
four windows (2026-11-23). The first pair is the size uniform truncation to a
microsecond predicts.
- The PPS interrupt runs on core 1, and the NTP responder shares core 1 with
  it. Every other task and driver interrupt is on core 0. A masked stretch in
  the network stack therefore cannot hold the edge off. IDF's tick, idle task
  and flash-write parking still run on core 1. `tasks` and `intr` on the
  console show who is where.
- A GPTimer capture, latched by the edge through the ETM, is the edge stamp.
The PHC read is corrected against the capture-to-PHC wait. An edge whose PHC
read itself stalls is dropped (`pps_latency_dropped`). The PHC read has its own
`pps_phc_read_hist` and min/max fields in `/gps/info`.

## The floors

- The floors measure the fixed part of the path. The firmware saves them to
NVS (namespace `pps`), and the next boot starts from them instead of relearning.
The counters are `pps_floor_seeded`, `pps_floor_writes`, and three groups:

  - `pps_floor_stored_*`: what NVS holds, as far as this boot knows
  - `pps_floor_seed_*`: what it was seeded with
  - `pps_floor_seen_*`: what this boot reaches on its own
- A floor is saved only when three things hold. A few edges must have come
  within
200 ns of it. It must beat what NVS holds by 50 ns. Ten minutes must have passed
since the last write. One lucky capture therefore cannot become the floor every
later boot is seeded with. A boot whose best stays 2 µs above the seed warns
that it may be stale, rather than adjusting silently.
- The 1588 counter is reached over MDIO. `pps_phc_floor_ns` is about 4.6 µs and
the read about 0.9 µs. The whole handler floors at `pps_latency_min_ns`, about
7.4 µs. Late edges, 4–7 µs over the floor, came within 0.2–1.2 µs of the fit
with this, against 3–10 µs without it.

## Served time

- Between edges the anchor is extended on the rate-steered 1588 counter.
- The arrival stamp is hardware. The EMAC's 1588 counter stamps the frame as the
DMA receives it. Neither the scheduler nor the stack is in it.

Served time runs on the same counter, offset by the anchor (`utc − anchorPhc`).
A hardware stamp therefore does need that one conversion.
`NtpServer::serveLoop()` makes it per packet, from the anchor, rather than by
reading two clocks.
- The transmit stamp in the packet is still software. It has to be written
before the frame leaves, and this unit cannot insert a timestamp into a frame it
is sending (one-step). The measured transmit stamp is kept and used, and that is
what an interleaved client gets back.

## Leap seconds

- Leap seconds come from the receiver, not from a constant. `NAV-TIMELS` holds
the GPS-UTC offset, and an announced leap sets LI in the last minute before it.
The indicator is gated on the change type and the countdown, because the module
reports a non-zero countdown even with nothing announced. Unlocked, LI is 3.

## Root dispersion

- Root delay is 0, because the reference is local. Root dispersion is about 22
  µs
at the edge. It adds up from:

  - 15 µs for the serving path: what our own stamping is worth before a client
has measured the route. A client that sees a worse path raises this by half its
range.
  - 5 µs for the pulse's offset while TIM-TP is silent in fixed mode.
  - 2 µs of interrupt-latency allowance.
  - Half the receiver's quantisation error.
  - 1 µs of wander for a one-second-old edge.
  - The fit jitter.

Root dispersion grows 1 µs per second of holdover. The 400 µs demotion lands
about six minutes in. `/healthz` reports it before the 16.16 rounding.

That dispersion figure is a bound on the error, not a measured accuracy. The
metrology plan in `docs/metrology-plan.md` lists what would have to be measured
before that figure could be called a proper uncertainty budget.
