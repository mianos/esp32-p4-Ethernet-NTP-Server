# The servo

Every anchor is one sample of the mono counter against the GPS. A least-squares
fit over the last five minutes gives the crystal's rate error in ppb: about −30
ppm on this board, wandering with temperature. Negative means the counter runs
slow. The fit is the size of the correction that follows, not an error left
behind, so `ntpbox_clock_rate_ppb` is the measurement the servo cancels.

The fit leaves a residual, and that shows up as the phase holding still
(tens of ns, not tens of ppm). A rate left uncorrected would walk the phase 30
µs a second. The mono counter is a dedicated GPTimer at 40 MHz (25 ns),
aligned to `esp_timer` at boot. It has no snapshot register shared with either
the system timer or the RTOS tick.
It runs on the same epoch and the same crystal, and it is a step finer.

The rate is pushed into the 1588 counter (`esp_eth_mac_adj_ptp_time()`). The
counter that served time and PTP stamps come from runs at GPS rate. A holdover
error is then the fit's residual rather than rate times gap: 2 µs across 151 s,
not 4.5 ms.

The counter's phase against the PPS edge is walked out with a rate bias, not a
step. The bias is up to 20 ppm on top of the fitted rate (`phc_slew_ppb`,
`phc_phase_ns`). The second boundary moves onto the edge smoothly.

Stepping the counter was worse. A step of up to 10 µs every hour or two showed up as a
discontinuity in served time and in every PTP stamp. It also left the
~20 µs read-to-set gap behind as a landing error to be learned.

Only a phase beyond 1 ms is stepped now (`phc_steps`), because slewing that far
takes minutes. `CLOCK_REALTIME`, used for logs and HTTP, is slewed with
`adjtime()`.

The phase is measured, not modelled. Reading it takes one MDIO transaction into
the counter. The counter's late trim moves in 25 ns steps, and its reading
scatters by tens of ns edge to edge. That scatter is more than the tie the loop
is holding.

So the bias comes from a one-quarter-weight low-pass (`phc_phase_filt_ns`), and
the loop's own slew is subtracted from the signal before the reading is
averaged. The filter damps the read's scatter without trailing the walk-out it
is itself causing. The filter lets the deadband be 50 ns rather than 200.

Against a plant built to the same wander and scatter this box shows, the
filtered loop halves the phase's rms and its worst case. It also halves the
rate the loop moves to achieve that.

Whichever way the bias is decided, it reaches the counter's rate register on the
edge it is decided. The fitted rate is pushed only when it moves by 500 ppb, or
every 30 s. An MDIO write an edge is not worth a ppb, and a MAC restart loses
the register.

A change in the slew is pushed at once, including the change back to zero. That
last case turned out to be the cause of a sawtooth in `phc_phase_ns`. A register
still holding a 10 ppb trim the loop believed it had removed walks the phase out
at 10 ns/s until the next crossing.

Seven of the nine stretches spent inside the deadband were walking that way, at
2.5 to 25 ns/s against a trim of 10 to 12 ppb. The rest had the register
refreshed by the heartbeat partway through.

What a client sees: chrony on another host on the LAN, interleaved (`xleave`),
polling this box at 64 s. It reports `Offset -5ns` over 453 s of samples.

The ~2 µs of scatter beneath that figure is the client's, not the server's.
0.044 ppm of its own skew across one poll interval comes to 2.8 µs, and that
is the per-exchange standard deviation it shows.

One number describes the tie, and it appears under three names. `tie_rms_ns`,
`tp_jitter_ns` and each sample's `jitterNs` are one quantity: the RMS residual
of the five-minute rate fit. It is published once as a float, and twice clamped
to 20 µs for the narrower fields. `tie_max_ns` is the worst residual of that
same fit. Reading them as three independent measurements, or comparing a live
value against an older sample, is how they come to look as if they disagree.

`tie_rms_ns` is a window figure, not a per-edge one, and it moves with
temperature. Across five minutes, a few ppb of the crystal's own wander is a
few hundred ns of sag. That wander counts as much as the stamping does. Over an hour on this board it read 25
ns with the receiver quiet and 890 ns while the receiver was re-settling after a
reboot. The copies in the ring are snapshots of the fit as it stood when each
sample was pushed. They trace that figure's history, not the spread of
individual edges.
