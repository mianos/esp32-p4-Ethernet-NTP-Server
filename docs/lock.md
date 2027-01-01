# The lock and holdover

The lock decides whether the board serves stratum 1 or demotes to stratum 16.
The hard gates ask whether there is anything to serve at all. The soft gates
ask whether this edge's reading can be believed. The rest of this note is
why each gate is shaped the way it is.

## The hard gates


- an anchor
- a NAV-PVT date and time
- a fix of 2 or above. A fix of 5, time only, passes, because that is the steady
state once the position is held.
- an anchor inside the window
- a rate fitted since boot
- the served counter inside the 100 µs band

The hard gates decide at once, without waiting for a vote.

## The soft gates

Its soft gates ask whether this edge's reading can be believed:

- refused
- critically jammed
- the system clock's lag past what its rate error explains
- a residual outside the 20 µs band

The soft gates are voted across three edges.

## The held facts

The hard gates read NAV-PVT facts held for two seconds rather than as each epoch
arrives. One epoch of bad facts cost the lock for 1.08 s. Two seconds at the
crystal's worst allowed rate is 2 µs, less than the dispersion already being
served. When the lock goes, the log names the gate that failed rather than the
fix type.

## The rate latch

The rate gate is a latch set where the first fit commits, not the live sample
count. A gap or a reference step restarts the fit window, and the counter keeps
the trim the servo last gave it. Reading the live count would cost the lock for
a minute after every three-second gap. The latch costs the lock only once, at
boot.

## The counter gate

The counter gate is hard for a different reason. A voted gate only demotes. A
box that has never been in lock would claim after two bad votes. The boot has
exactly those two edges between the fit and the step. The counter gate is also
a measurement of the clock the replies carry, rather than a judgement about one
edge.

The counter gate reads `m_phcPhaseNs`, and only while that reading is current:
a counter read inside the lock window, with PTP steering the counter. Before PTP steers, served
time is `esp_timer` and the phase says nothing about a reply.

## The offset gate

The offset gate reads the system clock, not the counter. That clock has no rate
control: `adjtime()` moves `CLOCK_REALTIME` and leaves its rate alone. Between
corrections it falls behind by the rate error that built up in the interval.

On this board the lag is 30 µs, measured as +30.19 µs against a fitted
−30.176 ppm. The gate allows exactly that much, the `slew_lag_ns` field in
`/gps/info` counted from the last correction, and it votes on any extra lag.

The extra lag is a clock that is no longer being corrected. Still handed a slew
every second, it keeps falling behind by the same 30 µs. A band of 500 µs above
the expected lag catches that in under twenty seconds.

The band did not catch it once. A boot lost the lock for 1.04 s to a 100 µs
band that allowed for none of the sawtooth. The log named the offset gate. The counter's own gate
is hard and would have been named first. The counter was inside its 100 µs band
throughout.

## Testing holdover

The first anchor after a gap logs the gap and the error. `/healthz` keeps
`gps_last_holdover_s` and `gps_last_holdover_error_us`.

`POST /gps/pps {"suppress_s":150}` tests it, capped at an hour, through the same
code path a loose wire takes:

```console
$ curl -s http://<box>/healthz | tr ',' '\n' | grep holdover
"gps_last_holdover_s":150.9955
"gps_last_holdover_error_us":-2.032
```

While a test is armed, `gps_pps_suppressed_s` is present.
