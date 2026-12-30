# Host tests

`test/` has the tests that need no board. They put `main/` on the include path
and call the firmware's own functions. A rule is tested where the firmware keeps
it.

```sh
./test/run.sh
```

`leap_test.cpp` covers the leap path:

- the UBX-NAV-TIMELS payload and its two independent valid bits
- RFC 5905's last-minute window
- what a reply says when the source is unlocked, or when the answer is a
kiss-o'-death
- the octet that holds the indicator
- the TAI-UTC offset PTP announces

2026 has no leap pending. The steady state is the case that runs for years, and
the rest would otherwise never run.

`phcslew_test.cpp` runs the loop that walks the 1588 counter's phase onto the
PPS edge.

It checks that a 10 µs phase, and the ~29 µs the counter starts with, settles
inside the deadband without overshooting. It checks that a drifting crystal
parks the phase where the bias equals the drift, rather than oscillating. It
checks that the rate excursion stays inside the 20 ppm cap a PTP slave can
follow.

It also covers the low-pass the bias reads through. A steady scatter comes out
damped sevenfold, and a bias fed back into it is not trailed. Against a plant
built from this board's wander and scatter, the filtered loop holds half the
phase the raw one did.

`edge_policy_test.cpp` states what each edge gate does. A gap of 900 ms to 1.1 s
is the next second and one of 850 ms is not. A module second that did not
advance with the gap is refused however regular the pulse looked. An edge ending
a three-second outage is accepted again. An edge 20 µs from the fit is refused,
and 2 ms past it is counted and not trusted.

`lock_gate_test.cpp` states which gate fails first and whether that failure is
decided at once or voted. A time-only fix passes. A refused edge outranks a jam
and a jam outranks an offset. The phase and residual bands are inclusive at
their limits, 100 µs and 20 µs. An anchor inside the 3 s window is judged on
phase and one outside it is not. The two seconds of held facts and the
three-edge vote are the numbers quoted below.

`floor_persist_test.cpp` states when a measured PPS floor may replace the one in
NVS. The gates are thirty edges, three of them within 200 ns, a 50 ns
improvement, and ten minutes since the last write. The numbers are this board's,
from the reboot that measured a floor 400 ns worse and overwrote a better one
inside the same second.

`time_mode_test.cpp` states what `CFG-TMODE2` sends. A survey-in sends its eight
hours at offset 20 and no position. A fixed mode sends ECEF centimetres at
4. The mm² variance goes out as its square root in mm. That conversion once put
a 2.6 m position into the receiver as 6.7 km. The record in NVS is used when the
mean is gone. `fix` with neither sends mode 0 rather than a hold of (0,0,0).
