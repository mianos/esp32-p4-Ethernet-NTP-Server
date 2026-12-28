# UBX framing

The receiver's line and the u-center bridge both carry this, and both feed one
decoder (`main/gps/ubx.cpp`). This note is what that code assumes, and why.

## A frame

```
B5 62  cls  id  lenLo lenHi  payload…  ckA ckB
```

`len` is little-endian. The checksum is the 8-bit Fletcher algorithm over `cls` to the last payload
byte. It starts at the class byte, so `ckA` and `ckB` are seeded with `cls` and
then accumulated.

## The gate

**A frame that fails its checksum is dropped, never repaired.** A lost or
invented byte slides every field by one. Without the gate, the firmware anchors
the clock to a second that never happened, and looks healthy doing it. A failed frame is counted (`gps_dropped_crc` at `/healthz`). The first few are
logged with their class and id, so "the line is corrupt" can be told from "the
receiver is quiet". The two are otherwise indistinguishable.

Length works the same way. A message outside the range in the definition table
is dropped before any handler can read past its end (`gps_dropped_len`). The
first few are logged.

## State

```
Idle --B5--> Sync2 --62--> Class --id--> Id --lo--> LenLo --hi--> LenHi
LenHi --len==0--> CkA
LenHi --len>0--> Payload --n bytes--> CkA
CkA --match--> CkB --match--> frame, to Idle
CkA/CkB --mismatch--> drop, to Idle
Sync2 --neither B5 nor 62--> Idle
Sync2 --B5--> Sync2
```

`Sync2` holding on a repeated `B5` matters: `B5 B5 62` is a frame with a byte of
noise in front of it. NMEA is off at this receiver. A boot burst or a u-center session can still put
anything on the line, so the state has to sit through garbage without inventing
frames.

Everything needed between calls is a member. A frame split at any offset is
therefore assembled identically to one that arrives whole. That holds between
the sync bytes, across the length, and halfway through the payload. The old `B5 62 xx yy` scan lacked that property. It looked at one `recv()` at a
time, so a frame straddling a read was invisible. It also re-read the same bytes
once per frame.

## Definitions

`ubx.h` carries a table of `{class, id, minLen, maxLen, name}`. The decoder
drops a listed message whose length is outside its range, so those handlers read
fields without their own length checks.

Messages outside the table are delivered ungated. Several decoded ones are not
in it (NAV-DOP, NAV-CLOCK, NAV-STATUS, the MON-IO/RXBUF/TXBUF/MSGPP/RF group) and
check their own length. MON-RF's handler does not.

## Buffer

`kMaxPayload` is 512. A frame claiming more, or a known message claiming a length outside its
definition, is dropped the moment the length is read (`gps_dropped_len`). The
two length bytes then go back through the sync hunt.
Walking it instead let a truncated frame read the next sync pair `B5 62` as a
length of 25269. That swallowed 25 KB of good stream.

## The bridge

The bridge decodes both directions separately, because the client's session and
the receiver's message set are two streams that merely cross one socket. What it
looks for:

- a client `CFG-PRT` for port 1, and the bridge arms a rate change, waits for the ACK, drains the
  transmitter, then switches. A NAK cancels. See the comment in `bridgeTask` for
  why an ACK that never arrives still switches.
- a client `MON-COMMS` poll, which the receiver ignores. The bridge
answers it after 400 ms of silence, because u-center opens the port by polling
it.
- a receiver `MON-COMMS` reply, which means the module answered after all. Stand down.

## Silence

Five seconds without a frame sets the baud scan going again
(`gps_rescans` at `/healthz`). The decoder is reset and the rate that was
working keeps its full fifteen seconds before the scan moves off it. The rescan
is suppressed while a u-center client is attached.

## Tests

`tools/ubx_test.py` covers the cases that broke the search:

- every split offset
- a sync pair inside a payload
- a corrupt byte in the header or the payload
- a truncated frame, and an over-long one
- a frame cut short ahead of the next one's sync
- the length gates `tools/ubx.py` is the
host twin the tests run against and the tools now use. A table-parity test keeps it and `main/gps/ubx.h` in step.

## Attribution

Field offsets and lengths are transcribed from the u-blox 8 / M8 receiver
description, with the TIM 1.10 dialect for `NAV-TIMELS` and `TIM-SVIN`. The layout
of the definition table follows [pyubx2](https://github.com/semuconsulting/pyubx2)
(BSD-3-Clause, © semuadmin). The framing follows [gpsd](https://gitlab.com/gpsd/gpsd)'s
`driver_ubx.c` (BSD-2-Clause). Neither is vendored. The tables here are hand-written, but both were read.
