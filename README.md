# esp32p4-ntp

A stratum-1 NTP and PTP server on an ESP32-P4. A u-blox LEA-M8T on UART1
supplies the date and time, and its PPS output marks the start of each second.
Between pulses the time comes from the EMAC's IEEE 1588 counter, which a
frequency servo holds on rate. That counter also timestamps packets in hardware.
The board serves NTPv3/v4 on UDP/123 over IPv4 and IPv6, and PTP over Ethernet.

The HTTP surface matches the other
[mianesp](https://github.com/mianos/mianesp) devices: `/healthz`, `/config` and
OTA. It adds `/metrics` for Prometheus and `/logs` for the last few hundred
lines of the box's own log. On the flashing cable there is also a serial
console, which is how a box with no working network still gets configured.

Target board: **Waveshare ESP32-P4-ETH** (ESP32-P4NRW32, 32 MB flash, 32 MB
PSRAM, IP101GRI 10/100 PHY, RJ45). The P4 has an Ethernet MAC and no PHY. The
board's IP101 is driven over RMII.

The module stacks 32 MB of PSRAM in the package. The firmware enables it in
`SPIRAM_USE_CAPS_ALLOC` mode, so `malloc()` still returns internal SRAM and
only an explicit PSRAM allocation uses the external pool. The client hot table
and its change queue are allocated from that pool at boot. They take about
730 KB and are touched only from task context. The counters, the fast ring and
every DMA buffer stay in internal SRAM.

## What you need

- that board, its RJ45 on a LAN with a DHCP server, and a clear sky view
- a u-blox LEA-M8T timing module on a carrier that brings out UART, PPS and the
antenna connector. The firmware was written against a WD22UGRC.
- **a supply on the carrier's `V_ANT` pin (pin 1).** The board switches antenna
power through a transistor pair. It does not generate it. Pin 2 is the module's
own Vcc, which is separate. With nothing on pin 1 the preamp is a 10–20 dB
attenuator, worse than a passive antenna.
- an active GNSS antenna. A passive one works and sees less.
- a USB-C cable, for the first flash and for the console

No RTC, no display, no button. `timeSource=dhcp` or `static` runs without a
receiver at all, as a stratum-3 server.

## Wiring

Ethernet is the board's own RJ45 through its own PHY. There is nothing to wire.
Plug it in. The RMII pins are fixed in the `kEthPins` table at the top of
`main/net/eth_link.cpp`:

| Signal      | GPIO | Notes                     |
|-------------|------|---------------------------|
| MDC         | 31   | SMI clock                 |
| MDIO        | 52   | SMI data                  |
| PHY nRST    | 51   | active low                |
| RMII REF_CLK| 50   | 50 MHz input from the PHY |
| RMII TX_EN  | 49   |                           |
| RMII TXD0   | 34   |                           |
| RMII TXD1   | 35   |                           |
| RMII RXD0   | 29   |                           |
| RMII RXD1   | 30   |                           |
| RMII CRS_DV | 28   |                           |

PHY address 1, the IP101 default. If you swap boards, that table is the only
thing to change.

The receiver goes on UART1 and one interrupt pin. These are `kTxPin`, `kRxPin`
and `kPpsPin` at the top of `main/gps/gps_internal.h`:

| Module pin | GPIO | Direction | Signal |
|---|---|---|---|
| TX  | 16 | into the P4  | `NAV-PVT` and `NAV-TIMELS` once a second: UTC date and time, fix, satellites, leap offset |
| RX  | 15 | out of the P4 | configuration frames at boot |
| PPS | 14 | into the P4, rising edge | the start of each second |

The UART says which second it is. The PPS says when that second started. Neither
alone is a clock. A NAV-PVT frame arrives tens of milliseconds after the second
starts, and the pulse has no date in it. They are paired.

A frame within 900 ms of an unpaired edge becomes an anchor. Every timestamp
served is that anchor plus the time elapsed on the 1588 counter. The system
clock is not used. An `adjtime()` in flight never reaches a reply.

The module's timepulse is asserted at every boot: 1 Hz, `alignToTow`, rising
edge, UTC grid, 100 ms wide. A change made in `u-center` is undone at the next
boot. `/healthz` reports a refusal as `gps_tp5_rejected`.

## Build and flash

ESP-IDF v6 with the `esp32p4` target. `build.sh` uses `$IDF_PATH` if it is set,
otherwise `~/.espressif/v6.0.1/esp-idf`:

```sh
./build.sh            # build
./build.sh flash      # build + flash over USB
./build.sh monitor    # build + flash + serial log (Ctrl-] to quit)
./build.sh erase      # erase the whole flash
```

`PORT=` picks the serial node if the guess is wrong. On macOS use the
`/dev/cu.*` node. `/dev/tty.*` intermittently reports `EBUSY`.

The first build fetches the mianesp components over git. It needs an SSH key
with read access to `mianos/mianesp`. They land in `managed_components/`, which
is git-ignored and cached after the first build. `espressif/cjson` comes from
the component registry and needs network once.

`sdkconfig.defaults` sets the required options: lwIP SNTP and DHCP option 42,
IPv6 and SLAAC, the local partition table, core dumps to flash. It only seeds a
fresh `sdkconfig`. After pulling a change like that, `rm sdkconfig` or run
`idf.py menuconfig` before building.

`partitions.csv` is IDF's `partitions_two_ota_large.csv` (`nvs`, `otadata`,
`phy_init`, two 1700 K app slots) with a 128 K `coredump` partition appended.
The generator sets the offsets. Every partition a flashed box already has stays
where it is. Settings therefore survive an OTA onto this table. That includes
the `auth` namespace, since it lives inside `nvs`.

USB is needed for the first flash and for recovery. After that, updates go over
the network. See [Updating over the network](#updating-over-the-network).

### Host tests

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
   a
2.6 m position into the receiver as 6.7 km. The record in NVS is used when the
mean is gone. `fix` with neither sends mode 0 rather than a hold of (0,0,0).

## First boot

The console is UART0, which on this board is the USB-C port's CH343 bridge. The
cable that flashes it is the shell on it. `idf.py monitor` opens both.

A healthy boot looks like this. Addresses and MAC are placeholders. The box
prints its own.

```
I (385) eth_link: esp32p4-ntp: RMII + IP101, DHCP client, HTTP /healthz, NTP from GPS/PPS or upstream
I (395) settings: hostname=esp32p4-ntp tz=AEST-10AEDT,M10.1.0,M4.1.0/3 timeSource=gps ntpServer=(unset) serveNtp=on
I (395) gps_time: UART1 38400 8N1 (esp TX 15 -> module RX, esp RX 16 <- module TX), PPS on GPIO14
I (585) gps_time: UBX frames arriving at 38400 baud
I (585) gps_time: module accepted the 1 Hz message set
I (705) gps_time: 3D fix, 18 satellites, UTC 2026-11-13T12:17:19+1100 (nano 495480)
I (705) gps_time: clock set from the GPS (2026-11-13T12:17:19+1100)
I (955) eth_link: MDIO addr 1: PHY ID 0x02430c54 (IP101 = 0x0243xxxx)
I (2965) eth_link: link up   (MAC 02:00:5e:00:53:01)
I (4395) eth_link: IPv6 link-local: fe80::200:5eff:fe00:5301
I (7395) eth_link: IPv6 global: 2001:db8::20
I (7465) eth_link: DHCP lease: ip 192.0.2.20  mask 255.255.255.0  gw 192.0.2.1
I (7475) WebServer: Starting server on port: 80
I (7535) ntp_server: serving on udp/123 (dual-stack), reference: GPS/PPS, 3D fix, 18 satellites, stratum 16 (not locked: advertising stratum 16)
I (67680) gps_time: servo: -30186 ppb (-30.186 ppm) over 60 anchors, residual 0.1 us
I (68680) gps_time: phc stepped +1994745 ns onto the edge (+0 ns of it the set's lag)
I (70680) gps_time: locked: stratum 1 from here on (PPS edges so far: 68, rate -30186 ppb)
```

The clock is set before the network is up, and the responder answers before the
lease arrives.

Two things have to be true before that answer can be stratum 1, and they arrive
in that order.

The crystal's rate is not known until sixty anchors have been fitted. Until it
is, the counter is unsteered: 30 ppm off on this board. A stratum-1 answer would
be that far out.

The counter is then stepped onto the edge, because the phase the unsteered
minute walked has to come off. For one more edge, the reading on record is the
one taken before the step.

No stratum-1 second in the first three minutes after it had the counter more
than 330 ns from its edge. A client polling early gets LI 3 and stratum 16, and
discards the answer. The gate exists for that.

The address the lease prints is the one to use. `curl http://<box>/healthz` and
`ping` should both answer, and `<box>` is that address in every example below. A
ping reply proves the whole path: PHY, RMII clocking, DHCP, lwIP, ICMP.

IPv6 comes up beside IPv4 with no configuration: a `fe80::` link-local at
link-up, and a global address from the router's advertisements. See
[IPv6](#ipv6).

There is no RTC. Until something sets it the clock reads 1970 plus uptime.
`/healthz` reports `time_set` to say which.

## Console

The console streams the log by default: every line, no prompt, and commands
still run. `console on` is the debug state, with a prompt and the log silenced.
`console off` restores it. Commands work in both. Nothing is persisted. A reboot
comes back logging.

Raw, without `idf.py`. The reader expects CR:

```console
$ stty -F /dev/ttyACM0 115200 raw -echo -hupcl
$ printf 'status\r' > /dev/ttyACM0
```

The console covers what the HTTP API does, for when the network is the fault.
Settings go through the same validation as `POST /config`, and actions use the
same functions as the HTTP handlers.

The console is unauthenticated. The cable is the credential. `config` prints the
whole blob, and there are no secrets in it. The [API token](#the-token) lives in
its own NVS namespace and is only ever reported as its length.

**Addressing**

| Command | Effect |
|---|---|
| `net` | show mode, address, gateway, resolver, link |
| `net static <cidr> <gw> [dns]` | set a static address, persist and apply live |
| `net dhcp` | back to the DHCP client |
| `eth` | link state, MAC restart count, addressing |
| `eth restart` | restart the MAC and reset the PHY |
| `eth hardreset` | full MAC re-initialisation: a recovery for a stopped receiver |
| `eth kick` | wake the EMAC receive task and poll its descriptor ring |

**State**. Read-only.

| Command | Effect |
|---|---|
| `status` | one screen: version, uptime, link, addressing, IPv6, fix, mode, owner, stratum, dispersion |
| `netstat` | NTP, fast ring, raw stamp, frame class, lwIP and EMAC DMA counters |
| `logs [bytes]` | the tail of the RAM log, up to the given size (default 4096), without opening the port that resets the board |

**Service**

| Command | Effect |
|---|---|
| `serve <on\|off>` | answer UDP/123 |
| `timesource <off\|dhcp\|static\|gps\|auto>` | where the clock comes from |
| `ntpserver [host]` | upstream for `timeSource=static` |
| `hostname [name]` | DHCP hostname |
| `log [<ip> <port>]` | UDP log sink |
| `console on` / `console off` | prompt and silence, or back to the log stream |
| `token` | say whether writes need a token |
| `token set <value>` | set or replace it: 1..64 printable characters, no spaces |
| `token clear` | drop it. Every write is open again |

**Config**

| Command | Effect |
|---|---|
| `config` | print the stored config, pretty (`config raw` for one line) |
| `config set <key> <value>` | any key from [Configuration](#configuration) |
| `config reset` | compiled-in defaults, keeping what was measured on this unit: the survey, held position, delays, baud and boot count |

**Receiver**

| Command | Effect |
|---|---|
| `gps` | fix, satellites, survey progress, mode |
| `gps survey stop` | back to a moving position. The held position is kept in NVS for `fix` |
| `gps survey fix` | lock the held position: the survey's mean while that is still in RAM, otherwise the record in NVS |
| `gps reset [soft\|hard\|power\|cold]` | reset the receiver. `hard` re-initialises the front end. `cold` also drops the almanac |
| `gps ant <on\|off>` | antenna bias, for swapping an antenna under the same settings |
| `gps gnss <hex>` | constellation mask, `1`..`ff` |
| `gps suppress <s>` | ignore PPS edges for `s` seconds, a deliberate holdover. `0` to stop |
| `gps defaults` | clear the receiver's configuration to its own defaults |

**Board and NVS**. IDF's own commands.

| Command | Effect |
|---|---|
| `help [cmd]`, `version`, `restart`, `free`, `heap`, `tasks` | usage, build, reboot, memory, task list with each task's core |
| `log_level <level> [tag]` | log level, all tags or one. `log_level debug tx_lag` (or `ntp_server`, `ptp`, `gps_time`) shows the periodic diagnostics |
| `nvs_namespace`, `nvs_list`, `nvs_get`, `nvs_set`, `nvs_erase`, `nvs_erase_namespace` | read and write the NVS partition directly |

Two things are deliberately missing from the console. Firmware upload is one: an
upload needs the network it is delivered over, and a serial reflash is the
fallback. Static IPv6 is the other, because it is SLAAC only.

`config reset` keeps the calibration because that is the part a reset cannot
rediscover from the network. A box reset in the field comes back serving, on the
same antenna position, without anyone driving out to survey it again. `gps
defaults` is the command that forgets the receiver's own setup.

## Configuration

`/config` reads and writes a flat JSON object whose values are all strings, and
keeps it in NVS so a reboot does not lose it. Unknown keys are ignored. That is what lets a client older or newer than the
firmware work: it sends what it knows and gets back what the box has.

| Key | Default | Effect |
|---|---|---|
| `hostname` | `esp32p4-ntp` | netif hostname and DHCP option 12. 32 characters max. A change reaches the lease at the next renewal. |
| `tz` | `AEST-10AEDT,M10.1.0,M4.1.0/3` | POSIX TZ for `localtime()`. Presentation only. NTP always serves UTC. |
| `timeSource` | `dhcp` | `dhcp` takes the server from DHCP option 42, `static` polls `ntpServer`, `gps` disciplines from the receiver, `auto` is `gps` with the upstream behind it, `off` leaves the clock alone. Unknown values are rejected. |
| `ntpServer` | *(empty)* | Upstream host or address for `static`, and preferred over option 42 under `auto`. A hostname is resolved through the lease's DNS. An IPv6 literal is stored but cannot sync. |
| `ptpMode` | `off` | `off`, `master` or `slave` ([PTP](#ptp)). |
| `ptpDomain` | `0` | PTP domain, 0..127. |
| `ptpPriority1` | `128` | priority1 in the Announce, 0..255. |
| `serveNtp` | `on` | `off` stops the responder within a second, `on` restarts it, no reboot. Serving an unlocked clock is safe: it answers stratum 16 with LI 3. |
| `ntpFastPath` | `on` | `on` answers client-mode NTP from the EMAC receive hook. `off` sends it through lwIP as before. Mode 6 always stays on lwIP. |
| `ntpTurbo` | `off` | Load-test mode. `on` answers every well-formed request: no rate limit, no client telemetry, no per-reply profiling. Turn it off for normal service. |
| `dscp` | `0` | DSCP value for NTP replies, 0..63. Applied to IPv4 and IPv6. |
| `ipMode` | `dhcp` | `static` programs the three keys below instead of taking a lease. |
| `ipAddress` | *(empty)* | `a.b.c.d/len`, len 1..30. Programmed only in `static` mode. |
| `ipGateway` | *(empty)* | Optional even in `static` mode: a box with an address and no route is still on the wire. |
| `ipDns` | *(empty)* | Optional. Empty clears the resolver. |
| `gpsTimeMode` | `moving` | `moving`, `survey` or `fixed`. Prefer `POST /gps/survey`, which sets this with the parameters. |
| `gpsFixedPos` | *(empty)* | `x,y,z,acc_mm[,validated]` in centimetres and millimetres, for a surveyed or known antenna position. An accuracy above 60000 is read as a legacy variance (mm²) and square-rooted. Re-sent at every boot. |
| `gpsSurvey` | *(empty)* | `hours,acc_mm`, hours 2..48, acc_mm 50..60000. Read when a survey is armed from NVS. |
| `antDelayNs` | `0` | Antenna lead delay in ns, up to 200000. Brings the pulse forward by the cable's delay. |
| `gpsUserDelayNs` | `0` | Calibration term in ns, ±10 ms, kept separate from the lead so a measured correction stays distinguishable from a cable length. |
| `gpsBaud` | `38400` | Written by the firmware when frames arrive at a new rate. Set by hand only if the stored value is wrong. |
| `logHost` / `logPort` | *(empty)* / `5514` | UDP log sink, a dotted quad. `""` clears it. |
| `boots` | `0` | Read-only boot counter. |

```console
$ curl -s -X POST -H 'Content-Type: application/json' \
       -d '{"hostname":"p4-ntp","tz":"UTC0"}' http://<box>/config
$ curl -s -X POST http://<box>/config/reset
```

Body size is capped at 4 KB and string values at 63 characters. Longer values
are truncated and logged. A value outside a key's set of values is rejected and
the whole request applies nothing, with a 400. Writes are open until a token is
set, and then need it. See [the token](#the-token).

## HTTP API

Success is a 2xx with the resulting state as the body. Failure is
`{"error":"...","statusCode":N}` with the matching status. Unknown paths and
wrong methods get the same JSON shape.

| Method | Path | Purpose |
|---|---|---|
| GET | `/healthz` | uptime, clock, build, internal heap and PSRAM free, link, addresses, clock source, servo, responder |
| GET | `/metrics` | the same state as Prometheus text |
| GET | `/clients` | bounded hot client table, totals and approximate distinct sources |
| GET | `/clients/events` | sequenced hot-table change queue, with `since` as cursor and acknowledgement |
| GET | `/config` | current settings |
| POST | `/config` | apply any subset of the keys, persist, echo back |
| POST | `/config/reset` | compiled-in defaults, keeping the unit's calibration |
| GET | `/logs` | the tail of the log kept in RAM, as text |
| GET | `/auth` | whether writes need a token, and its length |
| POST | `/auth` | `{"token":"..."}` to set it, `{"token":""}` to clear it |
| POST | `/ntp/sync` | poll the upstream now and wait up to 5 s. While the receiver serves, report the lock |
| POST | `/ntp/txlag` | transmit correction on or off, for A/B runs |
| GET | `/gps/info` | receiver identity, servo, signal, antenna, configuration answers |
| GET | `/gps/bench` | all of the above plus the configuration echoes, for a bench session |
| GET | `/gps/sats` | per-satellite C/N0, elevation and azimuth |
| GET | `/gps/samples` | drain the 900-epoch ring by cursor |
| POST | `/gps/survey` | `{"action":"start","hours":24,"acc_mm":30000}`, `{"action":"fix"}`, `{"action":"stop"}` |
| POST | `/gps/pps` | ignore PPS edges for `{"suppress_s":N}` seconds, the holdover test hook |
| POST | `/gps/ant` | `{"bias":"on"\|"off"}`, `{"delay_ns":N}` cable delay, `{"user_ns":N}` calibration, `{"pulse_ms":N}`, `{"period_us":N}` |
| POST | `/gps/gnss` | `{"set":"max"\|"beidou"}` or `{"mask":N}` |
| POST | `/gps/reset` | hot start. `{"cold":true}` also drops the almanac. `{"hardware":true}` re-initialises the receiver |
| POST | `/gps/baud` | `{"baud":38400,"module":true}` |
| POST | `/eth/restart` | restart the MAC |
| GET | `/firmware` | build and slot information |
| POST | `/firmware` | write the body into the inactive slot and reboot into it |
| GET | `/coredump` | what the last panic was: whether there is one, its size and reason |
| POST | `/coredump` | `{"action":"erase"}`, drop the stored dump |

Reads are open. A monitor should not need a secret to say a box is healthy, and
no read asks for one. Writes are open until a token is set. After that, every
write needs it: `POST /config`, `/gps/*`, `/firmware`, `/coredump`, and a change
to the token itself. `GET /logs` and `GET /coredump` are the exception among
reads, because the log says what is installed and where, and the dump contains
RAM. Those two want the token too.

`/healthz` reports `ptp_mode`, and while PTP is on the domain and its counters:
`ptp_sync_sent`, `ptp_announce_sent`, `ptp_delay_resp`, `ptp_frames`,
`ptp_last_peer`, plus `ptp_offset_ns` and `ptp_slave_measured` as a slave.

It also reports the clock source, the responder's live claim, the receiver's fix
and the servo. The hardware stamp path has its own group: `phc` (the 1588
counter is running), `hw_rx_stamps`, `hw_tx_stamps` and `hw_tx_missing`. A zero
that is not moving is the answer. The fast ring is reported as `ntp_fast_*`.
The responder's per-reply profile is reported as `ntp_serve_prof_*`.

The client table adds `ntp_clients_tracked`, `ntp_clients_distinct` and
`ntp_client_evictions`. The old `ntp_clients` field remains the distinct sources
among the last 16 answers.

Some fields appear only when they apply, because a healthy box has nothing to
say about them: `gps_tp5_rejected`, `gps_ant_cfg_rejected`, `gps_ant_short`,
`gps_ant_latched`, `gps_pps_suppressed_s`. Address fields are omitted until each
address exists. `ip` is the board's, not the caller's. The same JSON comes back
over either family. `/metrics` reports the same state in the shape a scraper
wants.

### `/metrics`

The output is Prometheus text: one `# TYPE` line per family, then the sample,
all prefixed `ntpbox_`. Values are in base units, so seconds, bytes and parts per
billion. A duration is a float with nine significant digits. A count stays an
integer.

`2^24` reads as a count, not as `1.6777216e+07`. Counters are `_total` and only
climb. Gauges are the state at this scrape.

```console
$ curl -s http://<box>/metrics | grep -c '^ntpbox_'
$ curl -s http://<box>/metrics | grep ntpbox_gps_
```

The families are grouped by the question each one answers. In the table, `...`
stands for the part of the prefix already written.

| Group | Families |
|---|---|
| identity | `ntpbox_info` (version, slot and reset reason as labels), `ntpbox_uptime_seconds`, `ntpbox_boots_total`, `ntpbox_ota_confirmed` |
| memory | `ntpbox_heap_free_bytes`, `ntpbox_heap_min_free_bytes`, `ntpbox_heap_largest_block_bytes` (internal SRAM), `ntpbox_psram_free_bytes`, `ntpbox_psram_total_bytes` |
| API | `ntpbox_api_token_set`, `ntpbox_api_requests_total`, `ntpbox_api_refused_total`, `ntpbox_log_dropped_bytes_total` |
| clock source | `ntpbox_time_owner_info{owner=...}`, `ntpbox_time_fallback_total`, `ntpbox_time_fallback_age_seconds` |
| the receiver | `ntpbox_gps_locked`, `..._fix`, `..._satellites`, `..._satellites_used`, `..._time_valid`, `..._fix_ok`, `..._anchored`, `..._pps_total`, `..._pps_age_seconds` |
| the UART | `ntpbox_gps_uart_rx_bytes_total`, `..._tx_bytes_total`, `..._parity_total`, `..._framing_total`, `..._overrun_total`, `ntpbox_gps_frames_total`, `..._frames_dropped_checksum_total`, `..._frames_dropped_length_total`, `..._baud_rescans_total` |
| the watchdogs | `ntpbox_gps_stream_age_seconds`, `..._stream_stalled`, `..._stream_recoveries_total`, `ntpbox_gps_task_silent_seconds` |
| signal and geometry | `ntpbox_gps_cn0_max_db_hz`, `..._cn0_mean_db_hz`, `ntpbox_gps_dop{dimension=...}` (geometric, position, horizontal, vertical), `..._jamming_index`, `..._agc_count`, `..._noise_per_ms` |
| the receiver's own accuracy | `ntpbox_gps_time_accuracy_seconds`, `..._frequency_accuracy_ppb`, `..._quantisation_error_seconds` |
| the servo | `ntpbox_clock_phase_error_seconds`, `..._phase_filtered_seconds`, `..._phase_steps_total`, `..._phase_step_ppb`, `ntpbox_clock_rate_ppb`, `ntpbox_clock_rate_samples`, `ntpbox_gps_dispersion_seconds`, `..._servo_steps_total`, `..._servo_clamps_total`, `..._edge_outliers_total`, `..._edge_rejects_total`, `..._stamp_jitter_seconds` |
| antenna and holdover | `ntpbox_gps_antenna_short`, `..._antenna_latched`, `..._pps_suppressed_seconds`, `..._last_holdover_seconds`, `..._last_holdover_error_seconds` |
| u-center | `ntpbox_gps_bridge_active`, `..._bridge_clients`, `..._bridge_sessions_total`, `..._bridge_refused_total`, `..._bridge_rx_bytes_total`, `..._bridge_tx_bytes_total` |
| the site's position | `ntpbox_gps_time_mode_info{mode=...}`, `..._hold_validated`, `..._survey_elapsed_seconds`, `..._survey_target_seconds`, `..._survey_accuracy_metres` |
| the upstream | `ntpbox_upstream_locked`, `..._reachable`, `..._last_sync_seconds` |
| hardware stamps | `ntpbox_phc_hardware`, `ntpbox_hw_rx_stamps_total`, `ntpbox_hw_tx_stamps_total`, `ntpbox_hw_tx_missing_total`, `ntpbox_hw_tx_errors_total` |
| PTP | `ntpbox_ptp_info{mode=...}`, `ntpbox_ptp_frames_total`, `..._sync_sent_total`, `..._announce_sent_total`, `..._delay_resp_total`, `ntpbox_ptp_slave_offset_seconds`, `..._slave_measured_total` |
| serving | `ntpbox_ntp_serving`, `..._stratum`, `..._leap`, `..._demoted`, `..._root_delay_seconds`, `..._root_dispersion_seconds`, `..._requests_total`, `..._answered_total`, `..._kod_total`, `..._dropped_total`, `..._clients`, `..._rate_per_minute`, `..._tx_lag_seconds`, `..._tx_scatter_seconds`, `..._tx_corrected_total`, `..._serve_bound_seconds`, `..._malformed_total`, `..._limited_total`, `..._interleaved_*`, `..._fast_dropped_total`, `..._fast_depth`, `..._fast_pushed_total`, `..._fast_popped_total`, `..._fast_max_depth` |
| responder profile | `ntpbox_ntp_serve_prof_requests_total`, `..._total_avg_us`, `..._ref_avg_us`, `..._build_avg_us`, `..._send_avg_us`, `..._total_max_us`, `..._send_max_us` |
| clients | `ntpbox_ntp_clients_tracked`, `ntpbox_ntp_clients_distinct`, `ntpbox_ntp_client_evictions_total`, `ntpbox_ntp_client_events_dropped_total`, `ntpbox_ntp_client_events_coalesced_total` |

The families that only apply sometimes are absent rather than zero. So are the
receiver's. Each waits for the message that answers it:

- the UART counters, until MON-IO has answered
- the C/N0 group, until satellites are being used
- the DOP group, until NAV-DOP has arrived
- the accuracy pair, until NAV-CLOCK has
- the jamming group, until MON-HW has answered (which does not need a fix)
- the bridge counters, until a u-center session has opened
- the survey group, until a survey is running

An absent family means not applicable now. `ntpbox_gps_locked`,
`ntpbox_ntp_serving` and `ntpbox_link_up` are the flags that say whether the
rest of the group means anything. `ntpbox_info`, `ntpbox_time_owner_info`,
`ntpbox_ptp_info` and `ntpbox_gps_time_mode_info` report the version, slot,
reset reason, clock owner, PTP mode and time mode as labels.

Three metrics are worth an alert on a time server:

- `ntpbox_gps_locked` falling.
- `ntpbox_clock_phase_error_seconds` rising past a microsecond.
- `ntpbox_time_fallback_total` climbing.

The first two mean the clock is no longer being steered. The third means it
already is not.

Four more say why it stopped, or that something else will break first:

- `ntpbox_ota_confirmed` going to 0: this image rolls back at the next reset.
- `ntpbox_api_refused_total` climbing while `ntpbox_api_requests_total` barely
moves: somebody is guessing at the token.
- `ntpbox_log_dropped_bytes_total` climbing: the RAM log has lost its history,
which a crash note needs.
- `ntpbox_gps_jamming_index` rising while `ntpbox_gps_agc_count` falls: an
interferer, not weather.

`ntpbox_gps_locked` is 0 for the first ~70 s of every boot. It comes up once a
rate is fitted and the counter is stepped onto the edge. An alert on it wants a
`for:` longer than that.

### The token

`POST /auth` sets it. `GET /auth` reports `{"required":true,"length":24}` and
never the value. The length is enough to check a stored copy against.

```console
$ curl -s -X POST -d '{"token":"'"$(openssl rand -hex 16)"'"}' http://<box>/auth
{"required":true,"length":32}
$ curl -s -H 'X-Auth-Token: <token>' -X POST http://<box>/config/reset
$ curl -s -X POST http://<box>/config/reset
{"error":"missing or wrong token: see GET /auth","statusCode":401}
```

Either `X-Auth-Token: <token>` or `Authorization: Bearer <token>`. The compare
is constant-time, and a 401 sends `WWW-Authenticate: Bearer`. Refusals are
logged once every twenty. An attacker cannot use the log as a lever. They are
also counted: `ntpbox_api_refused_total` against `ntpbox_api_requests_total` is
the same fact, without needing the token to read it.

The bootstrap is deliberate. While no token is set, `POST /auth` needs none,
because that is how the first one gets there. Once one exists, setting,
replacing or clearing it needs the current token. No network path can drop it
without presenting it.

It lives in its own NVS namespace. `GET /config` never prints it, and `config
reset` never clears it. When it is lost, `token clear` on the console is the way
back in.

The token is a plain string in NVS. Anyone with console access has it.

### The log, in RAM

The firmware's own log is mirrored into an 8 KB ring in internal RAM by the
`esp_log` hook. The lines that explain a fault survive the network going away
with them. A UDP sink needs the network that just failed. `GET /logs` and `logs`
on the console serve the same tail, oldest line first. The first line says how
many bytes have been dropped since boot.

A full ring costs one old line per new one, and 256-byte lines mean about a
hundred of them. That first line is `ntpbox_log_dropped_bytes_total` on
`/metrics`, which needs no token. A monitor can watch the history disappear
without being allowed to read it.

`console on` silences the log at the level check. The ring stops recording while
the prompt is up and starts again at `console off`. A box left at the prompt has
nothing new to show.

### `/coredump`

A panic on a mast leaves no UART to read. `CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH`
writes the failing task's stack to a 128 KB partition at the end of the table.
`GET /coredump` says afterwards what it was:

```console
$ curl -s -H 'X-Auth-Token: <token>' http://<box>/coredump
{"present":true,"size":41224,"reason":"Guru Meditation Error: ...","note":"backtrace with `idf.py coredump-info` on the matching build"}
```

There is no download. A dump is only readable against the ELF for that exact
build, which means the cable anyway. `POST /coredump` with `{"action":"erase"}`
clears it.

The partition is appended to IDF's `partitions_two_ota_large.csv`, with the
offsets left to the generator. The layout a field unit already has is unchanged.
An OTA can move a box onto the new table without touching NVS.

## GPS reference

`timeSource=gps` makes the box a stratum-1 server. `auto` adds an upstream
behind it ([fallback](#fallback)).

On a cold start the receiver has no time. If an upstream clock has set the
system time, the firmware sends one `UBX-MGA-INI-TIME_UTC` while the receiver
has no valid time of its own. The aid states 1 s of accuracy. It waits for
frames and a fresh upstream sync, and it is sent once per boot or receiver
reset. It does not restart the pulse generator. `gps_time_aids` on `/healthz`
counts the sends.

The receiver is configured at every boot with `UBX-CFG-MSG`: `NAV-PVT` and
`NAV-TIMELS` once a second, all NMEA off. Each message is sent on its own and
waits for its own ACK or NAK, because this module answers some and ignores
others. Only the port settings are saved to the receiver's flash.

The line starts at the rate in `gpsBaud`, 38400 as shipped. With no valid frame
in 4 s it walks 9600, 115200, 57600, 19200 and 4800, then starts over. 38400
keeps the line about 10% busy with the diagnostics enabled, against 43% at 9600.
`POST /gps/baud {"baud":38400,"module":true}` moves it. Without `module` only
the host moves.

If a whole pass hears nothing, a reset is sent at every rate, at most once a
minute, and the scan resumes at 9600.

Only the receiver's IO section goes to its flash. A new rate therefore
survives a power cut without also pinning the message rates and the constellation
mask to the boot that set them. The rate stays until the module is power-cycled, and the
firmware writes the old one back if frames stop arriving. This module never ACKs
`CFG-PRT`, so silence means the change took, and only a NAK stops the move.

### Constellations

`UBX-CFG-GNSS` is asserted at every boot: **GPS + Galileo + GLONASS + QZSS**.
SBAS and IMES are off. Nothing here applies SBAS corrections, and IMES is an
indoors system.

**BeiDou and GLONASS are mutually exclusive on this receiver.** Enabling BeiDou
is NAKed while either GLONASS or Galileo is on. Two coherent sets exist:

| `POST /gps/gnss` | Set |
|---|---|
| `{"set":"max"}` (default) | GPS, Galileo, GLONASS, QZSS |
| `{"set":"beidou"}` | GPS, BeiDou, QZSS, trading GLONASS and Galileo |

`{"mask":N}` takes one bit per `gnssId` (GPS 0, SBAS 1, Galileo 2, BeiDou 3,
IMES 4, QZSS 5, GLONASS 6). A refused mask leaves the old set in place and
reports `gnss_cfg` as `rejected`.

A new constellation takes minutes to appear. Galileo took about seven minutes,
and ten to fill out.

### Surveying the position

A timing receiver should not be solving its own position. While it does, the
position wanders with the clock and the pulse with it. With the position fixed
it solves time only.

```console
$ curl -s -X POST -d '{"action":"start"}' http://<box>/gps/survey
$ curl -s http://<box>/gps/info | grep svin          # watch it
$ curl -s -X POST -d '{"action":"fix"}' http://<box>/gps/survey
```

The defaults are 24 hours and a 30 m limit. The receiver ends a survey only when
both the minimum duration and the mean variance limit are met. The limit is
compared with the site's scatter. A limit below it never finishes.

Pick the limit from `gps_svin_acc_mm` while the survey runs. 30 m works here. 3
m never did.

A finished survey is logged with its accuracy, not held automatically. Changing
the mode mid-survey does not restart it. `stop` then `start` does.

`fix` locks what it has: the survey's mean while that is still in RAM, otherwise
the record in NVS. It therefore works after a reboot and after `stop`.

An older record stored the survey variance where the accuracy goes. That is
converted on the way in and rewritten in mm.

`stop` leaves the record alone. The position outlives a move back to a moving
position, and `fix` can restore it.

With neither, `fix` asks for mode 0. The receiver keeps solving a moving
position and nothing is recorded as held. `hold_wanted` in `/gps/info` stays
off, and the log says the time mode was cleared rather than claiming a lock at 0
0 0.

The mode and position are re-sent from NVS at boot. `CFG-TMODE2` restarts the
pulse generator. It is not sent until there is a fix, satellites and a live
edge. A refusal after that backs off from 5 s to 5 min.

### Antennas

The M8T has an antenna supervisor, and `CFG-ANT` bit 2 (open-circuit detection)
is the one this firmware rejects. `0x0F` is NAKed. `0x0B` with the pins named is
accepted. A NAK is about the whole message. Any one unsupported bit hides an
otherwise complete feature.

With the bias on, `agc` falls from about 5300 to the low hundreds and `cn0_max`
goes from 0 to 42–44. Compare antennas by C/N0, not satellite count.

Turning the bias off and on again does not bring the sky back by itself. The
receiver stays at zero satellites until it re-initialises its front end, so
`/gps/ant` queues a reset on the off-to-on edge.

The RF connector is SMB. An SMA adapter on it is a snap-fit with real loss and
contact risk. Reseat it before blaming the antenna.

A known lead delay goes in as `{"delay_ns":N}`. Coax is about 5 ns per metre.

### `/gps/info` and `/gps/sats`

`/gps/info` is the polled subset of the receiver diagnostics. `/gps/bench` has
all of them. `ant_cfg` and `timtp` are `rejected`, `accepted` or `silent`.

| Key | Means |
|---|---|
| `cn0_max` / `cn0_mean` / `cn0_used` | C/N0 on used satellites, dBHz. How two antennas are compared. |
| `agc` | AGC count. Pinned near 5460 is a desensed front end: no preamp, an open feed, or an interferer. |
| `jam_ind` / `jam` | Interference index and verdict. High alongside *low* `agc` means an interferer rather than a missing feed. |
| `noise_dbm` | `MON-HW` noise floor. Barely moves here. `agc` and `cn0` are the tell. |
| `ant` / `ant_power` / `ant_bias` | What the supervisor reports and what the switch is doing. |

`/gps/sats` is C/N0 with elevation and azimuth per satellite, for a polar plot.
C/N0 against elevation separates a reflection from a low satellite. `flags` is
the receiver's own word: `svUsed` bit 3, `health` bits 4–5. `elev` is `-91`
before a fix.

### u-center, at the same time as the server

`u-center` can be attached to TCP port 3333 while the box serves time. While a
client is attached it is the only writer. The bridge reads the UART and hands
every frame to the same parser the clock uses. The firmware sends no
configuration of its own. `MON-COMMS` is answered locally, because this module
ignores the poll that `u-center` opens with.

Four clients at once. A fifth is refused with `bridge_refused` set. There is no
authentication on the port.

`tools/mon_comms_probe.py` and `tools/poll_matrix.py` speak to it the same way.
See `docs/ubx.md`.

### Lock, holdover, and what a client sees

| State | LI | stratum | refid | A client does |
|---|---|---|---|---|
| fix ≥ 2D, valid time, a rate fitted, the counter inside 100 µs, edge in the window | 0 (1 or 2 in the minute before a leap) | 1 | `GPS` | trusts it |
| fix and a measured rate, edge older than 10 min | 3 | 16 | `INIT` | discards it |
| no fix / no edge / edge over 3 s old | 3 | 16 | `INIT` | discards it |
| the first minute after boot: no rate fitted yet | 3 | 16 | `INIT` | discards it |
| the second or two after it: fitted, counter not stepped yet | 3 | 16 | `INIT` | discards it |

Before the crystal's rate is known (sixty anchors, a minute) the answer is
stratum 16 whatever the fix says. It stays there until the counter has been
stepped onto its edge a second or two after the fit. Three missed edges demote
the server.

After that the lock window is ten minutes, with root dispersion growing 1 µs per
second from about 22 µs at the edge. Replies are also demoted once dispersion
passes 400 µs. By that arithmetic that is about six minutes into a holdover,
before the ten-minute window ends. That figure is worked out from the code, not
measured.

The lock is `lock_gate.h`. Its hard gates ask whether there is anything to serve
at all:

- an anchor
- a NAV-PVT date and time
- a fix of 2 or above. A fix of 5, time only, passes, because that is the steady
state once the position is held.
- an anchor inside the window
- a rate fitted since boot
- the served counter inside the 100 µs band

They decide at once.

Its soft gates ask whether this edge's reading can be believed:

- refused
- critically jammed
- the system clock's lag past what its rate error explains
- a residual outside the 20 µs band

They are voted over three edges.

The hard gates read NAV-PVT facts held for two seconds rather than as each epoch
arrives. One epoch of bad facts cost the lock for 1.08 s. Two seconds at the
crystal's worst allowed rate is 2 µs, less than the dispersion already being
served. When the lock goes, the log names the gate that failed rather than the
fix type.

The rate gate is a latch set where the first fit commits, not the live sample
count. A gap or a reference step restarts the fit window, and the counter keeps
the trim the servo last gave it. Reading the live count would cost the lock for
a minute after every three-second gap. The latch costs the boot once.

The counter gate is hard for a different reason. A voted gate only demotes. A
box that has never been in lock would claim after two bad votes. The boot has
exactly those two edges between the fit and the step. It is also a measurement
of the clock the replies carry rather than a judgement about one edge.

It reads `m_phcPhaseNs`, and only while that reading is current: a counter read
inside the lock window, with PTP steering the counter. Before PTP steers, served
time is `esp_timer` and the phase says nothing about a reply.

The offset gate reads the system clock, not the counter. That clock has no rate
control: `adjtime()` moves `CLOCK_REALTIME` and leaves its rate alone. Between
corrections it falls behind by the rate error that built up in the interval.

On this board that is 30 µs, measured as +30.19 µs of lag against a fitted
−30.176 ppm. The gate allows exactly that much (`slew_lag_ns` in `/gps/info`,
counted from the last correction) and votes on the rest.

The rest is a clock no longer being corrected. Still handed a slew every second,
it keeps falling behind at the same 30 µs. A band of 500 µs above the expected
lag catches it in under twenty seconds.

It did not, once. A boot lost the lock for 1.04 s to a 100 µs band that allowed
for none of the sawtooth. The log named the offset gate. The counter's own gate
is hard and would have been named first. The counter was inside its 100 µs band
throughout.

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

### The servo

Every anchor is one sample of the mono counter against the GPS. A least-squares
fit over the last five minutes gives the crystal's rate error in ppb: about −30
ppm on this board, wandering with temperature. Negative means the counter runs
slow. The fit is the size of the correction that follows, not an error left
behind, so `ntpbox_clock_rate_ppb` is the measurement the servo cancels.

What it leaves is the fit's residual, which shows up as the phase holding still
(tens of ns, not tens of ppm). A rate left uncorrected would walk the phase 30
µs a second. The mono counter is a dedicated GPTimer at 40 MHz (25 ns),
aligned to `esp_timer` at boot. It has no snapshot register shared with either
the system timer or the RTOS tick.
Same epoch, same crystal, a step finer.

The rate is pushed into the 1588 counter (`esp_eth_mac_adj_ptp_time()`). The
counter that served time and PTP stamps come from runs at GPS rate. A holdover
error is then the fit's residual rather than rate times gap: 2 µs across 151 s,
not 4.5 ms.

The counter's phase against the PPS edge is walked out with a rate bias, not a
step. The bias is up to 20 ppm on top of the fitted rate (`phc_slew_ppb`,
`phc_phase_ns`). The second boundary moves onto the edge smoothly.

Stepping was worse. A step of up to 10 µs every hour or two showed up as a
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
is itself causing. That lets the deadband be 50 ns rather than 200.

Against a plant built to the same wander and scatter this box shows, the
filtered loop halves the phase's rms and its worst case. It also halves the rate
it moves to do it.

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

It is a window figure, not a per-edge one, and it moves with temperature. Across
five minutes, a few ppb of the crystal's own wander is a few hundred ns of sag.
That counts as much as the stamping does. Over an hour on this board it read 25
ns with the receiver quiet and 890 ns while the receiver was re-settling after a
reboot. The copies in the ring are snapshots of the fit as it stood when each
sample was pushed. They trace that figure's history, not the spread of
individual edges.

### Accuracy, and the parts that are not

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
- Leap seconds come from the receiver, not from a constant. `NAV-TIMELS` holds
the GPS-UTC offset, and an announced leap sets LI in the last minute before it.
The indicator is gated on the change type and the countdown, because the module
reports a non-zero countdown even with nothing announced. Unlocked, LI is 3.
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

It grows 1 µs per second of holdover. The 400 µs demotion lands about six
minutes in. `/healthz` reports it before 16.16 rounding.

It is a bound, not an accuracy. `docs/metrology-plan.md` says what would have to
be measured before it could be called a budget.

## Serving NTP

`NtpServer` answers on UDP/123 from one dual-stack socket (`AF_INET6`,
`IPV6_V6ONLY=0`, bound to `::`), started on the first lease beside the HTTP
server. It serves whichever source set the clock: stratum 1 from the GPS,
stratum 3 from the upstream.

| State | LI | stratum | refid |
|---|---|---|---|
| GPS locked | 0, or 1/2 in the minute before a leap | 1 | `GPS` |
| upstream locked, synced under 15 min ago | 0 | 3 | the upstream's address |
| not locked | 3 | 16 | `INIT` |
| over the rate limit | 0 | 0 | `RATE` |

Stratum 3, not 2, because lwIP's SNTP client does not keep the upstream's own
stratum. This device cannot know whether it is one or two hops from the
reference, and under-claiming is the safe error.

On the wire:

- **Answers client mode 3, versions 1 through 4, and replies in the request's
version.** Legacy v1/v2 clients share the 48-byte header and are answered
instead of being counted malformed. Everything else gets silence: a mode 4
packet (another server), mode 1, mode 7 private probes, or anything under 48
bytes. A version 1 packet in a non-client mode stays in the malformed split.
- **Always 48 bytes out, never more than came in.** No MAC, no extension fields
echoed.
- **Replies go out as raw frames**, built here. The transmit stamp comes from
the MAC rather than from a read after `sendto()`. The destination MAC is the one
the request arrived from. No ARP or NDP lookup stands between the stamp and the
wire.
- **Origin timestamp is the client's transmit field byte for byte**, including
an all-zero one.
- **Precision −20**, about 1 µs.
- **refid** is the upstream's IPv4 address at stratum 3. When the upstream is a
  hostname, it is a stable FNV-1a of the name. lwIP does not expose the resolved
  bytes that RFC 5905's MD5 would need. At stratum 1 it is `"GPS\0"`.
- **Rate limit**: a 16-packet burst per source address (a few `sntp` runs). Then
one request per 2 s. Then one `RATE` kiss-o'-death per second. Then silence.
Eight addresses are remembered.
- **DSCP**: `dscp` sets the 6-bit field in replies, IPv4 and IPv6. The raw path
writes it into the IP header. The socket path sets `IP_TOS`, which this lwIP
carries into both families. The default is 0, best effort. A switch has to be
configured to act on the value, or it changes nothing. `ntp_dscp` on `/healthz`
and `ntpbox_ntp_dscp` on `/metrics` hold the configured value.
- **Log**: one line at start-up and one for the first request. The per-minute
counts are at debug level.

Not included: NTS, and broadcast or multicast.

### Interleaved mode (RFC 9769)

An interleaved request puts the previous reply's receive timestamp in its
origin, and the reply puts that exchange's transmit timestamp there, measured by
the MAC. Use it. A basic reply's transmit field is written before the frame
leaves. On a test client that showed as an 85 µs bias, which `xleave` removed.

Replies that fall back to `sendto()` have no hardware transmit stamp. Their
transmit stamp is moved later by `ntp_tx_lag_us`: the median duration of a
`sendto()` to the device's own address, probed every 5 s. It is a lower bound,
since the driver and wire come after the call. `ntp_tx_corrected` counts the
replies it was added to. It is normally 0 on the fast path. `POST /ntp/txlag
{"enabled":false}` turns it off.

The saved-pair table is 24 entries, keyed by address, dropped after two minutes.
A client further behind than that gets a basic reply.

### Control queries (`ntpq`)

The same socket answers read-only mode 6 ([RFC
9327](https://www.rfc-editor.org/rfc/rfc9327.html)): `READSTAT`, `READVAR`,
`READCLOCK`. `WRITEVAR` is refused rather than half-applied, because a write
would only duplicate `POST /config`.

```console
$ ntpq -p <box>
     remote           refid      st t when poll reach   delay   offset   jitter
==============================================================================
*GPS(0)          .GPS.            1 l    -   16  1567    0.000    0.000    0.000
```

One association. An unlocked clock clears its reach bit and shows as unreachable
with stratum 16. The three time columns are seconds, as appendix B of RFC 5905
defines them. This receiver's nanosecond offset prints as 0.000. `ntpq -u -p
<box>` shows the same figures with units.

### Testing it

```console
$ sntp <box>                          # macOS, BSD, Linux (ntp package)
+0.114044 +/- 0.002362 <box> <box>
$ chronyd -Q 'server <box> iburst'    # as root
```

`docs/chrony.conf.example` is a client config for chrony. It names the box, uses
`xleave`, leaves `prefer` off so a bad answer can be outvoted, and keeps
internet sources below it.

`tools/ntp_test.py <ip> [ipv6]` reports what is actually on the wire. It also
sends packets a real client never sends: mode 4, mode 1, vn 2 and truncated
requests that must get silence. It checks the origin echo, IPv6, and a burst
that trips the limiter.

On `/healthz`, `ntp_requests` climbs by one for every datagram that arrived:
answered, KoD, dropped and mode 6 all count. `ntp_answered` is only the replies.
If requests climbs and the client still fails, look at the client.

With `timeSource=off`, `sntp` should say `Server not synchronized` while
`/healthz` says `ntp_stratum: 16`.

### Overload

With `ntpFastPath=on`, the EMAC receive hook copies client-mode v3/v4
requests into a 1024-entry ring and frees the frame. The responder task
builds the raw reply and sends it through the 1588 path. Mode 6, HTTP, ARP
and all other frames still go to lwIP. IPv6 client requests use the same
fast path.

The offered rate is the test load. The answered rate is lower when the ring
or the rate limiter drops requests. With `ntpTurbo=on` the limiter and the
client telemetry step aside, which is what a load test needs. With
`ntpTurbo=off` the token-bucket limiter answers a flood with KoD and
silence, so a flood test needs turbo on.

Measured 30 Dec 2026 on 081dc65 with `ntpTurbo=on`, ntpperf from a
neighbour host on the 1588 segment, basic mode, 15-22 s per step:

| Offered | Clients | Lost | Mean reply | Result |
|---|---:|---:|---:|---|
| 5,000/s | 500 | 0.00% | 45.6 us | clean |
| 10,000/s | 1,000 | 0.03% | 45.3 us | clean |
| 20,000/s | 2,000 | 0.11% | 46.0 us | clean |
| 30,000/s | 3,000 | 0.18% | 44.3 us | clean |
| 35,000/s | 3,500 | 0.21% | 49.5 us | clean ceiling |
| 40,000/s | 4,000 | 0.26% | 82.8 us | knee: latency climbs |
| 45,000/s | 4,500 | 0.29% | 11.3 ms | saturated: queueing |
| 50,000/s | 5,000 | 9.94% | 22.7 ms | ring full, drops begin |

**The clean sustained ceiling is about 35,000/s and the knee is about
40,000/s.** The ring peaked at depth 12 during a clean 10,000/s run and
dropped nothing. Past saturation the 1024 entries absorb about 20 ms of
burst before drops start. The GPS/PPS loop stayed locked through every
step, with no dropped PPS spacings and no silent-task reports.

The earlier table, from the pre-turbo firmware, topped out near 24,700/s
and is kept here only as history. At 10,000/s offered it answered 9,961/s
with 16 dropped, and at 30,000/s it saturated near 24.7k with 24,480
dropped.

The fast path pins the responder to core 1 with the PPS interrupt. HTTP and
lwIP stay on core 0. The responder runs at priority 17, like the EMAC
receive task's peers on core 0 and `pps_bind` above it. With `ntpFastPath=off`
it uses the socket path, also at 17.

`netstat` and `/healthz` report the responder's per-reply timings: average
total, receive-stamp reference, reply build and send time, plus the two
maxima. They are cumulative since boot and stay frozen under `ntpTurbo=on`,
which skips the profiling. The 45 us means above come from ntpperf's own
timestamps.

The PPS edge moves the PHC anchor while requests stamped just before it are
still queued. A small negative offset from the new anchor is now accepted, so
those replies stay on the raw path. Before that, about 11,000 replies in a
30 s run fell back to `sendto()`.

Before the fast path, an 8,000/s flood filled the 20-entry RX ring. The EMAC
receive task runs at 18 on core 0 and the responder on core 1, so the ring
drains. Receive overflow had left the MAC with overflow and
receive-buffer-unavailable set.
No frame arrived until a full MAC re-initialisation. `eth hardreset` does
that reset. `netstat` prints the DMA state, the fast ring and the frame
counts.

The build uses `CONFIG_COMPILER_OPTIMIZATION_PERF`, which compiles the main
code at `-O2`.

The figures come from `tools/ntp_load.py`. It uses one socket per source
address. Those addresses must be assigned to the interface first. `--ipv6`
runs the same test over IPv6.

The GPS task runs at 18. At 7 an 8,000/s burst starved the UART for two
seconds and lost the lock.

### Clients and query origins

The responder keeps a bounded table of the 8,000 most recently useful source
addresses, held in PSRAM. Every answered, KoD, limited, malformed, failed or
mode 6 request updates its entry. The update runs in the responder task and
uses the source address the fast path already carries. There is no per-request
allocation, no flash write and no per-request log line.

The table is a hot set, not a census. An entry holds the source address and
first and last seen uptime. It also carries query and outcome counts and NTP
versions. Each entry keeps the smallest and largest poll exponent seen in
valid requests. It records the last poll exponent, requests in the current
minute and the busiest minute in the current five-minute block.

Malformed requests are kept as a breakdown rather than one opaque counter.
The reasons are too short (< 48 bytes), NTPv1 in a non-client mode (legacy mode 0), or a version outside 1-4.
A wrong mode in versions 2-4 is the other reason.
A version-1 client-mode request is answered instead of being malformed.

Each entry also keeps a bitmask of the (version, mode) pairs seen in rejected packets.
It keeps the last rejected packet's length, first byte and first four bytes too.
The total and per-reason counts are in the `/clients` and `/clients/events` `totals` object.
Each row carries `malformed_short`, `malformed_v1`, `malformed_version`, `malformed_mode`, `malformed_shapes` and `malformed_last`.

When the table is full, the least recently seen probe is evicted. A small HyperLogLog
over five one-minute bins estimates distinct sources when eviction makes the
table an incomplete count. The estimate is exposed as `distinct` and is
approximate.

There is no published snapshot copy. `GET /clients` reads the live table under
its table lock and streams the JSON. The table copy blocks updates only for one
copy of the entry array. `GET /clients?top=64` returns the requested rows plus
`epoch`, `seq`, totals, tracked and active counts, evictions and the approximate
distinct count. `top=0` returns the whole table through an 832 KB PSRAM copy
buffer. The full read is the bootstrap and resync path, not the normal poll.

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

`epoch` changes when the responder starts. `seq` climbs within an epoch on every
observation. Coalescing and evictions leave normal gaps in the returned
sequences, so a gap in numbers is not an error. `gap` is set only when the
cursor is past the latest event or an unacknowledged event was overwritten.
If `gap` is true, if the epoch changed, or if there is no mirror yet, the
consumer resyncs with `GET /clients?top=0`. A reader that cannot take the hot
table for a census should use `distinct` and the totals, not `tracked`.

The board reports addresses only. ASN, country, prefix and reverse DNS belong
to the viewer, which caches them and looks them up without delaying a poll.
`/clients` is a read like `/healthz`, so it stays open on the LAN. The viewer is
the place to mask addresses when the page is public: `CLIENT_IPS=masked`.

## PTP

`ptpMode` makes the box speak IEEE 1588 on the same wire, from the same counter.
`master` announces it and sends Sync and Follow_Up. `slave` follows an announced
master and reports the offset. Off by default.

| `POST /config` | |
|---|---|
| `"ptpMode":"master"` | announce, Sync every second, answer Delay_Req |
| `"ptpMode":"slave"` | follow one master, send Delay_Req, report the offset |
| `"ptpDomain":0..127` | domain, default 0 |
| `"ptpPriority1":0..255` | the priority1 in an Announce, default 128 |

The console has `ptp [off|master|slave]` and prints the counters with no
argument.

To check it from a Linux host on the same segment with linuxptp (`-2` because
the box speaks PTP over Ethernet, not UDP. Hardware stamps need a NIC with a
PHC):

```console
# ptp4l -2 -s -i eth0 -m             # slave only, watch the offset settle
# pmc -u -b 0 'GET CURRENT_DATA_SET' # ask that local ptp4l, over its socket
# phc_ctl /dev/ptp0 cmp              # NIC clock against CLOCK_REALTIME
```

`ptp4l` should select the box and report offsets of tens of nanoseconds with
hardware stamps. With chrony disciplining the host from the box over NTP, the
difference between the two is the NTP path's error.

Two-step only, because this MAC cannot insert a timestamp into a frame it is
sending. A Sync goes out with the two-step flag, and the Follow_Up behind it holds the
stamp the MAC returned for that Sync. Stamps are TAI. The counter
runs on UTC and every stamp has `currentUtcOffset` added, announced from the
receiver's leap offset. A host keeping UTC therefore measures 37 s, and `ptp4l`
applies the announced offset itself.

The Announce follows the reference: clockClass 6 while locked, 7 while locked
but over the dispersion gate, 52 otherwise, with accuracy and `timeSource` to
match. A box with no fix still announces, as free-running.

Four limits. There is no BMCA beyond a fixed master. One master on the LAN and
no takeover, no unicast negotiation, no authentication. Delay_Resp is sent to
the requester's MAC rather than multicast. A slave reports and does not steer
`CLOCK_REALTIME`. The receiver still owns the clock.

The PHC starts from the system clock and is rate-steered by the servo. Its phase
is walked onto the PPS edge with a rate bias (`phc_phase_ns`,
`phc_phase_filt_ns`, `phc_slew_ppb`). Only a phase past 1 ms is stepped
(`phc_steps`).

**Only the frames whose stamp is used ask for one**: the Sync, a slave's
Delay_Req, and NTP replies to clients that may be interleaved. Everything else goes out
with the descriptor's timestamp bit clear. A stamp written back into a
descriptor that the next frame already owns corrupted the ring. The bit is set
around those frames and cleared after, under a mutex. A stamp more than a second
from the counter is refused as somebody else's. A Sync that gets no stamp still
gets a Follow_Up, built from the counter read just before sending.

That mutex covers this file's stamped sends only. The bit is one driver-global
field. A frame another task transmits inside the set-and-clear window is stamped
too, and leaves a timestamp nobody reads.

**The transmit channel can still stop**, and the cause is not known. Every send
then fails with `ESP_ERR_NO_MEM` while the link is up. Eight failures inside two
seconds restart the MAC, at most every 30 s, which clears it. The log line
records the DMA status and descriptor pointer for diagnosis.

## Clock sources

`timeSource` decides, and only that source owns `CLOCK_REALTIME` at any instant.

`dhcp` takes an NTP server from DHCP option 42. `static` polls `ntpServer`. Both
use `NtpTime`, lwIP's SNTP client, which steps the clock, polling once a minute.
A sync is served for 15 minutes.

`gps` is the reference. `off` leaves the clock alone.

Until the upstream has answered, the responder says stratum 16. A `static` with
an empty `ntpServer` is the same as `off`.

`POST /ntp/sync` polls on demand and waits up to 5 s: `409` with no source,
`504` if the upstream is silent. With the receiver serving there is nothing to
poll and it reports the lock instead.

Switching to `dhcp` while a lease is already held cannot pick option 42 up until
the next DHCP bind. A reboot applies it at once.

### Fallback

`timeSource=auto` is the GPS path with an upstream behind it. After fifteen
seconds without a good pulse (holdover counts as not good), the SNTP client is
started against `ntpServer` or the lease's option-42 server.

The receiver keeps the clock, and keeps answering, until that client's first
sync. It stops steering at that moment. Its next edge cannot undo the client's
step. The upstream answers at stratum 3.

Going back needs twenty seconds of good pulse. The client is stopped first, then
the receiver steers again. While the upstream owns the clock the receiver keeps
measuring, visible at `/gps/info`.

Three limits:

- **Nothing to fall back to.** No `ntpServer` and no option 42 means the client
has nothing to poll. The board serves the receiver until the holdover expires
and stratum 16 after that.
- **A server pointing at this board.** An offset against ourselves is always
zero. The dotted quad is compared against the leased address and skipped. A name
that resolves back here is not caught.
- **It does not make the clock good.** A WAN path is milliseconds where the
receiver is microseconds. `gps_fallback`, `time_owner` and `fallback_age_s` at
`/healthz` are how a client tells.

## IPv6

IPv6 comes up beside IPv4, not instead of it: a link-local at every link-up, and
a global address by SLAAC from the router's advertisements. `esp_http_server`
binds `in6addr_any` and lwIP answers ICMPv6 and NDP by itself. Every endpoint
and a ping6 work the moment there is an address. No handler changes.

`/healthz` omits `ipv6_linklocal` and `ipv6_global` until each exists. The
link-local appears about a second after link-up, once Duplicate Address
Detection clears. The global one appears only after an advertisement. On a LAN
with no IPv6 router you get the link-local and nothing else.

```console
$ curl -g -s 'http://[2001:db8::20]/healthz' | head -c 60
$ curl -g -s 'http://[fe80::200:5eff:fe00:5301%25en0]/healthz' | head -c 60
$ ping6 -c 3 -I en0 fe80::200:5eff:fe00:5301
```

`curl` needs `-g`, because brackets are glob characters, and the zone spelled
`%25`. The link-local works only from its own segment.

Two things are deliberately not included. DHCPv6, because SLAAC covers a board
that wants one routable address. An IPv6 upstream for the clock, because lwIP's
SNTP client resolves A records only, and option 42 is an IPv4 list. `dhcp` and
`static` stay on IPv4. `ntpServer` stores an IPv6 literal but logs that it
cannot sync from it. The responder has no such limit and answers IPv6 clients.

IPv6 costs about 30 KB of the 1.7 MB slot, all of it lwIP.

## Updating over the network

`POST /firmware` with the raw app image as the body writes it into the inactive
slot and reboots into it:

```console
$ curl --data-binary @build/esp32p4_ntp.bin http://<box>/firmware
{"written":531328,"partition":"ota_0","rebooting":true}
```

Add `-H 'X-Auth-Token: <token>'` once a token is set. Without it the answer is
`401` and nothing is written.

`partition` is where the running image came from. `next_partition` is where the
next upload lands. Successive updates alternate, which is the quickest proof one
happened. `GET /firmware` also reports `confirmed`, and `false` right after a
write means the image is still `PENDING_VERIFY`.

What checks it:

- **Payload.** A body whose magic byte is not an app image is rejected by the
first write. The whole thing is verified at the end: chip id, checksum, segment
hashes. Both answer `400`, and a rejected body leaves the slot
untouched. A `Content-Length` that does not fit is `413`.
- **Identity.** The image's own description is read back after it verifies. A
different `project_name` is refused with `400`, so another ESP32-P4 project's
app cannot be installed here. A version older than the running one is also
refused, because that is a silent downgrade with no way back except another
upload. Add `?force=1` when the old image is the one you want.
- **Boot.** A new image is pending-verify, and is confirmed once it has been up
and reachable (link and address) for two minutes. If it crashes first, the next
reset returns to the previous slot. If it runs but stays unreachable for ten
minutes, it rolls itself back. While an image is unconfirmed the endpoint
answers `409`.
- **Trust.** The token, when one is set. `POST /firmware` is a write like any
other. A box with a token refuses an upload that does not present it. Without
one, anything on the LAN can install firmware.
- **Signature.** A token is not a signature. An upload with the token is
trusted as far as the image verifies, and no further.

`"ota": false` at `GET /firmware` means the flashed partition table has no
second slot. `POST /firmware` then answers `500` and updating needs the cable.

## Style gates

Three scripts hold the prose in this repo to the rules in `docs/style.md`.
`tools/doc_check.py` reads the docs. `tools/ui_check.py` reads the strings the
pages show, at tighter limits, because a cell is a label and a note is one line.
`tools/comment_check.py` reads the comments in the source. `tools/glyph_check.py`
fails on the em dash in any tracked file. All four take
`--strict` and exit 1 when anything is over a limit.

```console
$ ./tools/doc_check.py --strict
$ ./tools/ui_check.py --strict
$ ./tools/comment_check.py --strict
$ ./tools/glyph_check.py --strict
$ git config core.hooksPath .githooks   # run all four on every commit
```

## Viewer

`viewer/` is a local page for the box: sky plot, receiver health, signal, and
long-term charts read from the box's own JSON. It also polls the client table
and shows live query origins, ASN and reverse DNS. One process polls on a timer
and every tab reads the same snapshot. Opening tabs does not change the load on
the box. See `viewer/README.md`.

The dedicated `/clients` page shows client usage over time. It has queries per
bucket, active and distinct clients, top clients and top ASNs, and the full
hot-table mirror. The viewer mirrors all 8,000 table rows, not only the 40 shown on
the main page, and persists the mirror in its SQLite file. `/api/clients` and
`/api/hot-table` return the full mirror with `epoch`, `seq` and its age.

The live client table on both pages shows the poll exponent range, a rolling
15-minute queries-per-minute rate and behaviour flags. Flags mark KoD, rate
limiting, malformed, failed and control requests. They also mark sustained fast
polling and bursty minutes. Rows unseen for 300 seconds are faded and sorted
below active rows. Their stale per-minute counter is treated as zero.

A malformed row on the `/clients` page shows a detail block built from each
pull. It lists the reason split, the (version, mode) pairs seen and the last
rejected packet's length and leading bytes. The block is rebuilt on every poll
with the rest of the row, so it never outlives the data the viewer pulled. The
board's malformed count is lifetime. The viewer flags malformed and lights the
detail block only while recent usage bins show malformed traffic. A
lifetime-only row is muted.

The history lives in the viewer's SQLite file, not on the board. The board still
keeps only its bounded RAM table and change queue. Its queue is bounded to
1,000 events, so a consumer that falls far behind sees a gap and resyncs from
the live table. The viewer records summary samples every 30 seconds and
per-source deltas in 5-minute bins.

Where it runs as a service, `viewer/update.sh` and the units in
`viewer/systemd/` keep it on the tip of `main`. A timer pulls every 15 minutes
and restarts the viewer only when the checkout moved. Without it the copy serving the page
sat six commits behind for two weeks. A bug was fixed and stayed on the screen
it was fixed for.

![the live sky view: sky plot, satellites, stability and long-term charts](viewer/preview-top.png)

Long-term offset, lag and servo rate, with span buttons from 5 min to 30 d:

![long-term charts](viewer/long-term.png)

Health: fix, clock, PPS age, uptime, heap and the counter summary:

![the health panel](viewer/health.png)

The full page also carries hardware stamps, the Ethernet link and the receiver/servo detail:

![the full viewer page](viewer/preview.png)

The `/clients` page tracks usage over time, per bucket and per client:

![the clients page: summary, charts, top clients, networks, bad actors and the hot table](viewer/clients.png)

## Troubleshooting

- **`phy: MDIO read failed`, or no `MDIO addr N` line.** SMI pins wrong, or the
PHY held in reset. Addr 1 answers with `0x0243xxxx`. Anything else is wiring,
not lwIP.
- **PHY ID prints but `link=0` forever.** No link partner. Check the cable and
the switch port LED.
- **Link up but no lease.** The DHCP server is not on that L2 segment. Fill in
`ipMode`, `ipAddress` and `ipGateway` for a static address instead.
- **No serial output at all.** `CONFIG_ESP_CONSOLE_UART_DEFAULT` must be set.
  The
P4's native USB-Serial/JTAG pins are not on this connector.
- **`Resource busy` on the port.** A leftover `idf.py monitor` still owns the
node. `lsof /dev/cu.usbmodem*` and kill it.
- **Nothing on port 80 but ping works.** The server starts on the first
`IP_EVENT_ETH_GOT_IP`. Wait for the lease. `httpd_start` failing means the port
is already bound.
- **`/config` returns defaults after a reboot.** The NVS write failed. Look for
`settings: failed to persist config`.
- **`time_set` stays false.** Nothing set the clock. In `dhcp` mode look for
`no NTP server in the lease (option 42)`. Plenty of DHCP servers send none, and
then `timeSource=static` with an explicit `ntpServer` is the fix. If a poll goes
out and nothing comes back, `/ntp/sync` answers 504.
- **A client says `Server not synchronized`.** The clock is not locked and the
responder says `li=3 stratum=16`. Check `ntp_synced`, `last_sync` and
`gps_pps_age_ms`.
- **Stratum 16 some minutes into a GPS outage.** The dispersion gate or the
holdover window ending. If `gps_pps_suppressed_s` is present someone armed
`/gps/pps`, and zero stands the edges back up.
- **`rate_n` climbs but `rate_ppm` stays 0.** The fit needs 60 anchors. That
is a boot under a minute old. If `rate_n` sits still, read the anchor counters
below to see which step is losing the samples, and the holdover will stay at
three seconds.
- **`gps_stream_age_ms` climbs and `gps_stream_stalled` is 1.** Nothing has come
out of the receiver's UART. `fix` and `satellites` still read their last values,
so they say the box is fine. The poll task re-programs the module after ten
seconds of silence, up to ten times, and counts each attempt in
`gps_stream_recoveries`. If the age climbs and that count does not, the GPS
task itself has stopped. `status_seq` stops advancing with it, and no watchdog
inside that task can see it.
- **`gps_task_silent_s` climbs.** The GPS task's loop has stopped. The serving
task watches its heartbeat. Thirty seconds logs the event and the task list.
Two minutes restarts the box, because nothing outside that task can unblock
it.
`fix` and `satellites` keep their last values throughout, so this number is
the only one that moves.
- **`gps_anchor_calls` climbs but `gps_anchor_pushed` does not.** The rate
window cannot fill and the box will never claim stratum 1. `gps_anchor_stale`
counts edges older than the 900 ms pairing window. `gps_anchor_no_pulse`
counts frames that arrived with no new pulse to pair with.
`gps_anchor_gap_refused` counts edges refused by the spacing and continuity
gates, usually the second after a missed pulse.

`gps_rate_resets` with `gps_rate_reset_reason` says why the window was
emptied. 1 is edges refused, 2 is no reference for three seconds, 3 is a
reference that jumped 100 ms, 4 is a clock step. `anchor()` logs the same
breakdown once every 300 edges while the push count is not moving.
- **Zero satellites with a fix, `agc` pegged, `cn0_max` 0.** An open or
  unpowered
feed, not a configuration fault. Check `V_ANT` on pin 1 and the connector.
- **`RATE` kiss-o'-death replies.** The client is asking faster than one per 2 s
after its burst. `sntp` sends five queries. A tight loop gets there. Wait
between runs, or use `tools/ntp_test.py`.
- **`ntp_refid` is a number for a hostname upstream.** That is the FNV-1a of the
name. Use a literal address to see it there.
- **`serve_ntp` is false with `serveNtp` on.** The boot log has the reason.
`bind udp/123: errno 98` means something else owns the port, and `cannot start
the responder task` means heap. HTTP keeps answering either way.
- **`ping6` to the link-local works but the global is unreachable.** No Router
Advertisement. SLAAC had nothing to build from. `ndp -rn` shows whether the
segment is advertised at all.
- **`POST /firmware` answers `500`.** The board is on the old single-app table
(`"ota": false`). Flash once over USB.
- **An update does not take and the box comes back on the other slot.** That is
the rollback. `OTA image confirmed` absent means the new image died, or stayed
unreachable, before it was confirmed. The console says why.
- **Every write answers `401`.** A token is set. `GET /auth` says how long it
  is,
and you send it as `X-Auth-Token`. If it is lost, `token clear` on the console
is the only way in, by design rather than by omission.
- **The box rebooted by itself and the log that would say why is gone.** It is
not. `GET /coredump`, or `idf.py coredump-info` with the matching ELF, reads the
reason out of flash, and `GET /logs` has the lines before the panic.
- **The first build fails fetching `cjson`.** The registry is unreachable. Build
once with network.

## Layout

| Path | Contents |
|---|---|
| **`main/app/`** | **start-up, configuration and the console** |
| `main.cpp` | boot order only: NVS, settings, the log ring, the GPS, the clock, then the link |
| `settings.{cpp,h}` | `Settings`: the stored keys and their defaults |
| `config_apply.{cpp,h}` | the sequence that runs after a setting changes: hostname, address, time source |
| `console.{cpp,h}` | the serial console and its commands |
| `logring.{cpp,h}` | the 8 KB log ring in RAM, installed as the `esp_log` hook |
| `cores.h` | which core is kept for the PPS interrupt and which runs everything else |
| `text.h` | formatting and parsing without a format string |
| **`main/gps/`** | **the receiver and the clock built on it** |
| `gps_time.h` | the `GpsTime` class: everything below is its implementation |
| `gps_internal.h` | the wiring (`kTxPin`, `kRxPin`, `kPpsPin`), windows and limits the parts share |
| `gps_time.cpp` | UART1 and the PPS interrupt, start-up, the request setters |
| `gps_poll.cpp` | the task loop's steps, one function each, in the order `task()` calls them |
| `time_mode.h` | which CFG-TMODE2 the survey command sends: the mode, the position, the limits |
| `pps_latency.{cpp,h}` | how long the edge waited for its interrupt, captured in hardware |
| `floor_persist.h` | when a measured floor may replace the one in NVS |
| `fixpos.h` | the position hold as NVS keeps it: the record in, the position and accuracy out |
| `isqrt.h` | integer square root, for the mm² variances a receiver reports |
| `gps_receiver.cpp` | configuring the module: the burst, the baud scan, time mode and position hold, send-and-wait |
| `gps_frames.cpp` | one handler per UBX message |
| `edge_policy.h` | which edges are the next second, an outlier or a spike |
| `lock_gate.h` | the lock's gates, the order they are asked in, the hold on a NAV-PVT's facts |
| `gps_servo.cpp` | the anchor, the rate fit, the served time, the uncertainty budget, the slew |
| `phcslew.h` | the counter's phase: a low-passed reading, a rate bias instead of a step, and where a step is still right |
| `gps_status.cpp` | the lock decision, `status()`, the reply facts, the `TimeRef` adapter |
| `gps_bridge.cpp` | the u-center bridge on tcp/3333 |
| `leap.h` | the leap path: NAV-TIMELS fields, RFC 5905's minute, the reply's indicator |
| `ubx.{cpp,h}` | UBX framing: byte state machine, checksum and length gates |
| **`main/clock/`** | **who owns the clock** |
| `time_ref.h` | what the responder may claim, and the interface both sources implement |
| `clock_source.{cpp,h}` | which reference owns the clock, and the hand-over between them |
| `ntp_time.{cpp,h}` | upstream SNTP client |
| **`main/ntp/`** | **serving NTP** |
| `ntp_server.{cpp,h}` | the UDP/123 responder, reply builder, rate limiter, interleaved mode |
| `client_table.h` | bounded hot client table, HLL distinct estimate, live reads and sequenced change queue |
| `ntp_control.{cpp,h}` | the mode 6 control queries |
| `tx_lag.{cpp,h}` | the `sendto()` transmit delay, for replies without a hardware stamp |
| `serve_path.{cpp,h}` | the dispersion term measured from clients' timestamps |
| **`main/ptp/`** | **the 1588 counter and PTP** |
| `ptp.{cpp,h}` | the 1588 counter, hardware stamps, raw-frame transmit, the two-step master and the slave |
| **`main/net/`** | **the link and addressing** |
| `eth_link.{cpp,h}` | EMAC + PHY bring-up, pin map, PHY diagnostics, event handlers, netif, web server and responder start, OTA confirmation |
| `net_addr.{cpp,h}` | IPv4 literal parsing and validation |
| `net_state.{cpp,h}` | read-only link and address accessors |
| `net_log.{cpp,h}` | the UDP log sink |
| **`main/http/`** | **the HTTP surface** |
| `web_server.{cpp,h}` | the HTTP handlers, the route table with each route's access, `/metrics`, `/logs`, `/coredump` |
| `auth.{cpp,h}` | `ApiAuth`: the token, in its own NVS namespace |
| **elsewhere** | |
| `partitions.csv` | IDF's `two_ota_large` plus a 128 KB `coredump` partition |
| `test/run.sh` | host tests: each `*_test.cpp` compiles the firmware's own headers, no board needed |
| `test/fuzz/` | host ASan/UBSan fuzz harnesses for the network-facing parsers, run with `test/fuzz/run.sh` |
| `tools/ntp_test.py` | wire-level probe: silence cases, origin echo, IPv6, the rate limiter |
| `tools/ubx.py`, `tools/ubx_test.py` | host twin of the decoder, and its tests |
| `tools/serial_cap.py` | console capture that does not reset the board |
| `viewer/` | the local page |

The HTTP and settings machinery (`webserver`, `jsonwrapper`,
`nvsstoragemanager`, `settingsbase`) are mianesp components, not local copies.
`docs/` holds the UBX notes, the board's vendor page, a chrony client example,
the metrology plan and [docs/style.md](docs/style.md), which is how these docs
are written.

## Open items

- The fixed part of the PPS interrupt latency, about 5.8 µs, is not calibrated
out. The fit absorbs it. It does not move the served time. It is still a link in
the chain with no value of its own.
- Nothing independent measures the output yet. Every stability figure here is
either the servo's own residual or an NTP client's offset. The uncertainties are
bounds rather than a budget. `docs/metrology-plan.md` is the plan for a second
receiver into a time-interval counter and a published TDEV curve.
- LI has only ever been 0 here. The next leap second is the test.

`docs/metrology-plan.md` has the acceptance plan and the ladder each claim has
to clear. It also says what an uncertainty budget would need to contain before
the dispersion figures above could be called one.

## Licence

MIT. See `LICENSE`.
