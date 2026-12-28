# Plan: PTP, metrology, and a published quality surface

What comes after the servo that ships today, and what has to be true before any
of it can be claimed. The phases are ordered by what they buy, not by how
interesting they are.

## 0. Where it is

| | now |
|---|---|
| reference | u-blox LEA-M8T, `CFG-TP5` 1 Hz asserted, `TIM-TP` qErr applied, position surveyable |
| discipline | PPS edge (interrupt latency excess removed, floors kept in NVS once corroborated) → anchor + least-squares rate that commits at 60 anchors (`kRateMinSamples`), rate pushed into the PHC, PHC phase slewed onto the edge with a rate bias and stepped only beyond 1 ms |
| serving | NTPv4 stratum 1 from the PHC, root delay 0, dispersion about 22 µs at the edge and growing 1 µs per second of holdover, PTP two-step master |
| timestamps | **hardware** receive stamps. The transmit stamp in the packet is software, and the MAC-measured transmit stamp is kept for an interleaved client's next request |
| PPS jitter | TIE 25–72 ns rms over the fit window, 890 ns while the receiver re-settles |
| sky | 37 satellites with GPS+Galileo+GLONASS+QZSS, site scatter 26–30 m |
| holdover | anchor + measured rate, demoted by the 400 µs dispersion gate after about 6 min |

Two things keep this short of metrology. Nothing independent checks the output,
and the dispersion is a bound rather than a measured uncertainty budget.

## 1. The ladder

Metrology is a claim you can defend, so the claim is a ladder of tests.

| rung | claim | measured by | passes when |
|---|---|---|---|
| A | PTP master is synchronised to GNSS | PTP offset vs a known-good master | p95 < 500 ns over 1 h, quiet LAN |
| B | NTP is accurate to its stated dispersion | offset vs the same reference | p95 < 5 µs, dispersion honest |
| C | stability is known, not assumed | TDEV at 1 s … 10 000 s | published curve, TDEV(1 s) < 100 ns |
| D | holdover is bounded | drift after PPS loss, temperature logged | stated ppm/h, uncertainty growth published |
| E | the chain is traceable | cable delay, TP5 delay, antenna position, firmware revision | every term has a value and a source |

A to C are what PTP and hardware timestamps buy. D and E are what a consumer
timing module and a stray crystal cost. No amount of code fixes those two, so
the plan states them rather than promising them away.

## 2. Phase 0: a way to measure

Nothing above can be shown without an independent reference. That is about a
day's work and a second receiver.

- A second M8T on the same antenna splitter, its PPS into a time-interval
  counter or a scope against this board's PPS. The board then becomes
  measurable instead of merely asserted.
- `tools/tie.py` computes TIE, ADEV, TDEV and MDEV from the counter, and from
  the servo's own residuals as a cross-check. Publish the formula.
- Log a temperature with every stability point, from a DS18B20 or the P4's
  internal sensor. Without it the oscillator coefficient cannot be separated
  from sky.
- Version the log schema from the first sample.

Acceptance: an ADEV curve at two known temperatures, reproducible across two
sessions.

## 3. Phase 1: hardware timestamps (shipped)

The P4's EMAC has an IEEE 1588 unit and needs no driver patch.

| API | what it gives |
|---|---|
| `esp_eth_mac_ptp_enable(cfg)` | starts the PHC (fine update, chosen clock source) |
| `esp_eth_mac_get_ptp_time` / `set_ptp_time` | read and set the PHC |
| `esp_eth_mac_adj_ptp_freq(scale)` / `esp_eth_mac_adj_ptp_time(ppb)` | steer it, ppb granularity |
| `esp_eth_mac_enable_ts4all(true)` | RX hardware timestamp on every frame, delivered through `stack_input_info` as `eth_mac_time_t {s, ns}` |
| `esp_eth_transmit_ctrl_vargs(hdl, ts, …)` | TX hardware timestamp returned in an `eth_mac_time_t` |
| `esp_eth_mac_set_target_time` + `_cb` | comparator with an ISR callback |
| `esp_eth_mac_set_pps_out_gpio` / `set_pps_out_freq` | PPS output from the PHC |

The hook is `stack_input_info`. The lwIP glue uses the plain `stack_input`.

- A thin glue implements `stack_input_info`. It hands frames to
  `esp_netif_receive` and queues `(5-tuple, ts)` for PTP and
  `(src, sport, dport, ts)` for UDP/123, which makes `t2` and `t4` hardware.
- Transmit works the same way through `transmit_ctrl_vargs`, keeping `t1` and
  `t3`.
- The PPS interrupt reads the PHC instead of `esp_timer_get_time()`, so the
  pulse is stamped in the time base everything else uses.
- The software path stays as a fallback when the PHC is off, and the box
  reports which one it used.

Acceptance: a hardware `t2` differs from the software one by an amount that is
measured and reproducible, tens of µs and dominated by the scheduler. The PHC
stays within 1 µs of the anchor while PPS is present.

This one improves NTP for every client, which is why it comes before PTP.

## 4. Phase 2: PTP (shipped)

Raw 802.3 frames go through the MAC handle and bypass lwIP. Two-step only,
because one-step needs a transmit timestamp prediction the unit cannot make.

- Announce, Sync, Follow_Up, Delay_Req, Delay_Resp, and the management TLVs the
  monitoring side needs. Multicast `224.0.1.129` / `01:1B:19:00:00:00` by
  default, with an optional unicast allow-list.
- **Epoch and offset.** PTP counts TAI. `currentUtcOffset` comes from
  `NAV-TIMELS` and the flags follow the UTC-reasonable bit. Origin timestamps
  are the PHC's. Sending GPS time in a PTP header is the classic mistake, and it
  fails silently.
- **BMCA.** A fixed master with a low `priority1` is enough. `clockClass` comes
  from the lock state: 6 locked, 7 in holdover inside the window, 52 free-run.
  `clockAccuracy` is announced, and `timeSource` 0x20 (GNSS) only while actually
  locked.
- **Slave side too**, for the acceptance test above, and so a PTP-capable host
  can be the reference over the LAN.
- **Servo.** PPS is the truth and PTP is a check and a fallback. A peer must
  never steer through a PPS edge that is present.

Acceptance: `ptp4l -2 -m -s` on a Linux host on the same switch holds under
500 ns p95 for an hour. It survives a PPS pull for the first minute of holdover,
and a GPS-only client sees no regression.

Shipped as a two-step master and a slave, with hardware stamps and the announce
quality derived from the reference. A hardware-stamping host (igc NIC,
`ptp4l -2 -s`) held about 19 ns rms over a few minutes. The one-hour p95 and the
PPS-pull test have not been run. The MAC has an occasional transmit stall that a
watchdog clears.

## 5. Phase 3: one clock, stated properly

- Done: the PHC is the served clock for both NTP and PTP. It is rate-steered
  from the fit.
- Done: the counter's phase against the PPS edge is walked out with a rate
  bias of up to 20 ppm (`phcslew.h`). Only a phase beyond 1 ms is stepped.
- Done: the anchor stamp is the dedicated 40 MHz mono timer's own count at
  25 ns, not `esp_timer`'s whole microseconds. The fit residual is then the
  pulse and not the truncation: 48–72 ns rms against about 293 ns before
  (2026-11-23).
- Uncertainty becomes a published number: a base term (PPS quantisation from
  `qErr`, cable, position, PHY asymmetry) plus growth while unlocked. That is
  what `rootDispersion` should be.
- Holdover growth is estimated rather than a guessed constant.

Acceptance: with PPS present, dispersion is a believable tens of nanoseconds.
With PPS absent it grows at the measured rate, and stratum and `clockClass` drop
at the documented thresholds.

## 6. Phase 4: hygiene

The prerequisite is a locked position survey, because position error divides
into everything else. 26 m is about 87 ns along the line of sight, which makes
it the largest single term.

- Cable and antenna delay from a measured loopback or a known-length
  comparison, recorded with its source. Hundreds of ns, currently zero.
- Temperature coefficient in ppb/°C from Phase 0's two temperatures, published
  whether or not it is compensated.
- Antenna and feed inventory, mount and obstructions: the traceability parts
  that live outside the box.
- `docs/accuracy.md` with the budget table, every term carrying its value,
  source and date. Rung E is a document, not an endpoint.

Acceptance: the budget's RSS explains the measured TIE within a factor of two.
If it does not, the budget is wrong, and that is the finding.

## 7. Phase 5: the quality surface

Two endpoints, one schema, versioned, with the definitions beside them.

```
GET /metrics          Prometheus text, the same numbers for scrapers
GET /quality.json     one sample + the last 1440 at one a minute
GET /quality.csv      the same ring buffer as text, for a static build
```

A sample carries, in nanoseconds unless the name says otherwise:

- `offset_ns`, `tie_jitter_ns`, `dispersion_ns`
- `tdev_1s` to `tdev_10ks`, the stability curve
- `stratum`, `clock_class`, `holdover_age_s`, `tstamp_source`
- `sats_used`, `cn0_median`, `fix`, `pps_age_ms`
- `temp_c`, `fw_rev`, `survey_state`
- `ptp_offset_ns` and `ptp_peer`, when this box is a slave

- **Units in the names**, always nanoseconds.
- A composite score, if you want one, is defined in the README with its
  weights. Every input is published, so a change to the weights shows.
- The ring buffer is in RAM only, where 1440 × ~200 B fits.
- `/metrics` already ships in the web server. The quality endpoints below do not.
- Alert thresholds are data (`/quality/thresholds`), not compiled in.

Acceptance: a static page charts 24 h of TDEV and offset from the device alone,
and every axis label matches the schema's units.

## 8. Risks, and what is not worth doing

- IDF marks all of this experimental, and `required_accuracy_ns` and `clk_src`
  need real values from the schematic rather than defaults.
- **PHY asymmetry** in the IP101 is fixed and cannot be calibrated without
  measuring it. It may be a few hundred ns, and it lands directly in the PTP
  budget.
- The M8T is a consumer receiver under a poor sky. Sub-100 ns PTP is achievable
  because PPS is good even when C/N0 is not. A 10 ns lab claim is not.
- The P4 crystal is not an OCXO. Long holdover will be weak. Say so.
- Not worth doing:
  - one-step PTP
  - a full BMCA
  - a web UI on the device
  - saving configuration to the module's flash
  - any score before Phase 0 exists

## 9. Sequence

| phase | effort | depends on | value if it stalls here |
|---|---|---|---|
| 0 measure | ~1 day + a receiver | - | an honest stability curve |
| 1 hw stamps | 2–3 days | - | better NTP for every client |
| 2 PTP | 3–5 days | 1 | sub-µs to PTP clients |
| 3 one clock | 1–2 days | 1, 2 | dispersion that means something |
| 4 hygiene | 1 day + hardware | survey locked | a defensible budget |
| 5 surface | 1–2 days | anything to report | the website |

Start with Phase 1. It is the foundation for both branches and it improves what
already ships.
