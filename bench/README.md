# Bench

Load testing for the NTP fast path. ntpperf
([github.com/mlichvar/ntpperf](https://github.com/mlichvar/ntpperf)) builds
raw Ethernet frames and needs root plus libpcap, so it runs on the ptp1
container on mega. The board sits on the ntp0 segment behind mega.

## Layout

- `data/`: raw ntpperf output, one file per run
- `results/`: curated tables and observations, newest first
- `tools/run_bench.sh`: stepped rates, run from esp-builder
- `tools/limiter_probe.py`: per-source rate limiter check

## Requirements

- ntpperf built at `/root/ntpperf` on ptp1, with libpcap installed
- ptp1 `eth1` is on the board segment; frames are raw IPv4 to the board MAC
- `ntpTurbo=on` for flood tests. With turbo off the token-bucket limiter
  answers a flood with KoD and silence, and the numbers measure the limiter
- key auth from esp-builder to `root@10.99.0.1` (mega)

## Running

From esp-builder:

```
cd walocal/esp32p4-ntp/bench/tools
DURATION=20 ./run_bench.sh 5000 10000 20000
```

The script adds two routes, runs each rate, prints the board counters after
every step, and removes the routes on exit:

- mega: `ip route add 10.77.0.0/16 via 131.84.1.53 dev br0`
- ptp1: `ip route add blackhole 10.77.0.0/16`

## Notes

- Use fixed rates. A ramp (`-r A-B`) churns the client set at every step
  and misreports loss; one ramp step read 83% lost where a fixed run read
  0.1%.
- ntpperf runs until SIGINT. The script sends it with `timeout -s INT` and
  line-buffers the output so a killed run still leaves its file.
- Clients are `rate/10`, one source address each.
- Watch `ntp_fast_drops`, `ntp_fast_max_depth`, `gps_task_silent_s` and
  `gps_pps_spacing_dropped` in `/healthz` after every step.
- The responder profiling counters freeze under turbo by design. Reply
  times in the tables come from ntpperf's own timestamps.
- Turbo toggle, from mega or esp-builder, token required if one is set:

```
curl -X POST -H "X-Auth-Token: $T" -H "Content-Type: application/json" \
     -d '{"ntpTurbo":"on"}' http://10.99.0.2/config
```

## Tools

The repo's own `../tools/ntp_load.py` uses one UDP socket per source
address. Those addresses must be assigned to the interface first.
`--ipv6` runs the same test over IPv6.

`limiter_probe.py` sends client-mode NTPv4 from one or more source
addresses at a fixed rate and counts real replies versus KoD. It answers
"what does the limiter do to this source" without a flood. Run it on ptp1:

```
python3 /root/limiter_probe.py 10 8      # one source, 10/s, 8 s
python3 /root/limiter_probe.py 2x4 8     # four sources, 2/s each
```