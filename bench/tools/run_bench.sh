#!/usr/bin/env bash
# Stepped ntpperf benchmark against the board. Run from esp-builder.
#
# Usage:  DURATION=20 ./run_bench.sh 5000 10000 20000
#
# Adds the two test routes, runs each rate for DURATION seconds, prints the
# board counters after every step, and removes the routes on exit.
set -euo pipefail

BOARD=${BOARD:-10.99.0.2}
BOARD_MAC=${BOARD_MAC:-80:f1:b2:db:e2:28}
NET=${NET:-10.77.0.0/16}
DURATION=${DURATION:-20}
IFACE=${IFACE:-eth1}
MEGA=root@10.99.0.1
PTP1_ETH0=131.84.1.53

health() {
    curl -s -m 5 "http://$BOARD/healthz" | python3 -c '
import json, sys
d = json.load(sys.stdin)
keys = ("ntp_answered", "ntp_fast_drops", "ntp_fast_max_depth",
        "gps_task_silent_s", "gps_pps_spacing_dropped", "ntp_turbo")
print({k: d.get(k) for k in keys})'
}

cleanup() {
    ssh "$MEGA" "ip route del $NET via $PTP1_ETH0 dev br0" 2>/dev/null || true
    ssh "$MEGA" "incus exec ptp1 -- ip route del blackhole $NET" 2>/dev/null || true
}
trap cleanup EXIT

ssh "$MEGA" "ip route add $NET via $PTP1_ETH0 dev br0"
ssh "$MEGA" "incus exec ptp1 -- ip route add blackhole $NET"

echo "board before:"
health

for R in "$@"; do
    echo "== $R pps for ${DURATION}s"
    ssh "$MEGA" "incus exec ptp1 -- sh -c 'cd /root/ntpperf && \
        timeout -s INT $DURATION stdbuf -oL ./ntpperf -B -i $IFACE \
        -s $NET -d $BOARD -m $BOARD_MAC -r $R > bench-$R.txt 2>&1; \
        tail -3 bench-$R.txt'"
    echo "board after $R:"
    health
done