#!/usr/bin/env python3
"""Probe the board's NTP rate limiter.

Sends client-mode NTPv4 requests from one or more source addresses at a fixed
per-source rate and reports how many replies came back, with the stratum of
each, so a KoD (stratum 2) can be told from a real answer.

Usage: limiter_probe.py RATE_SOURCES_persec [seconds]
  e.g. limiter_probe.py 10 8      one source, 10/s, 8 s
       limiter_probe.py 2 4x8     four sources, 2/s each
"""
import socket
import struct
import sys
import time

BOARD = ("fd00:99::82f1:b2ff:fedb:e228", 123)
SRC = "fd00:99::1266:6aff:fe9b:a82d"


def request():
    # LI=0 VN=4 mode=3, stratum etc zero, poll 10
    return b"\x23\x0a\x0a\x00" + b"\x00" * 44


def run(spec, seconds):
    if "x" in spec:
        rate_s, count = spec.split("x")
        rate, nsrc = float(rate_s), int(count)
    else:
        rate, nsrc = float(spec), 1
    socks = []
    for i in range(nsrc):
        s = socket.socket(socket.AF_INET6, socket.SOCK_DGRAM)
        s.settimeout(0.05)
        s.bind((SRC, 0))
        socks.append(s)
    sent = 0
    replies = []
    t_end = time.time() + seconds
    t_start = time.time()
    interval = nsrc / rate if rate > 0 else 1.0
    next_at = t_start
    pkt = request()
    while time.time() < t_end:
        now = time.time()
        if now >= next_at:
            for s in socks:
                try:
                    s.sendto(pkt, BOARD)
                    sent += 1
                except OSError:
                    pass
            next_at += interval
        for s in socks:
            try:
                while True:
                    d, a = s.recvfrom(2048)
                    if len(d) >= 48:
                        replies.append((d[0], d[1], d[24:28]))
            except (socket.timeout, OSError):
                pass
        time.sleep(0.005)
    wall = time.time() - t_start
    real = sum(1 for li_vn, strat, refid in replies if strat not in (0, 2) or refid != b"\x00\x00\x00\x00")
    kod = sum(1 for li_vn, strat, refid in replies if strat == 2)
    zero = sum(1 for li_vn, strat, refid in replies if strat == 0)
    print(f"rate={rate}/s x{nsrc} src, seconds={seconds:.1f}, wall={wall:.1f}")
    print(f"sent={sent} replies={len(replies)} real={real} kod(stratum2)={kod} stratum0={zero}")
    sample = replies[:6]
    for li_vn, strat, refid in sample:
        print(f"  reply: li_vn_mode=0x{li_vn:02x} stratum={strat} refid={refid.hex()}")


if __name__ == "__main__":
    spec = sys.argv[1] if len(sys.argv) > 1 else "10"
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
    run(spec, seconds)