#!/usr/bin/env python3
"""Load the NTP responder from several source addresses.

The server's rate limiter is per source address, so one socket is capped.
One UDP socket is bound to each source address and the request rotates
through them. The addresses must already be assigned to the interface, for
example:

    for i in $(seq 200 215); do ip addr add 131.84.1.$i/32 dev eth0; done
    tools/ntp_load.py --rate 5000 --seconds 5

IPv6 needs a target address and an IPv6 first source:

    tools/ntp_load.py --ipv6 --target fd00:99::82f1:b2ff:fedb:e228 \
        --first-source fd00:99::200 --rate 10000 --seconds 5

The tool reports the sent/received counts and the board's /healthz counter
differences. It does not change the server.
"""
import argparse
import json
import select
import socket
import threading
import time
import urllib.request

REQ = bytes([0x23]) + bytes(47)


def health(board, timeout):
    with urllib.request.urlopen(f"http://{board}/healthz", timeout=timeout) as response:
        return json.load(response)


def make_sockets(addresses, family):
    socks = []
    for address in addresses:
        sock = socket.socket(family, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 * 1024 * 1024)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1024 * 1024)
        sock.bind((address, 0))
        sock.setblocking(False)
        socks.append(sock)
    return socks


def run(board, target, addresses, rate, seconds, family):
    socks = make_sockets(addresses, family)
    stop = threading.Event()
    mon_stop = threading.Event()
    received = [0]
    http_ok = [0]
    http_fail = [0]
    http_max = [0.0]
    min_stratum = [999]
    max_silent = [0.0]

    def receive():
        while not stop.is_set():
            ready, _, _ = select.select(socks, [], [], 0.05)
            for sock in ready:
                while True:
                    try:
                        sock.recvfrom(2048)
                    except (BlockingIOError, OSError):
                        break
                    received[0] += 1

    def monitor():
        while not mon_stop.is_set():
            started = time.monotonic()
            try:
                doc = health(board, 0.5)
                http_ok[0] += 1
                http_max[0] = max(http_max[0], time.monotonic() - started)
                stratum = doc.get("ntp_stratum")
                if isinstance(stratum, (int, float)):
                    min_stratum[0] = min(min_stratum[0], stratum)
                silent = doc.get("gps_task_silent_s")
                if isinstance(silent, (int, float)):
                    max_silent[0] = max(max_silent[0], silent)
            except Exception:
                http_fail[0] += 1
            time.sleep(0.25)

    rx_thread = threading.Thread(target=receive, daemon=True)
    mon_thread = threading.Thread(target=monitor, daemon=True)
    rx_thread.start()
    mon_thread.start()

    start = time.monotonic()
    end = start + seconds
    period = 1.0 / rate
    nxt = start
    sent = 0
    index = 0
    while True:
        now = time.monotonic()
        if now >= end:
            break
        wait = nxt - now
        if wait > 0:
            time.sleep(wait)
        now = time.monotonic()
        if now >= end:
            break
        try:
            socks[index % len(socks)].sendto(REQ, (target, 123))
            sent += 1
        except OSError:
            pass
        index += 1
        nxt += period
        if nxt < now - period * 4:
            nxt = now

    duration = time.monotonic() - start
    time.sleep(0.5)
    mon_stop.set()
    stop.set()
    mon_thread.join(timeout=1.0)
    rx_thread.join(timeout=1.0)
    ready, _, _ = select.select(socks, [], [], 0)
    for sock in ready:
        while True:
            try:
                sock.recvfrom(2048)
            except (BlockingIOError, OSError):
                break
            received[0] += 1
    for sock in socks:
        sock.close()
    return {
        "sent": sent,
        "recv": received[0],
        "duration": round(duration, 3),
        "sent_rate": round(sent / duration, 1),
        "recv_rate": round(received[0] / duration, 1),
        "http_ok": http_ok[0],
        "http_fail": http_fail[0],
        "http_max_s": round(http_max[0], 3),
        "min_stratum_during": min_stratum[0],
        "max_task_silent_during": max_silent[0],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", default="10.99.0.2", help="HTTP health host")
    parser.add_argument("--target", default=None, help="NTP target; defaults to --board")
    parser.add_argument("--rate", type=int, default=5000, help="requests per second")
    parser.add_argument("--seconds", type=float, default=2.0)
    parser.add_argument("--first-source", default="131.84.1.200")
    parser.add_argument("--sources", type=int, default=16)
    parser.add_argument("--ipv6", action="store_true")
    parser.add_argument("--no-health", action="store_true")
    args = parser.parse_args()
    target = args.target or args.board

    if args.ipv6:
        prefix, last = args.first_source.rsplit(":", 1)
        first = int(last, 16)
        addresses = [f"{prefix}:{first + i:x}" for i in range(args.sources)]
        family = socket.AF_INET6
    else:
        prefix, last = args.first_source.rsplit(".", 1)
        first = int(last)
        addresses = [f"{prefix}.{first + i}" for i in range(args.sources)]
        family = socket.AF_INET

    before = health(args.board, 2) if not args.no_health else {}
    time.sleep(0.2)
    result = run(args.board, target, addresses, args.rate, args.seconds, family)
    time.sleep(0.4)
    after = health(args.board, 2) if not args.no_health else {}

    def delta(name):
        old, new = before.get(name), after.get(name)
        if isinstance(old, (int, float)) and isinstance(new, (int, float)):
            return round(new - old, 3)
        return None

    for name in (
        "ntp_requests",
        "ntp_answered",
        "ntp_limited",
        "ntp_dropped",
        "ntp_kod",
        "hw_rx_stamps",
        "ntp_fast_drops",
        "ntp_fast_pushed",
        "ntp_fast_popped",
        "ntp_stratum",
        "gps_task_silent_s",
    ):
        result[name] = delta(name)
    result["ntp_fast_depth_after"] = after.get("ntp_fast_depth")
    result["ntp_fast_max_depth_after"] = after.get("ntp_fast_max_depth")
    result["ntp_fast_on"] = after.get("ntp_fast_on")
    print(json.dumps(result, sort_keys=True))


if __name__ == "__main__":
    main()
