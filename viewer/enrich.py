"""Best-effort network-origin enrichment for the client table.

The box reports addresses and NTP behaviour only.  This module adds two
things the board cannot know: reverse DNS, and the announcing ASN / prefix /
country from Team Cymru's DNS service.  Both are cached per address and are
looked up asynchronously, so a slow lookup never delays a snapshot.  Lookups
are optional: without dnspython or without network access the raw addresses
and counts still work.
"""

from __future__ import annotations

import asyncio
import ipaddress
import os
import socket
import time
from dataclasses import dataclass
from typing import Any

try:
    import dns.asyncresolver
    import dns.exception
    import dns.resolver

    HAVE_DNS = True
except Exception:  # pragma: no cover - dependency is optional at runtime
    HAVE_DNS = False

SUCCESS_TTL_S = 6 * 3600.0
FAILURE_TTL_S = 10 * 60.0
# The board hot table holds up to 8000 clients (client_table::kSlots), and a
# public server can fill it. This cache must outsize the whole table. If it is
# smaller, valid entries are evicted to make room for new lookups and are then
# looked up again, so the network/ASN column flickers. Twice the table size by
# default, so the live set always fits with headroom.
MAX_CACHE = int(os.environ.get("ENRICH_CACHE", "16384"))
MAX_CONCURRENT = 8


def _txt(value: Any) -> str:
    strings = getattr(value, "strings", None)
    if strings:
        return b"".join(strings).decode("utf-8", "replace")
    return str(value).strip('"')


def _origin_name(ip: str) -> str:
    addr = ipaddress.ip_address(ip)
    if addr.version == 4:
        return ".".join(reversed(str(addr).split("."))) + ".origin.asn.cymru.com"
    nibbles = addr.exploded.replace(":", "")
    return ".".join(reversed(nibbles)) + ".origin6.asn.cymru.com"


@dataclass
class _Entry:
    at: float
    ok: bool
    asn: str | None = None
    prefix: str | None = None
    country: str | None = None
    registry: str | None = None
    as_name: str | None = None
    ptr: str | None = None


class Enricher:
    def __init__(self, enabled: bool = True, store: Any = None) -> None:
        self.enabled = enabled
        # Optional disk backing. Anything with put(ip, entry) and a load() will
        # do; the viewer passes one that writes to its own database.
        self.store = store
        self.cache: dict[str, _Entry] = {}
        self.pending: dict[str, asyncio.Task[None]] = {}
        self.sem = asyncio.Semaphore(MAX_CONCURRENT)

    def restore(self, rows: Any) -> int:
        """Put the previous run's answers back.

        A restart used to throw the cache away and go looking for every address
        again, which is the flicker the page shows while it refills. The rows
        carry the time they were asked, so missing() still applies the TTLs: an
        answer older than the success TTL is looked up again, as it should be.
        A row that does not parse is skipped rather than fatal.
        """
        count = 0
        for row in rows or []:
            try:
                self.cache[str(row["ip"])] = _Entry(
                    at=float(row["at"]),
                    ok=bool(row["ok"]),
                    asn=row.get("asn"),
                    prefix=row.get("prefix"),
                    country=row.get("country"),
                    registry=row.get("registry"),
                    as_name=row.get("as_name"),
                    ptr=row.get("ptr"),
                )
                count += 1
            except Exception:  # pragma: no cover - a bad row must not stop startup
                continue
        return count

    def get(self, ip: str) -> dict[str, Any] | None:
        entry = self.cache.get(ip)
        if entry is None:
            return None
        return {
            "asn": entry.asn,
            "prefix": entry.prefix,
            "country": entry.country,
            "registry": entry.registry,
            "as_name": entry.as_name,
            "ptr": entry.ptr,
            "ok": entry.ok,
        }

    def missing(self, ips: list[str]) -> list[str]:
        now = time.time()
        out = []
        for ip in ips:
            entry = self.cache.get(ip)
            if entry is None:
                out.append(ip)
                continue
            ttl = SUCCESS_TTL_S if entry.ok else FAILURE_TTL_S
            if now - entry.at > ttl:
                out.append(ip)
        return out

    def schedule(self, ips: list[str]) -> None:
        if not self.enabled:
            return
        for ip in self.missing(ips):
            if ip in self.pending:
                continue
            task = asyncio.create_task(self._lookup(ip))
            self.pending[ip] = task
            task.add_done_callback(lambda _t, key=ip: self.pending.pop(key, None))

    async def _lookup(self, ip: str) -> None:
        async with self.sem:
            asn = prefix = country = registry = as_name = ptr = None
            ok = False
            if HAVE_DNS:
                try:
                    origin = await self._query(_origin_name(ip))
                    fields = [part.strip() for part in origin.split("|")]
                    if len(fields) >= 3 and fields[0].isdigit():
                        asn = "AS" + fields[0]
                        prefix = fields[1] or None
                        country = fields[2] or None
                        registry = fields[3] if len(fields) > 3 else None
                        ok = True
                    if asn:
                        name = await self._query(f"AS{asn[2:]}.asn.cymru.com")
                        parts = [part.strip() for part in name.split("|")]
                        if len(parts) >= 5 and parts[-1]:
                            as_name = parts[-1]
                except Exception:
                    pass
            try:
                ptr = await asyncio.to_thread(socket.gethostbyaddr, ip)
                ptr = ptr[0] if ptr and ptr[0] else None
            except Exception:
                ptr = None
            entry = _Entry(
                at=time.time(),
                ok=bool(asn or ptr),
                asn=asn,
                prefix=prefix,
                country=country,
                registry=registry,
                as_name=as_name,
                ptr=ptr,
            )
            self.cache[ip] = entry
            if self.store is not None:
                # A failed write is not worth failing a lookup over. The cache
                # still works; it just will not outlive the next restart.
                try:
                    self.store.put(ip, entry)
                except Exception:
                    pass
            if len(self.cache) > MAX_CACHE:
                for key, _ in sorted(self.cache.items(), key=lambda item: item[1].at)[: MAX_CACHE // 4]:
                    self.cache.pop(key, None)

    @staticmethod
    async def _query(name: str) -> str:
        resolver = dns.asyncresolver.Resolver()
        resolver.timeout = 3.0
        resolver.lifetime = 4.0
        answer = await resolver.resolve(name, "TXT")
        for rdata in answer:
            text = _txt(rdata)
            if text:
                return text
        raise dns.exception.DNSException("empty TXT answer")
