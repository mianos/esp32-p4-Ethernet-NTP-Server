#!/usr/bin/env python3
"""Overlapping Allan deviation from the viewer's sample log.

Feed it samples.db and it prints sigma_y(tau): the loop's frequency stability,
or with --phase the phase stability, over the octaves it can actually resolve.

Why frequency by default. The phase here is stamped on a 1 us timer, which is
289 ppb of noise at 1 s on its own, so phase below a minute is a picture of the
timer. rate_ppm is the servo's own estimate, already averaged over the 300 s
fit, and is the only quantity that carries the oscillator rather than the
stamp.

Gaps are dropped, not bridged. A failed poll is not a clock that did not move,
and interpolating across an outage invents stability at the longest tau -- the
exact place nobody can check by eye.

  ./adev.py --db samples.db --max-tau 86400
  ./adev.py --db samples.db --phase --max-tau 600
"""

from __future__ import annotations

import argparse
import math
import sqlite3
import statistics
import sys

# Below this the rate series is reporting its own smoothing: the box fits over
# 300 s and kRateMinSamples is 60, so tau under the window is not a measurement
# of the oscillator.
FIT_WINDOW_S = 300.0


def load(path: str, field: str) -> list[tuple[float, float]]:
    return load_keyed(path, field)[0]


def load_keyed(path: str, field: str) -> tuple[list[tuple[float, float]], list]:
    """The rows, and the boot each of them came from.

    A boot is a different clock. The servo refits its rate from scratch, the
    counter is re-anchored on the first edge, and the seconds either side of the
    boundary are not the frequency difference of any oscillator -- they are the
    difference between two clocks. A window that straddles one has been quoting
    that discontinuity as noise, which is why the seven-day deviation used to
    read a thousand times worse at one second than the same day did on its own.
    """
    db = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    # epoch is the device's own second and kind 0 is a measurement; a gap row
    # has no offset and is there to break the run.
    columns = {row[1] for row in db.execute("PRAGMA table_info(samples)")}
    select = f"epoch, {field}" + (", boot" if "boot" in columns else "")
    rows = db.execute(
        f"SELECT {select} FROM samples WHERE kind = 0 AND {field} IS NOT NULL"
        " ORDER BY epoch"
    ).fetchall()
    db.close()
    samples = [(float(row[0]), float(row[1])) for row in rows]
    keys = [row[2] if len(row) > 2 else None for row in rows]
    return samples, keys


def sample_interval(samples: list[tuple[float, float]]) -> float:
    """Median gap between samples, and zero when there is only one."""
    steps = [b[0] - a[0] for a, b in zip(samples, samples[1:]) if b[0] > a[0]]
    return statistics.median(steps) if steps else 0.0


def runs(samples: list[tuple[float, float]], keys: list | None = None) -> list[list[float]]:
    """Split into stretches with no gap, no interval out of family, and no boot change.

    keys runs parallel to samples; a change of boot ends the run at the boundary
    instead of letting one window span it.
    """
    if len(samples) < 3:
        return []
    nominal = sample_interval(samples)
    out: list[list[float]] = [[samples[0][1]]]
    for i, ((t0, _), (t1, v)) in enumerate(zip(samples, samples[1:])):
        if keys is not None and keys[i + 1] != keys[i]:
            out.append([v])
        elif nominal * 0.5 <= (t1 - t0) <= nominal * 2.0:
            out[-1].append(v)
        else:
            out.append([v])
    return [r for r in out if len(r) >= 2]


def means(values: list[float], m: int) -> list[float]:
    """Sliding m-point means in one pass.

    Slicing each window is O(n*m), which is fine for a minute of samples and
    not for a week: at a 2 s sample and a day of data the largest averaging
    factor is tens of thousands of points.
    """
    total = sum(values[:m])
    out = [total / m]
    for i in range(m, len(values)):
        total += values[i] - values[i - m]
        out.append(total / m)
    return out


def adev_freq(run: list[float], m: int) -> list[float]:
    """Squared second differences of m-sample means, the ADEV numerator."""
    if len(run) < m + 1:
        return []
    averaged = means(run, m)
    return [(b - a) ** 2 for a, b in zip(averaged, averaged[1:])]


def adev_phase(run: list[float], m: int) -> list[float]:
    """Second differences of the phase, m samples apart."""
    if len(run) < 2 * m + 1:
        return []
    return [(run[i + 2 * m] - 2.0 * run[i + m] + run[i]) ** 2 for i in range(len(run) - 2 * m)]


def print_table(parts, tau0: float, scale: float, phase: bool,
                min_tau: float, max_tau: float) -> None:
    print(f"{'tau (s)':>10} {'pairs':>8} {'sigma_y':>12} {'+/- 95%':>10}  {'band':>10}")
    m = 1
    while True:
        tau = m * tau0
        if tau > max_tau:
            break
        if tau >= min_tau:
            nums: list[float] = []
            for run in parts:
                nums.extend(adev_phase(run, m) if phase else adev_freq(run, m))
            if nums:
                n = len(nums)
                # Phase ADEV divides the mean square by 2*tau^2; the frequency
                # form already carries its own 1/2 and the tau is inside the
                # means.
                var = (0.5 if not phase else 1.0 / (2.0 * tau * tau)) * statistics.fmean(nums)
                sigma = math.sqrt(var) * scale
                band = "quantised" if tau < 60.0 else "fit window" if tau < FIT_WINDOW_S else ""
                print(f"{tau:10.0f} {n:8d} {sigma:12.3g} {sigma / math.sqrt(n):10.3g}  {band:>10}")
        m *= 2


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--db", default="samples.db")
    ap.add_argument("--field", default=None, help="column to use (default rate_ppm)")
    ap.add_argument("--phase", action="store_true", help="phase ADEV of offset_us instead")
    ap.add_argument("--min-tau", type=float, default=1.0)
    ap.add_argument("--max-tau", type=float, default=86400.0)
    ap.add_argument("--boot", type=int, default=None, help="only this boot's rows")
    ap.add_argument("--by-boot", action="store_true",
                    help="one table per boot, instead of one pooled over all of them")
    args = ap.parse_args()

    field = args.field or ("offset_ns" if args.phase else "rate_ppm")
    # ppb for a frequency in ppm; seconds for a phase in nanoseconds. ADEV is a
    # fractional quantity in both cases, so the phase is divided by tau too.
    scale = 1e3 if field == "rate_ppm" else 1e-9

    try:
        samples, keys = load_keyed(args.db, field)
    except sqlite3.Error as exc:
        print(f"{args.db}: {exc}", file=sys.stderr)
        return 2
    if args.boot is not None:
        kept = [(sample, key) for sample, key in zip(samples, keys) if key == args.boot]
        samples = [sample for sample, _ in kept]
        keys = [key for _, key in kept]
    if not samples:
        print(f"{args.db}: no usable {field} rows", file=sys.stderr)
        return 1

    tau0 = statistics.median(
        [b[0] - a[0] for a, b in zip(samples, samples[1:]) if b[0] > a[0]] or [1.0]
    )
    boots = sorted({key for key in keys if key is not None})

    if args.phase:
        print("# phase ADEV: below ~60 s this is the 1 us stamp, not the clock")
    elif args.min_tau < FIT_WINDOW_S:
        print(f"# rate ADEV: tau under {FIT_WINDOW_S:.0f} s is the fit window, not the crystal")

    # Boots are named in the header either way: pooled across them is a
    # legitimate answer over one stretch of log, but only if the reader knows
    # how many clocks it is about.
    if not args.by_boot:
        parts = runs(samples, keys)
        if not parts:
            print("no run long enough to say anything", file=sys.stderr)
            return 1
        print(f"# {args.db}: {len(samples)} {field} samples, {tau0:.2f} s apart, "
              f"{len(parts)} run(s) over {len(boots)} boot(s)")
        print()
        print_table(parts, tau0, scale, args.phase, args.min_tau, args.max_tau)
        return 0

    for boot in boots:
        part = [sample for sample, key in zip(samples, keys) if key == boot]
        first = run_tau = None
        parts = runs(part, [key for key in keys if key == boot])
        if len(part) > 1:
            steps = [b[0] - a[0] for a, b in zip(part, part[1:]) if b[0] > a[0]]
            run_tau = statistics.median(steps) if steps else 0.0
            first, last = part[0][0], part[-1][0]
        span = "" if first is None else f", {(last - first) / 3600.0:.1f} h"
        print(f"# boot {boot}: {len(part)} samples{span}, {len(parts)} run(s)")
        if not parts:
            print("#   too short for a deviation")
            print()
            continue
        print_table(parts, run_tau or tau0, scale, args.phase, args.min_tau, args.max_tau)
        print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
