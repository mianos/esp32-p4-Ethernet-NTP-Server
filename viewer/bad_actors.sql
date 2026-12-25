-- Bad actors from the viewer's own client history (SQLite).
--
--   sqlite3 /opt/box/viewer/samples.db < viewer/bad_actors.sql
--   curl 'http://127.0.0.1:8765/api/bad-actors'
--
-- The source is client_usage: 5-minute bins of per-source deltas the viewer
-- rolled out of the board's hot table. Nothing here reads the board, so the
-- answer is the viewer's history and not the bounded live table.
--
-- Tune the params CTE. Every threshold is a judgement call, not a fact:
--   span_s        window to look at, counted back from the newest bin
--   min_queries   a source below this is noise, never reported
--   qpm_floor     queries per minute that is faster than any sane client
--   over_run      how much faster than its own declared poll is overrunning
--   malformed_pct malformed share of a source's own queries that is suspicious
--   fault_pct     KOD, rate-limit and failed share of a source's own queries
--                 before they count as a fault rather than a one-off
--   burst_bin     queries in one 5-minute bin that reads as a burst
--
-- NTP version is deliberately not a reason. A client still speaking NTPv3 is
-- old, not abusive: it is answered in its own version and gets the same
-- stratum-1 reply as anything else. The v3 and v4 counts are reported as
-- columns so they can be read, not scored.
WITH params AS (
    SELECT (SELECT MAX(bin) FROM client_usage) AS now_bin,
           86400 /* span_s */ AS span_s,   -- /api/bad-actors?span=N replaces this literal
           300        AS bin_s,
           10         AS min_queries,
           4.0        AS qpm_floor,
           1.5        AS over_run,
           20.0       AS malformed_pct,
           5.0        AS fault_pct,
           40         AS burst_bin
),
-- 2**n without the math functions, which need SQLITE_ENABLE_MATH_FUNCTIONS.
-- NTP poll exponents above 17 are a 36-hour interval and mean nothing here.
pow2(n, seconds) AS (
    SELECT 0, 1      UNION ALL SELECT 1, 2     UNION ALL SELECT 2, 4
    UNION ALL SELECT 3, 8     UNION ALL SELECT 4, 16  UNION ALL SELECT 5, 32
    UNION ALL SELECT 6, 64    UNION ALL SELECT 7, 128 UNION ALL SELECT 8, 256
    UNION ALL SELECT 9, 512   UNION ALL SELECT 10, 1024
    UNION ALL SELECT 11, 2048 UNION ALL SELECT 12, 4096
    UNION ALL SELECT 13, 8192 UNION ALL SELECT 14, 16384
    UNION ALL SELECT 15, 32768 UNION ALL SELECT 16, 65536
    UNION ALL SELECT 17, 131072
),
per_ip AS (
    SELECT ip,
           MAX(family)    AS family,
           COUNT(*)       AS bins,
           SUM(queries)   AS queries,
           SUM(answered)  AS answered,
           SUM(malformed) AS malformed,
           SUM(kod)       AS kod,
           SUM(limited)   AS limited,
           SUM(failed)    AS failed,
           SUM(control)   AS control,
           SUM(v3)        AS v3,
           SUM(v4)        AS v4,
           MAX(queries)   AS peak_bin,
           MIN(bin)       AS first_bin,
           MAX(bin)       AS last_bin,
           -- MIN and MAX ignore NULL, so a bin that did not report a poll
           -- exponent is skipped rather than emptying the whole window.
           MIN(poll_last) AS poll_last,
           MIN(poll_min)  AS poll_min,
           MAX(poll_max)  AS poll_max,
           MAX(asn)       AS asn,
           MAX(as_name)   AS as_name,
           MAX(prefix)    AS prefix,
           MAX(country)   AS country,
           MAX(ptr)       AS ptr,
           MAX(last_t)    AS last_t
    FROM client_usage
    WHERE bin >= (SELECT now_bin - span_s FROM params)
    GROUP BY ip
),
rate AS (
    SELECT per_ip.*,
           (SELECT bin_s FROM params) AS bin_s,
           -- Bins are epoch seconds on the 300 s grid, so the span is the gap
           -- plus one bin, not the gap times the bin width.
           last_bin - first_bin + (SELECT bin_s FROM params) AS span_s,
           -- A NULL poll_min stays NULL through the scalar min(), so the clamp
           -- is explicit rather than relying on min() ignoring a NULL.
           CASE WHEN per_ip.poll_min IS NULL THEN NULL
                ELSE MIN(per_ip.poll_min, 17) END AS poll_clamped,
           p.seconds AS poll_declared_s
    FROM per_ip
    LEFT JOIN pow2 p
           ON p.n = CASE WHEN per_ip.poll_min IS NULL THEN NULL
                         ELSE MIN(per_ip.poll_min, 17) END
),
scored AS (
    SELECT rate.*,
           queries / NULLIF(span_s / 60.0, 0)          AS qpm,
           span_s * 1.0 / NULLIF(queries, 0)           AS interval_s,
           100.0 * malformed / NULLIF(queries, 0)      AS malformed_pct,
           poll_declared_s * 1.0 / NULLIF(span_s * 1.0 / NULLIF(queries, 0), 0)
                                                       AS over_run_x,
           CASE
               WHEN ip GLOB '10.*' OR ip GLOB '192.168.*'
                    OR ip GLOB '172.1[6-9].*' OR ip GLOB '172.2[0-9].*'
                    OR ip GLOB '172.3[01].*' OR ip GLOB '::1'
                    OR ip GLOB 'fd*' OR ip GLOB 'FD*'
                    OR ip GLOB 'fe80:*' OR ip GLOB 'FE80:*' THEN 'private'
               WHEN ip GLOB '*:*' THEN 'public6'
               ELSE 'public4'
           END AS scope
    FROM rate
),
tagged AS (
    SELECT scored.*,
           CASE
               WHEN interval_s IS NULL THEN NULL
               WHEN interval_s < 20 THEN 'under_20s'
               WHEN interval_s BETWEEN 20 AND 49 THEN 'under_50s'
               WHEN interval_s BETWEEN 50 AND 80 THEN 'about_60s'
               WHEN interval_s BETWEEN 81 AND 150 THEN 'about_2min'
               WHEN interval_s > 3600 THEN 'hourly_or_slower'
               ELSE NULL
           END AS poll_tag,
           -- Severity is one point per reason, so the worst source leads.
             (CASE WHEN queries >= (SELECT min_queries FROM params)
                        AND qpm > (SELECT qpm_floor FROM params) THEN 1 ELSE 0 END)
           + (CASE WHEN poll_declared_s IS NOT NULL AND interval_s IS NOT NULL
                        AND over_run_x > (SELECT over_run FROM params) THEN 1 ELSE 0 END)
           + (CASE WHEN queries >= (SELECT min_queries FROM params)
                        AND malformed_pct >= (SELECT malformed_pct FROM params)
                   THEN 1 ELSE 0 END)
           + (CASE WHEN kod >= (SELECT fault_pct FROM params) * queries / 100.0 THEN 1 ELSE 0 END)
           + (CASE WHEN limited >= (SELECT fault_pct FROM params) * queries / 100.0 THEN 1 ELSE 0 END)
           + (CASE WHEN failed >= (SELECT fault_pct FROM params) * queries / 100.0 THEN 1 ELSE 0 END)
           + (CASE WHEN control > 0 THEN 1 ELSE 0 END)
           + (CASE WHEN peak_bin >= (SELECT burst_bin FROM params) THEN 1 ELSE 0 END)
                                                       AS severity,
           TRIM(
                 ' ' || CASE WHEN queries >= (SELECT min_queries FROM params)
                                  AND qpm > (SELECT qpm_floor FROM params)
                             THEN 'faster_than_floor @ ' || printf('%.2f', qpm) || '/min'
                        ELSE '' END
             || ' ' || CASE WHEN poll_declared_s IS NOT NULL AND interval_s IS NOT NULL
                                 AND over_run_x > (SELECT over_run FROM params)
                            THEN 'overruns_own_poll x' || printf('%.1f', over_run_x)
                                 || ' (' || poll_declared_s || 's declared)'
                        ELSE '' END
             || ' ' || CASE WHEN queries >= (SELECT min_queries FROM params)
                                 AND malformed_pct >= (SELECT malformed_pct FROM params)
                            THEN 'malformed ' || printf('%.0f%%', malformed_pct)
                        ELSE '' END
             -- A fault has to be a share of the source's own traffic. One KOD
             -- in a thousand queries is a server saying no once, not a client
             -- misbehaving, and listing it makes a healthy source look bad.
             || ' ' || CASE WHEN kod >= (SELECT fault_pct FROM params) * queries / 100.0
                            THEN 'kod ' || kod || ' (' || printf('%.0f%%', 100.0 * kod / queries) || ')'
                       ELSE '' END
             || ' ' || CASE WHEN limited >= (SELECT fault_pct FROM params) * queries / 100.0
                            THEN 'limited ' || limited || ' (' || printf('%.0f%%', 100.0 * limited / queries) || ')'
                       ELSE '' END
             || ' ' || CASE WHEN failed >= (SELECT fault_pct FROM params) * queries / 100.0
                            THEN 'failed ' || failed || ' (' || printf('%.0f%%', 100.0 * failed / queries) || ')'
                       ELSE '' END
             || ' ' || CASE WHEN control > 0 THEN 'control ' || control ELSE '' END
             || ' ' || CASE WHEN peak_bin >= (SELECT burst_bin FROM params)
                            THEN 'burst ' || peak_bin || ' per bin' ELSE '' END
           ) AS reasons
    FROM scored
)
SELECT ip, scope, family, asn, as_name, country, ptr,
       reasons, severity, poll_tag,
       queries, answered, printf('%.2f', qpm) AS qpm,
       printf('%.1f', interval_s) AS interval_s,
       poll_declared_s, poll_last, poll_min, poll_max, printf('%.2f', over_run_x) AS over_run_x,
       bins, peak_bin, printf('%.1f', span_s / 3600.0) AS span_h,
       malformed, printf('%.1f', malformed_pct) AS malformed_pct,
       kod, limited, failed, control, v3, v4, printf('%d', last_t) AS last_t
FROM tagged
WHERE reasons <> ''
ORDER BY severity DESC, queries DESC
LIMIT 200;