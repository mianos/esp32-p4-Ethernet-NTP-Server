# Cold-start test

On 2026-12-12 the box served stratum 3 for seven hours after a power cut. The
receiver had a fix and 17 satellites, PPS edges were arriving, and the rate fit
had never completed. Nothing on the box said why, because `anchor()` has three
early returns and two of them were silent.

This is the test that reproduces it. Run it after any change to the servo, the
receiver configuration, or the boot order.

## What it needs

- The board reachable on its address, with the API token.
- Serial access to the console, for the receiver reset.
- About twenty minutes, and permission to leave the box unlocked while it runs.

The box is not serving stratum 1 during the run. That is the point.

## Steps

1. Record the starting counters from `/healthz`: `gps_anchor_calls`,
   `gps_anchor_pushed`, `gps_anchor_stale`, `gps_rate_resets`.
2. Point the upstream at an address that will never answer, so the box boots
   with no reachable time source:

   ```
   POST /config {"timeSource":"auto","ntpServer":"10.99.0.6"}
   ```

   `.6` is inside the board's own /29 and nothing answers there. The gateway
   still works, so HTTP and the console stay reachable.

3. Put the receiver into a cold start, which clears its almanac and its stored
   position:

   ```
   console on
   gps reset cold
   console off
   ```

4. Reboot with `POST /reboot`.
5. Read `/healthz` every 15 seconds for ten minutes.
6. Restore the upstream and reboot again:

   ```
   POST /config {"timeSource":"auto","ntpServer":"162.159.200.1"}
   ```

## What to read

| Field | Meaning |
|---|---|
| `ntp_stratum` | 16 until the lock gate passes, then 1 |
| `time_owner` | `gps` when the receiver steers, `upstream` after a fallback |
| `gps_anchor_calls` | edges handed to `anchor()`, about one per second |
| `gps_anchor_pushed` | edges that reached the rate window |
| `gps_anchor_stale` | edges older than the 900 ms pairing window |
| `gps_rate_resets` | times the window was emptied, and the last reason |

A healthy boot has `calls` and `pushed` climbing together within about 1% and
`rate_resets` static after the first few seconds. The lock arrives at about 70
seconds.

If `calls` stops climbing, `anchor()` is not being called at all. That is the
receiver or the UART, not the servo. Check `msg_ubx` and `io_rx_bytes` in
`/gps/info`: they freeze when the stream stops. `last_edge_age_ms` keeps
climbing, because PPS is a separate pin.

If `calls` climbs and `pushed` does not, the servo is dropping the edges, and
`stale`, `dup_edge` or `untrusted` says which return is taken.

## Result, 2026-12-12

Two runs, same firmware (`v1.0.0-121-ga037298` plus the counters), same
unreachable upstream.

**Run A, receiver warm.** Rebooting the board does not power the receiver, so
it keeps its fix. Locked at 79 seconds. 592 calls, 586 pushed, 3 window resets
at boot, all reason 4. No fallback.

**Run B, receiver cold.** The cold start clears the almanac, so the receiver
has no time solution for the first 30 seconds. The box fell back to `handing`
and stayed there. The stream stopped at about 60 seconds:

```
t=61s  fix=5 sats=16  calls=45  pushed=41
t=511s fix=5 sats=16  calls=45  pushed=41   <- frozen for 8 minutes
```

`msg_ubx` and `io_rx_bytes` were frozen at the same time, while
`last_edge_age_ms` kept climbing: the receiver was still pulsing, but nothing
came out of its UART. A board reboot brought the stream back and the box locked
normally.

So the servo was never the cause. `anchor()` stops being called because the
UBX stream stops, and nothing in the firmware notices or recovers from that.
The stale `fix` and `sats` are the last values read before the stream died,
which is why the box looked healthy while it was deaf.

## What this test found

Run B does not reproduce a mute receiver. It reproduces a **hung GPS task**, and
the receiver is innocent:

```
status_seq          frozen at 49        <- publishStatus stopped
gps_stream_age_ms   climbing            <- computed live by the reader
msg_ubx             frozen at 9707
```

`vTaskList` shows the GPS task `Blocked`, not running and not spinning. It is
waiting on a mutex it already holds:

```
NtpTime::stopFallback()   MutexLock lock(m_switchLock);
                          stop();          <- stop() takes m_switchLock again
```

`m_switchLock` is `xSemaphoreCreateMutex()`, which is not recursive, so the
second take by the same task waits for ever. `stopFallback()` is reached from
`ClockSource::disengage()` on every handover from the upstream clock to the
GPS. On a cold start the network is usually up before the receiver has a time
solution. The upstream therefore takes the clock first, and the handover is
guaranteed.

That is the seven-hour outage. The box went deaf at the handover and kept
serving the upstream at stratum 3. Only a power cycle recovered it, because a
fresh boot with the receiver already settled never hands over.

`stopLocked()` is the fix, called with the lock already held. After it, the same
run:

```
t=55s   stratum=3   owner=upstream
t=67s   stratum=16  owner=gps       <- handover, task alive
t=127s  stratum=1   owner=gps
```

Two conclusions worth keeping:

- `fix` and `sats` cannot judge receiver health, because they freeze rather than
  fall when the task reading them stops.
- A watchdog inside the GPS task cannot detect a hung GPS task. The first one
  written was inside it, so it could only ever see a mute receiver. The
  supervisor is in the serving task: the GPS task beats, serving checks.

## Testing the supervisor

The GPS task beats once per loop pass, and the serving task judges it with
`watchdog::judge()`. Thirty seconds of silence logs the event and every task's
state, so the next hang documents itself. Two minutes restarts the box.

The pause hook stops the beat without blocking the task, which is the closest
thing to a hang that can be asked for on demand:

```
console on
gps pause 200
console off
```

Measured on 2026-12-12 with that command:

```
E (231902) watchdog: gps task silent for 30 s: its loop has stopped
E (231902) watchdog: task list at the hang:
...
uptime 320 s, silent 118 s     <- last reading before the restart
uptime   7 s                   <- the supervisor restarted the box
uptime  80 s, stratum 1        <- serving again
```

`gps_task_silent_s` on `/healthz` and `ntpbox_gps_task_silent_seconds` on
`/metrics` read the same number, so a monitor sees it without waiting for the
reboot.
