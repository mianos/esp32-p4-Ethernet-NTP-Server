# esp32p4-ntp sky view

A local page for the P4 timing box: satellite sky plot, receiver health, signal
and framing counters, and long-term charts. It reads the box's own JSON and draws
it; it does not configure anything.

![the full page: sky plot, satellite table, stability, long-term charts, health and receiver](preview.png)

The top of the page against a live box:

![the top of the page: sky plot, satellites and stability](preview-top.png)

Long-term offset, rate and phase charts (24 h):

![long-term charts over 24 hours](long-term.png)

Health, signal and antenna, and the NTP responder:

![health, signal and antenna, and the NTP responder](health.png)

Receiver, servo and sparkline detail:

![receiver and servo detail](receiver.png)

It lives here rather than in its own repository because it reads this firmware's
JSON: a field renamed in `web_server.cpp` breaks it.

    ./setup.sh          # once
    ./run.sh            # http://127.0.0.1:8765/

`BOX_HOST` points it at another box; see [Environment](#environment).

## Running as a service

Where it serves a page for other people, run it from a checkout that keeps
itself current. `update.sh` pulls `--ff-only` and restarts the viewer only when
HEAD moved, and `systemd/` carries the oneshot unit and the 15-minute timer that
runs it:

    install -m644 systemd/ntp-status-update.* /etc/systemd/system/
    systemctl daemon-reload
    systemctl enable --now ntp-status-update.timer

The checkout then follows `main` on its own. Without that it drifts: the copy
serving the box's status page once sat six commits behind, so a fixed bug stayed
on the screen it was fixed for, and nothing said so.

## Why a server and not a page that fetches the box directly

The box's httpd has a single worker, so a browser hitting it per tab means the
poll rate depends on how many tabs are open and the plot changes shape with load.
Here one process polls on a fixed timer and every tab reads the same snapshot, so
the cost against the box is constant.

The last good answer is kept and its age shown when a poll fails, so a dropped
poll dims a label instead of blanking the page.
