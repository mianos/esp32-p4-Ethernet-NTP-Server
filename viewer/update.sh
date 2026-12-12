#!/bin/sh
# Pull this checkout and restart the viewer when it moves.
#
# Run by ntp-status-update.timer every 15 minutes, and safe to run by hand.
# It exists because the container sat six commits behind for two weeks, which is
# how a fixed bug stayed on the screen it was fixed for.
set -eu

cd "$(dirname "$0")"

before=$(git rev-parse HEAD)
if ! git pull --ff-only --quiet; then
    # Offline, or the checkout has local changes. Not an error worth failing the
    # unit over: the next run tries again.
    echo "pull failed, staying on $(echo "$before" | cut -c1-7)"
    exit 0
fi
after=$(git rev-parse HEAD)

if [ "$before" = "$after" ]; then
    exit 0
fi

echo "updated $(echo "$before" | cut -c1-7) -> $(echo "$after" | cut -c1-7)"
systemctl restart ntp-status.service
