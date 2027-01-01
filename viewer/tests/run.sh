#!/bin/sh
# The viewer's own tests.
#
# The page state test needs node, and neither the build box nor the serving
# image has one, so it says so and moves on rather than failing. The cursor
# check needs only python.
#
#   ./viewer/tests/run.sh
#   ./viewer/tests/run.sh http://127.0.0.1:8765
set -u
cd "$(dirname "$0")/../.."

target="${1:-}"
status=0

if command -v node >/dev/null 2>&1; then
    node viewer/tests/page_state_test.js || status=1
else
    echo "page_state_test: skipped, no node on this machine"
fi

if [ -n "$target" ]; then
    python3 tools/cursor_check.py --strict "$target" || status=1
else
    python3 tools/cursor_check.py --strict || status=1
fi

exit "$status"