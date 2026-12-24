#!/usr/bin/env bash
# Host fuzz/ASan harnesses for the firmware's network-facing parsers.
#
#     ./test/fuzz/run.sh
#
# Each harness is deterministic and self-contained: it drives the firmware's own
# headers (and, for PTP, the real ptp.cpp against the bundled SDK stubs) through
# random and boundary-shaped inputs under AddressSanitizer and UBSan. CXX picks
# the compiler; it needs C++20 and sanitizer support.
set -e
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../.." && pwd)
cxx=${CXX:-c++}
flags=(-std=c++20 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer)

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

run() {
    name=$1
    shift
    echo "== $name"
    "$cxx" "${flags[@]}" "$@" -o "$out/$name"
    ASAN_OPTIONS=${ASAN_OPTIONS:-detect_leaks=0:abort_on_error=1} \
        UBSAN_OPTIONS=${UBSAN_OPTIONS:-halt_on_error=1:print_stacktrace=1} \
        "$out/$name"
}

for name in fuzz_fastpath fuzz_client_table fuzz_settings; do
    run "$name" -I "$root/main" -I "$here/stubs" "$here/$name.cpp"
done
run fuzz_control -I "$root/main" -I "$here/stubs" \
    "$here/fuzz_control.cpp" "$root/main/ntp/ntp_control.cpp"
# ptp.cpp includes SDK headers itself, so the stubs come first on the include path.
run fuzz_ptp -I "$here/stubs" -I "$root/main" "$here/fuzz_ptp.cpp"
