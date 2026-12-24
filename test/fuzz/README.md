# Fuzz harnesses

Host-side adversarial tests for the code that accepts untrusted network input.
They compile and call the firmware's own headers, with AddressSanitizer and
UBSan active, and use a fixed seed so a run is repeatable. They do not need
ESP-IDF or a board.

Run them all:

```sh
./test/fuzz/run.sh
```

Or compile one by hand with the include paths shown in `run.sh`.

| Harness | Firmware path under test |
|---|---|
| `fuzz_fastpath.cpp` | `main/ntp/fastpath.h` and `request.h`: Ethernet, IPv4/IPv6, UDP and NTP classification, including the 48-byte request copy |
| `fuzz_control.cpp` | `main/ntp/ntp_control.cpp`: mode 6 reply construction, fragmentation, small output capacities and sentinel tails |
| `fuzz_ptp.cpp` | `main/ptp/ptp.cpp` compiled directly against `stubs/`: the receive hook, PTP parsers, UDP record cache, `sendUdp` and `takeRx` |
| `fuzz_client_table.cpp` | `main/ntp/client_table.h` and `main/app/text.h`: client table, event ring, HLL registers and bounded string/number parsing |
| `fuzz_settings.cpp` | `main/app/text.h`: `put`, `getList` and `toNumber` edge cases |

The `stubs/` directory contains the minimal ESP-IDF, FreeRTOS, GPS and network
declarations needed to host-compile `ptp.cpp`. They are test scaffolding only
and are never built into the firmware.

`test/run.sh` remains the fast functional suite; these harnesses run millions of
cases each and are kept separate.
