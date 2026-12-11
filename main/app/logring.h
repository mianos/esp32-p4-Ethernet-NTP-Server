/* The tail of the log, kept in RAM.
 *
 * The UART is the only place log lines normally go, and a wedged or rebooted
 * box cannot show them: opening the port resets the board. An 8 KB ring makes
 * the last few hundred lines readable over HTTP, and `logs` on the console
 * prints the same thing. */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace logring {

/* The ring's size, so a reader of `tail()` cannot pass a second copy of it. */
constexpr size_t kCapacity = 8192;

/* Route esp_log's output through the ring. Call once, as early as possible:
 * lines logged before this are not in it. Idempotent. */
void install();

/* The newest at most `maxBytes` bytes, oldest first, starting at a line
 * boundary where one exists in the window. */
std::string tail(size_t maxBytes);

/* Bytes pushed out of the ring since boot. Non-zero means the window above is
 * shorter than the history. */
uint32_t evicted();

}  // namespace logring
