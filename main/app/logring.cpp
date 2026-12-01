#include "app/logring.h"

#include <algorithm>
#include <cstdarg>
#include <cstdio>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace {

/* A few hundred lines of this firmware's output: enough to hold the seconds
 * before a wedge, small enough to live in internal RAM. */
constexpr size_t kRingBytes = 8192;

/* One formatted line. Longer is cut: the ring is for the tail of a story, not
 * for a hex dump. */
constexpr size_t kLineBytes = 256;

/* Written by every logging task, read by the HTTP task. */
char              s_ring[kRingBytes];
size_t            s_head    = 0; /* next byte to write */
size_t            s_used    = 0; /* bytes of history, up to kRingBytes */
uint32_t          s_evicted = 0;
SemaphoreHandle_t s_lock    = nullptr;

/* The handler that was in place before this one, usually the UART's. */
vprintf_like_t s_next = nullptr;

void append(const char *text, size_t len)
{
    if (s_lock == nullptr || len == 0) {
        return;
    }
    if (len > kRingBytes) {
        text += len - kRingBytes;
        len = kRingBytes;
    }
    if (xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) {
        return;
    }
    for (size_t i = 0; i < len; ++i) {
        s_ring[s_head] = text[i];
        s_head         = (s_head + 1) % kRingBytes;
    }
    /* Whatever did not fit was written over: history. */
    const size_t total = s_used + len;
    s_used             = std::min(kRingBytes, total);
    if (total > kRingBytes) {
        s_evicted += static_cast<uint32_t>(total - kRingBytes);
    }
    xSemaphoreGive(s_lock);
}

int ringVprintf(const char *fmt, va_list args)
{
    char    line[kLineBytes];
    va_list copy;
    va_copy(copy, args);
    const int len = std::vsnprintf(line, sizeof(line), fmt, copy);
    va_end(copy);

    /* Forward first: the UART write can block, and the ring should not hold its
     * lock while it does. */
    const int written = s_next != nullptr ? s_next(fmt, args) : len;

    if (len > 0) {
        append(line, std::min(static_cast<size_t>(len), sizeof(line) - 1));
    }
    return written;
}

}  // namespace

namespace logring {

void install()
{
    if (s_lock == nullptr) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == nullptr) {
            return;
        }
    }
    if (s_next != nullptr) {
        return; /* already installed */
    }
    /* Never null: esp_log starts with &vprintf installed. */
    s_next = esp_log_set_vprintf(&ringVprintf);
}

std::string tail(size_t maxBytes)
{
    std::string out;
    if (s_lock == nullptr || maxBytes == 0) {
        return out;
    }
    if (xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) {
        return out;
    }
    const size_t len   = std::min(s_used, std::min(maxBytes, kRingBytes));
    const size_t start = (s_head + kRingBytes - len) % kRingBytes;
    out.resize(len);
    for (size_t i = 0; i < len; ++i) {
        out[i] = s_ring[(start + i) % kRingBytes];
    }
    xSemaphoreGive(s_lock);

    /* Drop the partial first line, unless the window is one long line. */
    const size_t newline = out.find('\n');
    if (newline != std::string::npos && newline + 1 < out.size()) {
        out.erase(0, newline + 1);
    }
    return out;
}

uint32_t evicted()
{
    uint32_t dropped = 0;
    if (s_lock != nullptr && xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE) {
        dropped = s_evicted;
        xSemaphoreGive(s_lock);
    }
    return dropped;
}

}  // namespace logring
