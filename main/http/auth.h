/* The shared token that guards everything which changes the box.
 *
 * Empty means none, which is how the box has always behaved: a trusted LAN.
 * Once set, every state-changing request must carry it (`X-Auth-Token: <token>`
 * or `Authorization: Bearer <token>`), as must /logs and /coredump, which say
 * more about the installation than they should say to a stranger.
 *
 * Kept in its own NVS namespace rather than in Settings, so `config` never
 * prints it, a config reset never clears it, and the value never reaches a log.
 * A lost token is recovered from the serial console (`token clear`), which
 * needs the cable. */
#pragma once

#include <cstddef>
#include <string>

#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

class ApiAuth {
public:
    static ApiAuth &instance();

    /* Load the stored token and say in the log whether writes are protected.
     * After NVS is up. */
    void begin();

    bool   required() const;
    size_t length() const;

    /* True when the request carries the token, or when none is set. */
    bool allow(httpd_req_t *req) const;

    /* 1..64 printable ASCII characters, no spaces. */
    static bool valid(const std::string &token);

    /* Persist a token; an empty string clears it. False when NVS refused. */
    bool set(const std::string &token);

private:
    ApiAuth();
    ApiAuth(const ApiAuth &)            = delete;
    ApiAuth &operator=(const ApiAuth &) = delete;

    /* A copy, since set() runs on the console task and allow() on the httpd
     * task. */
    std::string copy() const;

    mutable SemaphoreHandle_t m_lock = nullptr;
    std::string               m_token;
};
