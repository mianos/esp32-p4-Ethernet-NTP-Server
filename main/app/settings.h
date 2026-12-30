#include <algorithm>
/* Device settings, a SettingsBase subclass (mianesp's settingsbase). Stored as
 * one JSON blob in NVS under "settings"/"config"; each field's default is
 * what resetToDefaults() restores. */
#pragma once

#include <atomic>
#include <cstddef>
#include <string>

#include "JsonWrapper.h"
#include "SettingsBase.h"
#include "app/text.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

class Settings : public SettingsBase {
public:
    /* Longest string setting; POST /config truncates longer values. */
    static constexpr size_t kMaxValueLen = 63;

    /* Serialises a whole read-modify-write against the settings: the POST
     * /config handlers, their reset, and the console's `config set`. Take one
     * before reading `before`, applying, saving and reading back, or two
     * concurrent writers interleave and the older one wins. Recursive, so the
     * getters and applyJson() inside may take the same lock again. */
    class Guard {
    public:
        Guard() : m_sem(Settings::instance().m_lock)
        {
            if (m_sem != nullptr) {
                xSemaphoreTakeRecursive(m_sem, portMAX_DELAY);
            }
        }
        ~Guard()
        {
            if (m_sem != nullptr) {
                xSemaphoreGiveRecursive(m_sem);
            }
        }
        Guard(const Guard &)            = delete;
        Guard &operator=(const Guard &) = delete;

    private:
        SemaphoreHandle_t m_sem;
    };

    /* esp_netif_set_hostname() refuses more than ESP_NETIF_HOSTNAME_MAX_SIZE, and
     * a hostname it refuses at boot cannot be fixed over the network. */
    static constexpr size_t kMaxHostnameLen = 32;

    /* "gps": the receiver and its PPS. "dhcp"/"static": the upstream SNTP client.
     * "auto": the GPS while healthy, the upstream after 15 s without a good
     * pulse (clock_source.cpp). */
    enum class TimeSource {
        Off,     // leave the clock alone: it runs from reset
        Dhcp,    // ask the DHCP server for option 42
        Static,  // poll ntpServer()
        Gps,     // u-blox over UART plus PPS
        Auto,    // GPS while it is healthy, the upstream while it is not
    };

    static Settings &instance();

    /* Load NVS over the defaults. Call before the netif exists (hostname). */
    void begin();

    /* Every string is copied out under the lock. They are written by POST
     * /config, by the console and by the GPS task (its baud and its survey),
     * and read from the NTP, HTTP, GPS and event tasks. A
     * `const std::string &` getter would let a reader hold the member while
     * another task reassigned or freed it. */

    /* Also DHCP option 12. */
    std::string hostname() const
    {
        LockGuard lock(m_lock);
        return m_hostname;
    }

    /* POSIX TZ, for logs and HTTP only; NTP serves UTC. */
    std::string tz() const
    {
        LockGuard lock(m_lock);
        return m_tz;
    }

    /* The stored text; anything unrecognised maps to Off. */
    std::string timeSourceText() const
    {
        LockGuard lock(m_lock);
        return m_timeSource;
    }

    /* Kept parsed in an atomic as well, so the responder's per-reply read does
     * not take the lock. */
    TimeSource timeSource() const { return m_timeSourceEnum.load(std::memory_order_relaxed); }
    static const char *timeSourceName(TimeSource source);

    /* For "static"; empty when unset. A hostname needs DNS. An IPv6 literal
     * cannot sync: lwIP's SNTP client resolves A records only. */
    std::string ntpServer() const
    {
        LockGuard lock(m_lock);
        return m_ntpServer;
    }

    /* Serve udp/123. An unlocked device answers stratum 16, leap 3. */
    bool serveNtp() const { return m_serveNtpOn.load(std::memory_order_relaxed); }

    /* Handle client-mode NTP in the EMAC receive hook instead of lwIP. Off
     * keeps the old socket path. */
    bool ntpFastPath() const
    {
        LockGuard lock(m_lock);
        return m_ntpFastPath == "on";
    }

    /* Test mode: answer every well-formed request with no rate limit and no
     * client telemetry. Kept parsed in an atomic for the responder's
     * per-reply read. */
    bool ntpTurbo() const { return m_ntpTurboOn.load(std::memory_order_relaxed); }

    /* PTP mode (off, master, slave), domain and priority1. */
    std::string ptpMode() const
    {
        LockGuard lock(m_lock);
        return m_ptpMode;
    }
    /* Clamped rather than truncated, so "300" does not become 44, and text
     * that is not a number at all is the default rather than a wrap. */
    uint8_t ptpDomain() const
    {
        LockGuard          lock(m_lock);
        const auto stored = text::toNumber<unsigned>(m_ptpDomain);
        return static_cast<uint8_t>(stored ? std::min(*stored, 127u) : 0u);
    }
    uint8_t ptpPriority1() const
    {
        LockGuard          lock(m_lock);
        const auto stored = text::toNumber<unsigned>(m_ptpPriority1);
        return static_cast<uint8_t>(stored ? std::min(*stored, 255u) : 0u);
    }

    /* DSCP for NTP replies, 0..63. Zero leaves the field at best effort. */
    uint8_t dscp() const
    {
        LockGuard          lock(m_lock);
        const auto stored = text::toNumber<unsigned>(m_dscp);
        return static_cast<uint8_t>(stored && *stored <= 63 ? *stored : 0u);
    }

    /* The receiver's time mode, which it does not keep across a power cut:
     * "moving", "fixed" or "survey"; the held position as "x,y,z,acc[,validated]";
     * the survey as "hours,acc_mm". */
    std::string gpsTimeMode() const
    {
        LockGuard lock(m_lock);
        return m_gpsTimeMode;
    }
    std::string gpsFixedPos() const
    {
        LockGuard lock(m_lock);
        return m_gpsFixedPos;
    }
    std::string gpsSurvey() const
    {
        LockGuard lock(m_lock);
        return m_gpsSurvey;
    }
    /* Antenna cable delay in ns (about 5 ns per metre of coax). */
    std::string antDelayNs() const
    {
        LockGuard lock(m_lock);
        return m_antDelayNs;
    }
    void setAntDelayNs(const std::string &v)
    {
        LockGuard lock(m_lock);
        m_antDelayNs = v;
    }
    /* User delay in ns: a measured pulse offset to correct. */
    std::string gpsUserDelayNs() const
    {
        LockGuard lock(m_lock);
        return m_gpsUserDelayNs;
    }
    void setGpsUserDelayNs(const std::string &v)
    {
        LockGuard lock(m_lock);
        m_gpsUserDelayNs = v;
    }
    /* Log copy target: dotted-quad host and port; empty host is off. */
    std::string logHost() const
    {
        LockGuard lock(m_lock);
        return m_logHost;
    }
    std::string logPort() const
    {
        LockGuard lock(m_lock);
        return m_logPort;
    }
    /* Kept by a config reset; it describes the device, not the config. */
    std::string boots() const
    {
        LockGuard lock(m_lock);
        return m_boots;
    }

    /* Last working UART rate, so a boot starts there. Written by GpsTime. */
    std::string gpsBaud() const
    {
        LockGuard lock(m_lock);
        return m_gpsBaud;
    }
    void setGpsBaud(const std::string &v)
    {
        LockGuard lock(m_lock);
        m_gpsBaud = v;
    }

    /* Addressing: ipMode "dhcp" or "static", the address as "a.b.c.d/len".
     * Checked when written (settings.cpp) and again when applied (eth_link.cpp,
     * which falls back to DHCP). */
    std::string ipMode() const
    {
        LockGuard lock(m_lock);
        return m_ipMode;
    }
    std::string ipAddress() const
    {
        LockGuard lock(m_lock);
        return m_ipAddress;
    }
    std::string ipGateway() const
    {
        LockGuard lock(m_lock);
        return m_ipGateway;
    }
    std::string ipDns() const
    {
        LockGuard lock(m_lock);
        return m_ipDns;
    }
    void setGpsTimeMode(const std::string &v)
    {
        LockGuard lock(m_lock);
        m_gpsTimeMode = v;
    }
    void setGpsFixedPos(const std::string &v)
    {
        LockGuard lock(m_lock);
        m_gpsFixedPos = v;
    }
    void setGpsSurvey(const std::string &v)
    {
        LockGuard lock(m_lock);
        m_gpsSurvey = v;
    }

    /* Apply the registered keys present in `doc`, truncating long values;
     * unknown keys and wrong types are ignored. onChange fires for real changes.
     * False, with nothing applied, when a value is rejected: the request is
     * all-or-nothing so a typo cannot half-apply a config. */
    bool applyJson(const JsonWrapper &doc);

    /* Back to the compiled-in defaults, keeping what was measured on this unit
     * rather than configured on it: the receiver's time mode, held position and
     * survey, the antenna and user delays, and its baud. Resetting the network
     * should not undo a survey or a cable-delay measurement, and neither is
     * recoverable without going back to site. The boot count survives too. */
    void resetToDefaultsKeepingCalibration();

    /* The SettingsBase calls, each taken under the lock and hidden so that
     * `settings.save()` and friends reach these rather than the base's
     * unlocked ones. Members are walked by the base, which is why the lock has
     * to be taken out here rather than inside it. */
    void load()
    {
        LockGuard lock(m_lock);
        SettingsBase::load();
    }
    void loadFromJson(const JsonWrapper &doc)
    {
        LockGuard lock(m_lock);
        SettingsBase::loadFromJson(doc);
    }
    JsonWrapper toJson() const
    {
        LockGuard lock(m_lock);
        return SettingsBase::toJson();
    }
    void save() const
    {
        LockGuard lock(m_lock);
        SettingsBase::save();
    }
    void resetToDefaults()
    {
        LockGuard lock(m_lock);
        SettingsBase::resetToDefaults();
    }
    void log() const
    {
        LockGuard lock(m_lock);
        SettingsBase::log();
    }

private:
    static constexpr const char *TAG = "settings";

    Settings(NvsStorageManager &nvs);

    /* FreeRTOS's recursive mutex: applyJson() -> onChange -> a getter takes the
     * same lock again, and Guard nests inside the POST handlers. */
    class LockGuard {
    public:
        explicit LockGuard(SemaphoreHandle_t sem) : m_sem(sem)
        {
            if (m_sem != nullptr) {
                xSemaphoreTakeRecursive(m_sem, portMAX_DELAY);
            }
        }
        ~LockGuard()
        {
            if (m_sem != nullptr) {
                xSemaphoreGiveRecursive(m_sem);
            }
        }
        LockGuard(const LockGuard &)            = delete;
        LockGuard &operator=(const LockGuard &) = delete;

    private:
        SemaphoreHandle_t m_sem;
    };

    mutable SemaphoreHandle_t m_lock = xSemaphoreCreateRecursiveMutex();

    /* Validation for the addressing keys; false keeps the stored value. */
    static bool validAddressing(const char *key, const std::string &value);

    /* Validation for the enumerated keys, so a typo is refused instead of
     * being stored and parsed as "off". */
    static bool validEnum(const char *key, const std::string &value);
    /* Validation for the bounded numeric keys. */
    static bool validDscp(const char *key, const std::string &value);

    /* setenv()/tzset(); an invalid string leaves localtime() on UTC. */
    void applyTimezone() const;

    /* Compiled-in defaults; names match the JSON keys. */
    std::string m_hostname   = "esp32p4-ntp";
    std::string m_tz         = "AEST-10AEDT,M10.1.0,M4.1.0/3";
    std::string m_timeSource = "dhcp";
    std::string m_ntpServer;
    std::string m_serveNtp     = "on";
    std::string m_ntpFastPath  = "on";
    std::string m_ntpTurbo     = "off";
    std::string m_ptpMode      = "off";
    std::string m_ptpDomain    = "0";
    std::string m_ptpPriority1 = "128";
    std::string m_dscp         = "0";
    std::string m_gpsTimeMode  = "moving";
    std::string m_gpsFixedPos;
    std::string m_gpsSurvey;
    std::string m_antDelayNs     = "0";
    std::string m_gpsUserDelayNs = "0";
    std::string m_logHost;
    std::string m_logPort = "5514";
    std::string m_boots   = "0";
    std::string m_gpsBaud = "38400";
    std::string m_ipMode  = "dhcp";
    std::string m_ipAddress;
    std::string m_ipGateway;
    std::string m_ipDns;

    /* "off", "dhcp", "static", "gps", "auto"; anything else is Off. */
    static TimeSource parseTimeSource(const std::string &text);

    /* See timeSource(). */
    std::atomic<TimeSource> m_timeSourceEnum{TimeSource::Dhcp};

    /* serveNtp() is read from other tasks, so it is kept parsed here. */
    std::atomic<bool> m_serveNtpOn{true};

    /* ntpTurbo() likewise, read per reply by the responder. */
    std::atomic<bool> m_ntpTurboOn{false};
};
