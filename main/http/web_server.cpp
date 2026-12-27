#include "http/web_server.h"

#include "ptp/ptp.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <format>
#include <inttypes.h>
#include <optional>
#include <vector>
#include <string>

#include "esp_app_desc.h"
#include "esp_core_dump.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "clock/clock_source.h"
#include "app/config_apply.h"
#include "app/version.h"
#include "app/cores.h"
#include "app/watchdog.h"
#include "app/logring.h"
#include "http/auth.h"
#include "net/eth_link.h"
#include "gps/gps_time.h"
#include "gps/leap.h"
#include "gps/pps_latency.h"
#include "gps/mono.h"
#include "net/net_log.h"
#include "net/net_state.h"
#include "ntp/fastpath.h"
#include "ntp/ntp_server.h"
#include "clock/ntp_time.h"
#include "ntp/serve_path.h"
#include "ntp/tx_lag.h"
#include "lwip/ip6_addr.h"
#include "app/settings.h"
#include "app/text.h"

namespace {

/* Most samples /gps/samples will return in one reply, and the size of the page
 * buffer it drains into. */
constexpr uint32_t kSamplePage = 400;

constexpr const char *TAG = "webserver";

/* POST /ntp/sync blocks the request for at most this long. */
constexpr uint32_t kSyncWaitMs = 5000;

/* Long enough to watch holdover end and the reference demote and recover. */

/* 1 KB per chunk; the handler runs on the httpd task's stack. */
constexpr int kOtaChunkBytes = 1024;

/* IDF rejects a non-image at the first chunk (magic byte) or at esp_ota_end();
 * both get this message. */
constexpr const char *kNotAnImage = "not a valid app image for this chip";

/* WebServer needs a non-null context; the handlers use singletons. */
WebContext s_web_context;

std::string clientAddressText(const client_table::Address &addr)
{
    if (addr.family == 4) {
        return std::format("{}.{}.{}.{}", addr.bytes[0], addr.bytes[1], addr.bytes[2],
                           addr.bytes[3]);
    }
    ip6_addr_t ip6 = {};
    std::memcpy(ip6.addr, addr.bytes, sizeof(ip6.addr));
    char text[IP6ADDR_STRLEN_MAX] = {};
    ip6addr_ntoa_r(&ip6, text, sizeof(text));
    return text;
}

/* The (version, mode) combinations seen in rejected packets, as compact
 * labels for the viewer text block. */
std::string malformedShapesJson(const client_table::Entry &e)
{
    std::string out = "[";
    bool        first = true;
    for (unsigned version = 0; version < 8; ++version) {
        for (unsigned mode = 0; mode < 8; ++mode) {
            const unsigned bit = version * 8 + mode;
            if ((e.malformed_shapes[bit / 32] & (1u << (bit % 32))) == 0) {
                continue;
            }
            if (!first) {
                out += ",";
            }
            first = false;
            out += std::format("\"v{}/m{}\"", version, mode);
        }
    }
    out += "]";
    return out;
}

std::string malformedLastJson(const client_table::Entry &e)
{
    if (e.malformed == 0) {
        return "null";
    }
    char head[9];
    std::snprintf(head, sizeof(head), "%02x%02x%02x%02x", e.last_malformed_head[0],
                  e.last_malformed_head[1], e.last_malformed_head[2], e.last_malformed_head[3]);
    return std::format("{{\"len\":{},\"b0\":{},\"head\":\"{}\"}}",
                       static_cast<unsigned>(e.last_malformed_len),
                       static_cast<unsigned>(e.last_malformed_b0), head);
}

std::string clientRowJson(const client_table::Entry &e, uint32_t uptimeMinute)
{
    const uint32_t perMinute = e.minute == uptimeMinute ? e.minute_requests : 0;
    const bool     hasPoll   = e.poll_seen != 0;
    const std::string pollMin = hasPoll ? std::to_string(e.poll_min) : "null";
    const std::string pollMax = hasPoll ? std::to_string(e.poll_max) : "null";
    return std::format(
        "{{\"ip\":\"{}\",\"family\":{},\"requests\":{},\"answered\":{},\"kod\":{},"
        "\"limited\":{},\"malformed\":{},\"failed\":{},\"control\":{},\"v3\":{},\"v4\":{},"
        "\"per_minute\":{},\"last_poll\":{},\"poll_min\":{},\"poll_max\":{},"
        "\"peak_minute\":{},\"first_seen_s\":{},\"last_seen_s\":{},"
        "\"malformed_short\":{},\"malformed_v1\":{},\"malformed_version\":{},"
        "\"malformed_mode\":{},\"malformed_shapes\":{},\"malformed_last\":{}}}",
        clientAddressText(e.addr), static_cast<unsigned>(e.addr.family), e.requests, e.answered,
        e.kod, e.limited, e.malformed, e.failed, e.control, e.v3, e.v4, perMinute,
        static_cast<unsigned>(e.last_poll), pollMin, pollMax, e.peak_minute, e.first_s, e.last_s,
        static_cast<unsigned>(e.malformed_short), static_cast<unsigned>(e.malformed_v1),
        static_cast<unsigned>(e.malformed_version), static_cast<unsigned>(e.malformed_mode),
        malformedShapesJson(e), malformedLastJson(e));
}

const char *resetReasonText()
{
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_BROWNOUT:  return "brown-out";
    case ESP_RST_EXT:       return "external-pin";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "interrupt-watchdog";
    case ESP_RST_TASK_WDT:  return "task-watchdog";
    case ESP_RST_WDT:       return "other-watchdog";
    case ESP_RST_DEEPSLEEP: return "deep-sleep";
    case ESP_RST_SDIO:      return "sdio";
    default:                return "unknown";
    }
}

/* The clock reads 1970 until something sets it; there is no RTC. */
bool clockIsSet()
{
    return time(nullptr) >= 1577836800; /* 2020-01-01T00:00:00Z */
}

/* How often a refused request is worth a log line: enough to notice somebody
 * trying, not enough to become a log flood of its own. */
constexpr uint32_t kRejectionLogEvery = 20;

/* /metrics counts. The httpd task is the only one that runs a handler, and it
 * runs one request at a time, so dispatch() and the scrape that reads these are
 * the same task: no lock, no atomic. */
uint32_t s_requests = 0; /* requests that arrived at dispatch() */
uint32_t s_refusals = 0; /* of those, refused for a missing or wrong token */

/* Prometheus text exposition. One sample per family, so each call can carry its
 * own # TYPE line; integers stay integers, since 2^24 as 1.6777216e+07 is a
 * counter nobody can read, and seconds keep nine digits because a hundred
 * nanoseconds matters on this box. */
struct MetricsText {
    std::string out;

    void type(const char *name, const char *kind)
    {
        out += std::format("# TYPE {} {}\n", name, kind);
    }

    void sample(const char *name, int64_t value) { out += std::format("{} {}\n", name, value); }
    void sample(const char *name, double value)
    {
        out += std::format("{} {:.9g}\n", name, value);
    }

    void counter(const char *name, uint32_t value)
    {
        type(name, "counter");
        sample(name, static_cast<int64_t>(value));
    }

    void gauge(const char *name, double value)
    {
        type(name, "gauge");
        sample(name, value);
    }

    void gaugeInt(const char *name, int64_t value)
    {
        type(name, "gauge");
        sample(name, value);
    }

    void flag(const char *name, bool on)
    {
        type(name, "gauge");
        sample(name, static_cast<int64_t>(on ? 1 : 0));
    }

    /* A duration held in nanoseconds. */
    void nanos(const char *name, int64_t value)
    {
        gauge(name, static_cast<double>(value) / 1e9);
    }

    /* A duration held in microseconds, or a whole count of them. */
    void micros(const char *name, double value)
    {
        gauge(name, value / 1e6);
    }
};

}  // namespace

NtpWebServer &NtpWebServer::instance()
{
    static NtpWebServer server;
    return server;
}

NtpWebServer::NtpWebServer() : WebServer(&s_web_context)
{
}

esp_err_t NtpWebServer::begin()
{
    if (m_started) {
        return ESP_OK;
    }

    esp_err_t err = start(); /* /healthz, /config*, /ntp/sync, JSON 404/405 */
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "http server failed to start: %s", esp_err_to_name(err));
        return err;
    }

    m_started = true;
    return ESP_OK;
}

void NtpWebServer::register_routes()
{
    WebServer::register_routes();

    /* Kept in columns by hand. Token routes either change the box or say
     * something about the installation that a stranger should not hear; the
     * reads a monitoring system polls stay open, so a scraper needs no secret to
     * watch a public time server. POST /auth is the exception: it is how the
     * first token gets set, so it cannot itself demand one (it checks the
     * current token inside once there is one). */
    // clang-format off
    static constexpr Route routes[] = {
        {"/metrics",      HTTP_GET,  metrics_get_handler, Access::Open},
        {"/clients",      HTTP_GET,  clients_get_handler, Access::Open},
        {"/debug/spin",   HTTP_GET,  debug_spin_get_handler, Access::Open},
        {"/clients/events", HTTP_GET, clients_events_get_handler, Access::Open},
        {"/logs",         HTTP_GET,  logs_get_handler,    Access::Token},
        {"/auth",         HTTP_GET,  auth_get_handler,    Access::Open},
        {"/auth",         HTTP_POST, auth_post_handler,   Access::TokenOptional},
        {"/coredump",     HTTP_GET,  coredump_get_handler, Access::Token},
        {"/coredump",     HTTP_POST, coredump_post_handler, Access::Token},
        {"/config",       HTTP_GET,  config_get_handler,  Access::Open},
        {"/config",       HTTP_POST, config_post_handler, Access::Token},
        {"/reboot",       HTTP_POST, reboot_post_handler, Access::Token},
        {"/config/reset", HTTP_POST, config_reset_post_handler, Access::Token},
        {"/ntp/sync",     HTTP_POST, sync_post_handler,   Access::Token},
        {"/ntp/txlag",    HTTP_POST, txlag_post_handler,  Access::Token},
        {"/gps/pps",      HTTP_POST, gps_pps_post_handler, Access::Token},
        {"/gps/ant",      HTTP_POST, gps_ant_post_handler, Access::Token},
        {"/gps/gnss",     HTTP_POST, gps_gnss_post_handler, Access::Token},
        {"/gps/survey",   HTTP_POST, gps_survey_post_handler, Access::Token},
        {"/gps/info",     HTTP_GET,  gps_info_get_handler, Access::Open},
        {"/gps/bench",    HTTP_GET,  gps_bench_get_handler, Access::Open},
        {"/gps/sats",     HTTP_GET,  gps_sats_get_handler, Access::Open},
        {"/gps/samples",  HTTP_GET,  gps_samples_get_handler, Access::Open},
        {"/gps/reset",    HTTP_POST, gps_reset_post_handler, Access::Token},
        {"/gps/baud",     HTTP_POST, gps_baud_post_handler, Access::Token},
        {"/eth/restart",  HTTP_POST, eth_restart_post_handler, Access::Token},
        {"/firmware",     HTTP_GET,  firmware_get_handler, Access::Open},
        {"/firmware",     HTTP_POST, firmware_post_handler, Access::Token},
    };
    // clang-format on

    for (const Route &route : routes) {
        httpd_uri_t uri = {};
        uri.uri         = route.uri;
        uri.method      = route.method;
        uri.handler     = dispatch;
        /* Which route matched, so dispatch() can see the access it carries. */
        uri.user_ctx = const_cast<Route *>(&route);

        esp_err_t err = httpd_register_uri_handler(server, &uri);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "register %s %s: %s", route.method == HTTP_POST ? "POST" : "GET",
                     route.uri, esp_err_to_name(err));
            /* Keep going: the table ends with /firmware, so stopping here used
             * to cost OTA first while /healthz still answered. */
            continue;
        }
    }
}

esp_err_t NtpWebServer::dispatch(httpd_req_t *req)
{
    /* Counted here rather than per handler, so a probe that is refused and a
     * request that is served are counted the same way. */
    ++s_requests;

    /* From the static table at register_routes(); it cannot be null. */
    const Route *route = static_cast<const Route *>(req->user_ctx);
    /* One check for every route. authorized() passes while no token is set, so
     * `TokenOptional` is open until one exists and then needs it like the rest. */
    if (route->access != Access::Open && !authorized(req)) {
        return ESP_FAIL; /* the 401 has been sent */
    }
    return route->handler(req);
}

bool NtpWebServer::authorized(httpd_req_t *req)
{
    ApiAuth &auth = ApiAuth::instance();
    if (!auth.required() || auth.allow(req)) {
        return true;
    }

    /* Sparse: a caller with the wrong token is worth knowing about, but not once
     * per attempt. */
    if (s_refusals++ % kRejectionLogEvery == 0) {
        ESP_LOGW(TAG, "refused %s %s from %s: missing or wrong token",
                 req->method == HTTP_POST ? "POST" : "GET", req->uri,
                 callerAddress(req).c_str());
    }

    httpd_resp_set_hdr(req, "WWW-Authenticate", "Bearer");
    sendJsonError(req, 401, "missing or wrong token: see GET /auth");
    return false;
}

esp_err_t NtpWebServer::auth_get_handler(httpd_req_t *req)
{
    const ApiAuth &auth = ApiAuth::instance();

    JsonWrapper doc;
    /* The length, never the token: enough to check a stored copy against. */
    doc.AddItem("required", auth.required());
    doc.AddItem("length", static_cast<double>(auth.length()));
    return sendJson(req, doc, 200);
}

esp_err_t NtpWebServer::auth_post_handler(httpd_req_t *req)
{
    ApiAuth &auth = ApiAuth::instance();
    /* The policy is the route table's: Access::TokenOptional means open while no
     * token is set, so this handler can set the first one, and requiring the
     * current token afterwards, so no network path can clear it without it. */
    JsonWrapper doc;
    if (!readJsonBodyTimed(req, doc)) {
        return ESP_FAIL;
    }
    std::string token;
    if (!doc.GetField("token", token)) {
        return sendJsonError(req, 400, "expected {\"token\": \"...\"}; empty clears it");
    }
    if (!token.empty() && !ApiAuth::valid(token)) {
        return sendJsonError(req, 400, "token must be 1..64 printable characters without spaces");
    }
    if (!auth.set(token)) {
        return sendJsonError(req, 500, "could not store the token to NVS");
    }

    ESP_LOGW(TAG, "POST /auth from %s: token %s (%u characters)", callerAddress(req).c_str(),
             token.empty() ? "cleared" : "set", static_cast<unsigned>(auth.length()));

    JsonWrapper resp;
    resp.AddItem("required", auth.required());
    resp.AddItem("length", static_cast<double>(auth.length()));
    return sendJson(req, resp, 200);
}

esp_err_t NtpWebServer::logs_get_handler(httpd_req_t *req)
{
    /* The whole ring: it is 8 KB at most, and a truncated tail is worse than no
     * tail at all when the question is why the box stopped answering. */
    std::string body = std::format("# {} bytes dropped since boot\n", logring::evicted());
    body += logring::tail(logring::kCapacity);

    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body.c_str(), static_cast<ssize_t>(body.size()));
}

esp_err_t NtpWebServer::coredump_get_handler(httpd_req_t *req)
{
    JsonWrapper doc;

#if CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH
    size_t          address = 0;
    size_t          size    = 0;
    const esp_err_t err     = esp_core_dump_image_get(&address, &size);
    const bool      present = err == ESP_OK;
    (void)address; /* not much use without the ELF, and not worth publishing */

    doc.AddItem("present", present);
    if (present) {
        doc.AddItem("size", static_cast<double>(size));
        char reason[192] = {};
        if (esp_core_dump_get_panic_reason(reason, sizeof(reason)) == ESP_OK) {
            doc.AddItem("reason", std::string(reason));
        }
        /* A dump is only readable with the matching ELF, which means the cable:
         * deliberately not offered for download over the network. */
        doc.AddItem("note", "backtrace with `idf.py coredump-info` on the matching build");
    } else if (err != ESP_ERR_NOT_FOUND) {
        doc.AddItem("error", esp_err_to_name(err));
    }
#else
    doc.AddItem("present", false);
    doc.AddItem("note", "built without CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH");
#endif

    return sendJson(req, doc, 200);
}

esp_err_t NtpWebServer::coredump_post_handler(httpd_req_t *req)
{
    JsonWrapper doc;
    if (!readJsonBodyTimed(req, doc)) {
        return ESP_FAIL;
    }
    std::string action;
    if (!doc.GetField("action", action) || action != "erase") {
        return sendJsonError(req, 400, "expected {\"action\": \"erase\"}");
    }

#if CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH
    const esp_err_t err = esp_core_dump_image_erase();
    /* Nothing stored is the state the caller asked for. */
    const bool ok = err == ESP_OK || err == ESP_ERR_NOT_FOUND;
    ESP_LOGW(TAG, "POST /coredump from %s: erase %s", callerAddress(req).c_str(),
             esp_err_to_name(err));
    if (!ok) {
        return sendJsonError(req, 500, esp_err_to_name(err));
    }
#else
    ESP_LOGW(TAG, "POST /coredump from %s: built without core dumps, nothing to erase",
             callerAddress(req).c_str());
#endif

    JsonWrapper resp;
    resp.AddItem("erased", true);
    return sendJson(req, resp, 200);
}

void NtpWebServer::populate_healthz_fields(WebContext *, JsonWrapper &json)
{
    json.AddItem("time_set", clockIsSet());

    if (const esp_app_desc_t *desc = esp_app_get_description()) {
        json.AddItem("version", desc->version);
        json.AddItem("idf_ver", desc->idf_ver);
    }
    const esp_partition_t *running = esp_ota_get_running_partition();
    json.AddItem("partition", running != nullptr ? running->label : "?");
    json.AddItem("reset_reason", resetReasonText());
    json.AddItem("boots",
                 static_cast<double>(text::toNumber<unsigned>(Settings::instance().boots())
                                         .value_or(0)));
    /* Internal SRAM only: with PSRAM in the heap, esp_get_free_heap_size()
     * counts the 32 MB external pool too and the 140 KB that matters to the
     * fast path disappears in it. */
    json.AddItem("heap_free",
                 static_cast<double>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
#if CONFIG_SPIRAM
    json.AddItem("psram_free",
                 static_cast<double>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
#endif

    const Settings &settings = Settings::instance();
    const NtpTime  &ntp      = NtpTime::instance();

    json.AddItem("hostname", settings.hostname());
    json.AddItem("link_up", net_state::linkUp());
    json.AddItem("ip_mode", Settings::instance().ipMode());

    esp_netif_ip_info_t ip_info;
    esp_netif_t        *netif = net_state::netif();
    if (netif != nullptr && esp_netif_get_ip_info(netif, &ip_info) == ESP_OK &&
        ip_info.ip.addr != 0) {
        const uint8_t *o = reinterpret_cast<const uint8_t *>(&ip_info.ip.addr);
        json.AddItem("ip", std::format("{}.{}.{}.{}", o[0], o[1], o[2], o[3]));
    }

#if CONFIG_LWIP_IPV6
    /* IPv6 addresses, each omitted until it exists (link-local after DAD, global
     * after a router advertisement). */
    if (const std::string link_local = net_state::ipv6LinkLocal(); !link_local.empty()) {
        json.AddItem("ipv6_linklocal", link_local);
    }
    if (const std::string global = net_state::ipv6Global(); !global.empty()) {
        json.AddItem("ipv6_global", global);
    }
#endif

    /* ntp_source is the configured setting, which can be "auto"; time_owner is
     * who has the clock and ntp_client what the SNTP client is doing. With the
     * receiver serving, ntp_synced means it is locked. */
    const ClockSource &arbiter = ClockSource::instance();
    json.AddItem("ntp_source", Settings::timeSourceName(settings.timeSource()));
    json.AddItem("ntp_client", ntp.sourceName());
    json.AddItem("time_owner", ClockSource::name(arbiter.owner()));
    json.AddItem("gps_fallback", arbiter.owner() != ClockOwner::Gps);
    json.AddItem("fallback_count", static_cast<double>(arbiter.engagements()));
    if (arbiter.owner() != ClockOwner::Gps) {
        json.AddItem("fallback_age_s", static_cast<double>(arbiter.ageS()));
    }

    /* The receiver's headline state, reported whatever is serving. */
    const GpsTime::Status gps = GpsTime::instance().status();
    json.AddItem("gps_fix", static_cast<double>(gps.fixType));
    json.AddItem("gps_sats", static_cast<double>(gps.satellites));
    /* Why anchor() did or did not produce a rate sample. A fit that never
     * completes leaves no trace otherwise: the early returns are silent. */
    if (gps.streamAgeMs >= 0) {
        json.AddItem("gps_stream_age_ms", static_cast<double>(gps.streamAgeMs));
    }
    json.AddItem("gps_stream_stalled", gps.streamStalled);
    json.AddItem("gps_stream_recoveries", static_cast<double>(gps.streamRecoveries));
    json.AddItem("gps_time_aids", static_cast<double>(gps.timeAids));
    /* The GPS task's heartbeat, read from this task. A hung task shows here and
     * nowhere else, because fix and satellites freeze with it. */
    json.AddItem("gps_task_silent_s", static_cast<double>(watchdog::stuckUs() / 1000000));
    json.AddItem("gps_anchor_calls", static_cast<double>(gps.anchorCalls));
    json.AddItem("gps_anchor_pushed", static_cast<double>(gps.anchorPushed));
    json.AddItem("gps_anchor_dup_edge", static_cast<double>(gps.anchorDupEdge));
    json.AddItem("gps_anchor_stale", static_cast<double>(gps.anchorStale));
    json.AddItem("gps_anchor_untrusted", static_cast<double>(gps.anchorUntrusted));
    json.AddItem("gps_rate_resets", static_cast<double>(gps.rateResets));
    json.AddItem("gps_rate_reset_reason", static_cast<double>(gps.rateResetReason));
    if (gps.ppsAgeUs >= 0) {
        json.AddItem("gps_pps_age_ms", static_cast<double>(gps.ppsAgeUs / 1000));
    }

    if (arbiter.owner() != ClockOwner::Upstream) {
        json.AddNull("ntp_server");
        json.AddItem("ntp_synced", gps.locked);
        if (gps.lastFix != 0) {
            json.AddItem("last_sync", static_cast<double>(gps.lastFix));
        }
        /* Time validity and the edge count, which `locked` folds together. */
        json.AddItem("gps_time_valid", gps.timeValid);
        json.AddItem("gps_fix_ok", gps.fixOk);
        json.AddItem("gps_pps_count", static_cast<double>(gps.ppsCount));
        json.AddItem("gps_anchored", gps.anchored);
        /* Framing: good frames, checksum or length drops, baud rescans. */
        json.AddItem("gps_frames", static_cast<double>(gps.frames));
        json.AddItem("gps_dropped_crc", static_cast<double>(gps.droppedChecksum));
        json.AddItem("gps_dropped_len", static_cast<double>(gps.droppedLength));
        json.AddItem("gps_rescans", static_cast<double>(gps.rescans));
        /* Only whether it is working; the detail is at /gps/info. The configuration
         * failures stay, since they make the rest meaningless. */
        if (gps.tp5Rejected) {
            json.AddItem("gps_tp5_rejected", true);
        }
        if (gps.antCfgRejected) {
            json.AddItem("gps_ant_cfg_rejected", true);
        }
        if (gps.antShort) {
            json.AddItem("gps_ant_short", true);
        }
        if (gps.antLatched) {
            json.AddItem("gps_ant_latched", true);
        }
        if (gps.ppsSuppressUs > 0) {
            json.AddItem("gps_pps_suppressed_s", static_cast<double>(gps.ppsSuppressUs / 1000000));
        }
        /* The last holdover's length and the prediction error when the edge came
         * back; absent until there has been one. */
        if (gps.lastHoldoverUs > 0) {
            json.AddItem("gps_last_holdover_s", static_cast<double>(gps.lastHoldoverUs) / 1e6);
            json.AddItem("gps_last_holdover_error_us",
                         static_cast<double>(gps.lastHoldoverErrNs) / 1000.0);
        }
    } else {
        if (const std::optional<std::string> upstream = ntp.upstreamName()) {
            json.AddItem("ntp_server", *upstream);
            json.AddItem("ntp_reachable", ntp.upstreamReachable());
        } else {
            json.AddNull("ntp_server");
        }
        /* A recent sync, not merely one at some point. */
        json.AddItem("ntp_synced", arbiter.upstreamLocked());
        if (ntp.lastSync() != 0) {
            json.AddItem("last_sync", static_cast<double>(ntp.lastSync()));
        }
    }

    const NtpServer &server = NtpServer::instance();
    json.AddItem("serve_ntp", server.running());
    /* Hardware timestamp counters; zero means software stamps. */
    const ptp::Stats stamps = ptp::stats();
    json.AddItem("phc", ptp::hardware());
    json.AddItem("hw_rx_stamps", static_cast<double>(stamps.rxStamps));
    json.AddItem("hw_tx_stamps", static_cast<double>(stamps.txStamps));
    json.AddItem("hw_tx_missing", static_cast<double>(stamps.txMissing));
    json.AddItem("hw_tx_errors", static_cast<double>(stamps.txErrors));
    json.AddItem("ptp_mode", ptp::modeText(ptp::mode()));
    if (ptp::mode() != ptp::Mode::Off) {
        json.AddItem("ptp_domain", static_cast<double>(Settings::instance().ptpDomain()));
        json.AddItem("ptp_sync_sent", static_cast<double>(stamps.syncSent));
        json.AddItem("ptp_announce_sent", static_cast<double>(stamps.announceSent));
        json.AddItem("ptp_delay_resp", static_cast<double>(stamps.delayResp));
        if (ptp::mode() == ptp::Mode::Slave) {
            json.AddItem("ptp_offset_ns", static_cast<double>(stamps.slaveOffsetNs));
            json.AddItem("ptp_slave_measured", static_cast<double>(stamps.measured));
        }
        json.AddItem("ptp_frames", static_cast<double>(stamps.frames));
        if (stamps.lastPeerNs != 0) {
            char peer[24] = {};
            std::snprintf(peer, sizeof(peer), "%02x:%02x:%02x:%02x:%02x:%02x", stamps.lastPeer[0],
                          stamps.lastPeer[1], stamps.lastPeer[2], stamps.lastPeer[3],
                          stamps.lastPeer[4], stamps.lastPeer[5]);
            json.AddItem("ptp_last_peer", peer);
        }
    }
    if (server.running()) {
        const TimeReference ref = server.reference();
        json.AddItem("ntp_stratum", static_cast<double>(ref.stratum));
        json.AddItem("ntp_refid", refIdText(ref.refId, ref.stratum));
        /* Leap indicator a reply would carry now: 1 or 2 before a leap, 3 when not
         * locked, else 0. The same call the reply builder makes. */
        json.AddItem("ntp_leap",
                     static_cast<double>(leap::forReply(ref.locked, ref.leap, false)));
        /* Locked but over the dispersion gate. */
        json.AddItem("ntp_demoted", ref.demoted);
        /* Root delay and dispersion a reply would carry, before 16.16 rounding. For
         * the GPS the delay is 0 and dispersion is its error budget; for the upstream
         * both start at about 1 ms and dispersion grows with age. */
        const NtpServer::RootFigures root = server.wireRootFigures();
        json.AddItem("ntp_root_delay_us", root.delayUs);
        json.AddItem("ntp_root_dispersion_us", root.dispersionUs);
        json.AddItem("ntp_requests", static_cast<double>(server.requests()));
        const NtpServer::Counters counters = server.counters();
        const ntp_fastpath::Counters fast = ntp_fastpath::counters();
        json.AddItem("ntp_fast_drops", static_cast<double>(server.fastDrops()));
        json.AddItem("ntp_fast_depth", static_cast<double>(ntp_fastpath::depth()));
        json.AddItem("ntp_fast_pushed", static_cast<double>(fast.pushed));
        json.AddItem("ntp_fast_popped", static_cast<double>(fast.popped));
        json.AddItem("ntp_fast_max_depth", static_cast<double>(fast.maxDepth));
        json.AddItem("ntp_fast_on", server.fastPathActive() ? 1 : 0);
        const NtpServer::Profile prof = server.profile();
        json.AddItem("ntp_serve_prof_count", static_cast<double>(prof.count));
        json.AddItem("ntp_serve_prof_total_avg_us", static_cast<double>(prof.totalAvgUs));
        json.AddItem("ntp_serve_prof_ref_avg_us", static_cast<double>(prof.refAvgUs));
        json.AddItem("ntp_serve_prof_build_avg_us", static_cast<double>(prof.buildAvgUs));
        json.AddItem("ntp_serve_prof_send_avg_us", static_cast<double>(prof.sendAvgUs));
        json.AddItem("ntp_serve_prof_total_max_us", static_cast<double>(prof.totalMaxUs));
        json.AddItem("ntp_serve_prof_send_max_us", static_cast<double>(prof.sendMaxUs));
        json.AddItem("ntp_answered", static_cast<double>(counters.answered));
        json.AddItem("ntp_kod", static_cast<double>(counters.kod));
        json.AddItem("ntp_dropped", static_cast<double>(counters.dropped));
        json.AddItem("ntp_rate_per_min", counters.perMinute);
        /* The software transmit lag, and how many replies were sent with it
         * added. Only a reply that goes out through sendto() without a hardware
         * stamp gets it, so the count stays 0 while every frame is stamped. */
        json.AddItem("ntp_tx_lag_us", server.txLagUs());
        json.AddItem("ntp_tx_corrected", static_cast<double>(server.txCorrected()));
        json.AddItem("ntp_tx_scatter_us", server.txScatterUs());
        /* The ServePath term in dispersion. */
        json.AddItem("ntp_il_try", static_cast<double>(server.interleavedTried()));
        json.AddItem("ntp_il_saved", static_cast<double>(server.interleavedSaved()));
        json.AddItem("ntp_il_hit", static_cast<double>(server.interleavedHit()));
        json.AddItem("ntp_serve_bound_us", ServePath::instance().boundUs());
        json.AddItem("ntp_malformed", static_cast<double>(server.malformed()));
        json.AddItem("ntp_limited", static_cast<double>(server.limited()));
        json.AddItem("ntp_dscp", static_cast<double>(server.dscp()));
        json.AddItem("ntp_clients", static_cast<double>(counters.clients));
        {
            client_table::Meta clients;
            NtpServer::instance().clientsMeta(
                static_cast<uint32_t>(esp_timer_get_time() / 1000000), clients);
            json.AddItem("ntp_clients_tracked", static_cast<double>(clients.tracked));
            json.AddItem("ntp_clients_distinct", static_cast<double>(clients.distinct));
            json.AddItem("ntp_client_evictions", static_cast<double>(clients.evictions));
        }
        if (counters.lastServedS >= 0) {
            json.AddItem("ntp_last_served_s", counters.lastServedS);
        }
    }
}

esp_err_t NtpWebServer::metrics_get_handler(httpd_req_t *req)
{
    const Settings    &settings = Settings::instance();
    const ClockSource &arbiter  = ClockSource::instance();
    const NtpTime     &ntp      = NtpTime::instance();

    MetricsText m;

    /* What this is, how long it has been up, and whether writes are guarded. The
     * labelled families are one sample each, so they say gauge and stay inside
     * the same shape as the rest. */
    const esp_app_desc_t  *desc    = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    m.type("ntpbox_info", "gauge");
    m.out += std::format("ntpbox_info{{version=\"{}\",partition=\"{}\",reset_reason=\"{}\"}} 1\n",
                         desc != nullptr ? desc->version : "?",
                         running != nullptr ? running->label : "?", resetReasonText());
    m.gauge("ntpbox_uptime_seconds", static_cast<double>(esp_timer_get_time()) / 1e6);
    m.counter("ntpbox_boots_total", text::toNumber<unsigned>(settings.boots()).value_or(0));
    /* An image that has not been confirmed is rolled back at the next reset, so
     * this is the one firmware fact worth an alert. Absent when the partition
     * has no OTA state to read. */
    if (running != nullptr) {
        esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
        if (esp_ota_get_state_partition(running, &state) == ESP_OK) {
            m.flag("ntpbox_ota_confirmed", state == ESP_OTA_IMG_VALID);
        }
    }
    /* Memory: the free figure moves with traffic, the minimum is where it has
     * been, and the largest block is what fragmentation took away. A minimum
     * that falls and stays down is a leak. The heap_* gauges are the internal
     * pool: the fast path, the task stacks and every DMA buffer come from it.
     * PSRAM is a separate pool and does not stand in for it. */
    m.gaugeInt("ntpbox_heap_free_bytes",
               static_cast<int64_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
    m.gaugeInt("ntpbox_heap_min_free_bytes",
               static_cast<int64_t>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL)));
    m.gaugeInt("ntpbox_heap_largest_block_bytes",
               static_cast<int64_t>(
                   heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
#if CONFIG_SPIRAM
    m.gaugeInt("ntpbox_psram_free_bytes",
               static_cast<int64_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
    m.gaugeInt("ntpbox_psram_total_bytes",
               static_cast<int64_t>(heap_caps_get_total_size(MALLOC_CAP_SPIRAM)));
#endif
    m.flag("ntpbox_link_up", net_state::linkUp());
    m.flag("ntpbox_api_token_set", ApiAuth::instance().required());
    /* Bytes pushed out of the log ring: a box logging faster than 8 KB of
     * history can hold, which is what makes a crash note unreadable. */
    m.counter("ntpbox_log_dropped_bytes_total", logring::evicted());
    /* Requests on the API's own routes, and how many of them were refused. The
     * refused count climbing while the requests barely move is somebody
     * guessing at the token. */
    m.counter("ntpbox_api_requests_total", s_requests);
    m.counter("ntpbox_api_refused_total", s_refusals);

    /* Who has the clock, and whether that is the fallback. */
    m.type("ntpbox_time_owner_info", "gauge");
    m.out += std::format("ntpbox_time_owner_info{{owner=\"{}\"}} 1\n",
                         ClockSource::name(arbiter.owner()));
    m.counter("ntpbox_time_fallback_total", arbiter.engagements());
    if (arbiter.owner() != ClockOwner::Gps) {
        m.gaugeInt("ntpbox_time_fallback_age_seconds", static_cast<int64_t>(arbiter.ageS()));
    }

    /* The receiver, whatever is serving: these are what tell a box that is "up"
     * from a box that is keeping time. */
    const GpsTime::Status gps = GpsTime::instance().status();
    m.gaugeInt("ntpbox_gps_fix", gps.fixType);
    m.gaugeInt("ntpbox_gps_satellites", gps.satellites);
    m.flag("ntpbox_gps_locked", gps.locked);
    m.flag("ntpbox_gps_time_valid", gps.timeValid);
    m.flag("ntpbox_gps_fix_ok", gps.fixOk);
    m.flag("ntpbox_gps_anchored", gps.anchored);
    m.counter("ntpbox_gps_pps_total", gps.ppsCount);
    {
        pps_latency::Stats latency = {};
        if (pps_latency::stats(&latency)) {
            m.counter("ntpbox_gps_pps_latency_dropped_total", latency.dropped);
            m.counter("ntpbox_gps_pps_stamp_stalls_total", latency.stampStalls);
            m.counter("ntpbox_gps_pps_phc_stalls_total", latency.phcStalls);
        }
    }
    {
        mono::Stats monoStats = {};
        if (mono::stats(&monoStats)) {
            m.counter("ntpbox_mono_snapshot_spins_total", monoStats.snapshotSpins);
            m.counter("ntpbox_mono_snapshot_slow_reads_total", monoStats.snapshotSlowReads);
            m.counter("ntpbox_mono_slow_reads_total", monoStats.slowReads);
            m.gaugeInt("ntpbox_mono_max_snapshot_spins", monoStats.maxSnapshotSpins);
            m.gaugeInt("ntpbox_mono_max_lowhigh_loops", monoStats.maxLowHighLoops);
        }
    }
    if (gps.ppsAgeUs >= 0) {
        m.micros("ntpbox_gps_pps_age_seconds", static_cast<double>(gps.ppsAgeUs));
    }
    /* A receiver that has stopped talking reads as stale here rather than as
     * healthy: fix and sats freeze, so they cannot be trusted on their own. */
    if (gps.streamAgeMs >= 0) {
        m.gaugeInt("ntpbox_gps_stream_age_seconds", static_cast<int64_t>(gps.streamAgeMs / 1000));
    }
    m.flag("ntpbox_gps_stream_stalled", gps.streamStalled);
    m.gaugeInt("ntpbox_gps_task_silent_seconds", watchdog::stuckUs() / 1000000);
    m.counter("ntpbox_gps_stream_recoveries_total", gps.streamRecoveries);
    m.counter("ntpbox_gps_time_aids_total", gps.timeAids);
    m.counter("ntpbox_gps_frames_total", gps.frames);
    m.counter("ntpbox_gps_frames_dropped_checksum_total", gps.droppedChecksum);
    m.counter("ntpbox_gps_frames_dropped_length_total", gps.droppedLength);
    m.counter("ntpbox_gps_baud_rescans_total", gps.rescans);

    /* The UART as the module counts it, once MON-IO has answered: parity,
     * framing and overrun are a cable, a rate or a ground, not a sky. */
    if (gps.ioSeen) {
        m.counter("ntpbox_gps_uart_rx_bytes_total", gps.ioRxBytes);
        m.counter("ntpbox_gps_uart_tx_bytes_total", gps.ioTxBytes);
        m.counter("ntpbox_gps_uart_parity_total", gps.ioParity);
        m.counter("ntpbox_gps_uart_framing_total", gps.ioFraming);
        m.counter("ntpbox_gps_uart_overrun_total", gps.ioOverrun);
    }

    /* Signal and geometry: what the fix is built from. A jamming index climbing
     * while the AGC falls is an interferer rather than a poor view of the sky. */
    if (gps.cn0Used > 0) {
        m.gaugeInt("ntpbox_gps_satellites_used", gps.cn0Used);
        m.gaugeInt("ntpbox_gps_cn0_max_db_hz", gps.cn0Max);
        m.gaugeInt("ntpbox_gps_cn0_mean_db_hz", gps.cn0Mean);
    }
    if (gps.dopAgeUs >= 0) {
        m.type("ntpbox_gps_dop", "gauge");
        m.out += std::format("ntpbox_gps_dop{{dimension=\"geometric\"}} {:.3g}\n", gps.gDop);
        m.out += std::format("ntpbox_gps_dop{{dimension=\"position\"}} {:.3g}\n", gps.pDop);
        m.out += std::format("ntpbox_gps_dop{{dimension=\"horizontal\"}} {:.3g}\n", gps.hDop);
        m.out += std::format("ntpbox_gps_dop{{dimension=\"vertical\"}} {:.3g}\n", gps.vDop);
    }
    if (gps.monHwValid) {
        m.gaugeInt("ntpbox_gps_jamming_index", gps.jamInd);
        m.gaugeInt("ntpbox_gps_agc_count", gps.agcCnt);
        m.gaugeInt("ntpbox_gps_noise_per_ms", gps.noisePerMs);
    }
    /* The receiver's own error estimates, from NAV-CLOCK: what it thinks its UTC
     * is worth, and its oscillator, in ps/s converted to ppb. */
    if (gps.tAccNs > 0) {
        m.nanos("ntpbox_gps_time_accuracy_seconds", static_cast<int64_t>(gps.tAccNs));
        m.gauge("ntpbox_gps_frequency_accuracy_ppb",
                static_cast<double>(gps.fAccPsPerS) / 1000.0);
    }

    /* The servo: phase against the PPS edge, the rate estimate it steers with,
     * and how often it had to step rather than slew. A step count that climbs is
     * a clock being dragged, not steered. */
    m.nanos("ntpbox_clock_phase_error_seconds", gps.phcPhaseNs);
    m.nanos("ntpbox_clock_phase_filtered_seconds", gps.phcPhaseFiltNs);
    m.counter("ntpbox_clock_phase_steps_total", gps.phcSteps);
    m.gaugeInt("ntpbox_clock_phase_step_ppb", gps.phcSlewPpb);
    m.gaugeInt("ntpbox_clock_rate_ppb", gps.ratePpb);
    m.gaugeInt("ntpbox_clock_rate_samples", gps.rateSamples);
    m.nanos("ntpbox_gps_dispersion_seconds", gps.dispersionNs);
    m.counter("ntpbox_gps_servo_steps_total", gps.servoSteps);
    /* Clamped fits are a rate limit being hit, refused edges are ones the trust
     * test threw away: both mean the servo is fighting something. */
    m.counter("ntpbox_gps_servo_clamps_total", gps.servoClamps);
    m.counter("ntpbox_gps_edge_rejects_total", gps.edgeRejects);
    m.counter("ntpbox_gps_edge_outliers_total", gps.edgeOutliers);
    m.nanos("ntpbox_gps_stamp_jitter_seconds", gps.jitterNs);
    if (gps.qErrValid) {
        m.nanos("ntpbox_gps_quantisation_error_seconds", gps.qErrNs);
    }

    /* The antenna, and the last holdover. */
    m.flag("ntpbox_gps_antenna_short", gps.antShort);
    m.flag("ntpbox_gps_antenna_latched", gps.antLatched);
    if (gps.ppsSuppressUs > 0) {
        m.micros("ntpbox_gps_pps_suppressed_seconds", static_cast<double>(gps.ppsSuppressUs));
    }
    if (gps.lastHoldoverUs > 0) {
        m.micros("ntpbox_gps_last_holdover_seconds", static_cast<double>(gps.lastHoldoverUs));
        m.nanos("ntpbox_gps_last_holdover_error_seconds", gps.lastHoldoverErrNs);
    }

    /* u-center: while a client is attached the receiver is its, not the clock's,
     * so a bridge left open shows up as a box that stopped steering. */
    m.flag("ntpbox_gps_bridge_active", gps.bridgeActive);
    m.gaugeInt("ntpbox_gps_bridge_clients", static_cast<int64_t>(gps.bridgeClients));
    if (gps.bridgeSessions > 0) {
        m.counter("ntpbox_gps_bridge_sessions_total", gps.bridgeSessions);
        m.counter("ntpbox_gps_bridge_refused_total", gps.bridgeRefused);
        m.counter("ntpbox_gps_bridge_rx_bytes_total", gps.bridgeRx);
        m.counter("ntpbox_gps_bridge_tx_bytes_total", gps.bridgeTx);
    }

    /* The time mode and the survey behind a held position. A held position stops
     * being solved together with the clock, which is what the survey is for; the
     * metres here are the site's, not the time's. */
    m.type("ntpbox_gps_time_mode_info", "gauge");
    m.out += std::format("ntpbox_gps_time_mode_info{{mode=\"{}\"}} 1\n", gps.timeMode);
    m.flag("ntpbox_gps_hold_validated", gps.holdValidated);
    if (gps.svinValid) {
        m.gauge("ntpbox_gps_survey_elapsed_seconds", gps.svinDurS);
        m.gauge("ntpbox_gps_survey_target_seconds", gps.svinTargetS);
        m.gauge("ntpbox_gps_survey_accuracy_metres", gps.svinAccMm / 1000.0);
    }

    /* The upstream, while it is the one serving. */
    if (arbiter.owner() == ClockOwner::Upstream) {
        m.flag("ntpbox_upstream_locked", arbiter.upstreamLocked());
        m.flag("ntpbox_upstream_reachable", ntp.upstreamReachable());
        if (ntp.lastSync() != 0) {
            m.gaugeInt("ntpbox_upstream_last_sync_seconds", static_cast<int64_t>(ntp.lastSync()));
        }
    }

    /* Hardware stamps: zero counts mean every stamp is software. */
    const ptp::Stats stamps = ptp::stats();
    m.flag("ntpbox_phc_hardware", ptp::hardware());
    m.counter("ntpbox_hw_rx_stamps_total", stamps.rxStamps);
    m.counter("ntpbox_hw_tx_stamps_total", stamps.txStamps);
    m.counter("ntpbox_hw_tx_missing_total", stamps.txMissing);
    m.counter("ntpbox_hw_tx_errors_total", stamps.txErrors);

    /* PTP, when it is running: frames by kind, and the offset as a slave. */
    m.type("ntpbox_ptp_info", "gauge");
    m.out += std::format("ntpbox_ptp_info{{mode=\"{}\"}} 1\n", ptp::modeText(ptp::mode()));
    if (ptp::mode() != ptp::Mode::Off) {
        m.counter("ntpbox_ptp_frames_total", stamps.frames);
        m.counter("ntpbox_ptp_sync_sent_total", stamps.syncSent);
        m.counter("ntpbox_ptp_announce_sent_total", stamps.announceSent);
        m.counter("ntpbox_ptp_delay_resp_total", stamps.delayResp);
        if (ptp::mode() == ptp::Mode::Slave) {
            m.nanos("ntpbox_ptp_slave_offset_seconds", stamps.slaveOffsetNs);
            m.counter("ntpbox_ptp_slave_measured_total", stamps.measured);
        }
    }

    /* Serving, with the same figures a reply would carry. */
    const NtpServer &server = NtpServer::instance();
    m.flag("ntpbox_ntp_serving", server.running());
    if (server.running()) {
        const TimeReference ref = server.reference();
        m.gaugeInt("ntpbox_ntp_stratum", ref.stratum);
        m.gaugeInt("ntpbox_ntp_leap", leap::forReply(ref.locked, ref.leap, false));
        m.flag("ntpbox_ntp_demoted", ref.demoted);
        const NtpServer::RootFigures root = server.wireRootFigures();
        m.micros("ntpbox_ntp_root_delay_seconds", root.delayUs);
        m.micros("ntpbox_ntp_root_dispersion_seconds", root.dispersionUs);
        m.counter("ntpbox_ntp_requests_total", server.requests());
        const NtpServer::Counters counters = server.counters();
        const ntp_fastpath::Counters fast = ntp_fastpath::counters();
        m.counter("ntpbox_ntp_fast_dropped_total", server.fastDrops());
        m.gaugeInt("ntpbox_ntp_fast_depth", static_cast<int64_t>(ntp_fastpath::depth()));
        m.counter("ntpbox_ntp_fast_pushed_total", fast.pushed);
        m.counter("ntpbox_ntp_fast_popped_total", fast.popped);
        m.gaugeInt("ntpbox_ntp_fast_max_depth", static_cast<int64_t>(fast.maxDepth));
        const NtpServer::Profile prof = server.profile();
        m.counter("ntpbox_ntp_serve_prof_requests_total", prof.count);
        m.gaugeInt("ntpbox_ntp_serve_prof_total_avg_us", prof.totalAvgUs);
        m.gaugeInt("ntpbox_ntp_serve_prof_ref_avg_us", prof.refAvgUs);
        m.gaugeInt("ntpbox_ntp_serve_prof_build_avg_us", prof.buildAvgUs);
        m.gaugeInt("ntpbox_ntp_serve_prof_send_avg_us", prof.sendAvgUs);
        m.gaugeInt("ntpbox_ntp_serve_prof_total_max_us", prof.totalMaxUs);
        m.gaugeInt("ntpbox_ntp_serve_prof_send_max_us", prof.sendMaxUs);
        m.counter("ntpbox_ntp_answered_total", counters.answered);
        m.counter("ntpbox_ntp_kod_total", counters.kod);
        m.counter("ntpbox_ntp_dropped_total", counters.dropped);
        m.gaugeInt("ntpbox_ntp_clients", counters.clients);
        {
            client_table::Meta clients;
            NtpServer::instance().clientsMeta(
                static_cast<uint32_t>(esp_timer_get_time() / 1000000), clients);
            m.gaugeInt("ntpbox_ntp_clients_tracked", clients.tracked);
            m.gaugeInt("ntpbox_ntp_clients_distinct", clients.distinct);
            m.counter("ntpbox_ntp_client_evictions_total", clients.evictions);
            m.counter("ntpbox_ntp_client_events_dropped_total", clients.event_dropped);
            m.counter("ntpbox_ntp_client_events_coalesced_total", clients.event_coalesced);
        }
        m.gauge("ntpbox_ntp_rate_per_minute", counters.perMinute);
        /* The transmit correction, and the ServePath term in dispersion. */
        m.micros("ntpbox_ntp_tx_lag_seconds", server.txLagUs());
        m.micros("ntpbox_ntp_tx_scatter_seconds", server.txScatterUs());
        m.counter("ntpbox_ntp_tx_corrected_total", server.txCorrected());
        m.micros("ntpbox_ntp_serve_bound_seconds", ServePath::instance().boundUs());
        m.counter("ntpbox_ntp_interleaved_tried_total", server.interleavedTried());
        m.counter("ntpbox_ntp_interleaved_saved_total", server.interleavedSaved());
        m.counter("ntpbox_ntp_interleaved_hit_total", server.interleavedHit());
        m.counter("ntpbox_ntp_malformed_total", server.malformed());
        m.counter("ntpbox_ntp_limited_total", server.limited());
        m.gaugeInt("ntpbox_ntp_dscp", static_cast<int64_t>(server.dscp()));
    }

    httpd_resp_set_type(req, "text/plain; version=0.0.4; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, m.out.c_str(), static_cast<ssize_t>(m.out.size()));
}

namespace {
struct DebugSpin {
    uint32_t   ms;
    bool       useMono;
    uint32_t   count;
    TaskHandle_t waiter;
};

void debugSpinTask(void *arg)
{
    auto *spin = static_cast<DebugSpin *>(arg);
    const int64_t endUs = esp_timer_get_time() + static_cast<int64_t>(spin->ms) * 1000;
    uint32_t hits = 0;
    while (esp_timer_get_time() < endUs) {
        if (spin->useMono) {
            (void)mono::nowNs();
        } else {
            (void)esp_timer_get_time();
        }
        ++hits;
    }
    spin->count = hits;
    xTaskNotifyGive(spin->waiter);
    vTaskDelete(nullptr);
}
}  // namespace

esp_err_t NtpWebServer::debug_spin_get_handler(httpd_req_t *req)
{
    uint32_t ms = 5000;
    bool     useMono = false;
    char     query[96];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char value[16];
        if (httpd_query_key_value(query, "ms", value, sizeof(value)) == ESP_OK) {
            if (const auto asked = text::toNumber<uint32_t>(value); asked && *asked <= 30000) {
                ms = *asked;
            }
        }
        if (httpd_query_key_value(query, "mono", value, sizeof(value)) == ESP_OK &&
            value[0] == '1') {
            useMono = true;
        }
    }
    DebugSpin spin{ms, useMono, 0, xTaskGetCurrentTaskHandle()};
    if (xTaskCreatePinnedToCore(debugSpinTask, "debug_spin", 3072, &spin, 5, nullptr,
                                cores::kWork) != pdPASS) {
        return sendJsonError(req, 500, "cannot start spin task");
    }
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ms + 2000));
    JsonWrapper doc;
    doc.AddItem("core", xPortGetCoreID());
    doc.AddItem("ms", ms);
    doc.AddItem("mono", useMono);
    doc.AddItem("count", static_cast<double>(spin.count));
    return sendJson(req, doc, 200);
}

esp_err_t NtpWebServer::clients_get_handler(httpd_req_t *req)
{
    unsigned top = 64;
    char     query[96];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char value[16];
        if (httpd_query_key_value(query, "top", value, sizeof(value)) == ESP_OK) {
            if (const auto asked = text::toNumber<unsigned>(value);
                asked && *asked <= client_table::kSlots) {
                top = *asked;
            }
        }
    }
    if (top == 0) {
        top = static_cast<unsigned>(client_table::kSlots);
    }

    /* The copy is the whole table (832 KB at 8,000 entries), so it comes from
     * PSRAM; the internal heap only takes it when PSRAM is absent. free()
     * releases either, because ESP-IDF routes it through heap_caps_free(). */
    client_table::Entry *entries = static_cast<client_table::Entry *>(
        heap_caps_malloc(sizeof(client_table::Entry) * client_table::kSlots,
                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (entries == nullptr) {
        entries = static_cast<client_table::Entry *>(
            std::malloc(sizeof(client_table::Entry) * client_table::kSlots));
    }
    if (entries == nullptr) {
        return sendJsonError(req, 500, "out of memory");
    }
    client_table::Meta meta;
    const size_t copied = NtpServer::instance().clientsRead(
        entries, client_table::kSlots,
        static_cast<uint32_t>(esp_timer_get_time() / 1000000), meta);
    std::sort(entries, entries + copied,
              [](const client_table::Entry &a, const client_table::Entry &b) {
                  if (a.minute_requests != b.minute_requests) {
                      return a.minute_requests > b.minute_requests;
                  }
                  if (a.requests != b.requests) {
                      return a.requests > b.requests;
                  }
                  return a.last_s > b.last_s;
              });
    const size_t show = copied < top ? copied : top;
    const uint32_t minute = meta.uptime_s / 60;

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    std::string body;
    body.reserve(4096);
    body += std::format(
        "{{\"epoch\":\"{:08x}\",\"seq\":{},\"uptime_s\":{},\"window_s\":{},"
        "\"table_slots\":{},\"tracked\":{},\"active\":{},\"distinct\":{},\"evictions\":{},"
        "\"top\":{},\"totals\":{{\"requests\":{},\"answered\":{},\"kod\":{},\"limited\":{},"
        "\"malformed\":{},\"malformed_short\":{},\"malformed_v1\":{},"
        "\"malformed_version\":{},\"malformed_mode\":{},\"failed\":{},\"control\":{}}},"
        "\"clients\":[",
        meta.epoch, meta.seq, meta.uptime_s, client_table::kWindowS,
        static_cast<unsigned>(client_table::kSlots), meta.tracked, meta.active, meta.distinct,
        meta.evictions, top, meta.totals.requests, meta.totals.answered, meta.totals.kod,
        meta.totals.limited, meta.totals.malformed, meta.totals.malformed_short,
        meta.totals.malformed_v1, meta.totals.malformed_version, meta.totals.malformed_mode,
        meta.totals.failed, meta.totals.control);
    for (size_t i = 0; i < show; ++i) {
        if (i != 0) {
            body += ',';
        }
        body += clientRowJson(entries[i], minute);
        if (body.size() >= 4096) {
            const esp_err_t err = httpd_resp_send_chunk(req, body.c_str(), body.size());
            if (err != ESP_OK) {
                std::free(entries);
                return err;
            }
            body.clear();
        }
    }
    body += "]}";
    const esp_err_t err = httpd_resp_send_chunk(req, body.c_str(), body.size());
    std::free(entries);
    if (err != ESP_OK) {
        return err;
    }
    return httpd_resp_send_chunk(req, nullptr, 0);
}

esp_err_t NtpWebServer::clients_events_get_handler(httpd_req_t *req)
{
    static client_table::Event s_events[64];

    uint64_t since = 0;
    char     query[96];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char value[32];
        if (httpd_query_key_value(query, "since", value, sizeof(value)) == ESP_OK) {
            if (const auto asked = text::toNumber<uint64_t>(value)) {
                since = *asked;
            }
        }
    }

    client_table::EventMeta meta;
    const size_t got = NtpServer::instance().clientsEvents(
        since, s_events, sizeof(s_events) / sizeof(s_events[0]), meta);
    client_table::Meta table;
    NtpServer::instance().clientsMeta(
        static_cast<uint32_t>(esp_timer_get_time() / 1000000), table);

    std::string body;
    body.reserve(384 + got * 220);
    body += std::format(
        "{{\"epoch\":\"{:08x}\",\"seq\":{},\"uptime_s\":{},\"since\":{},"
        "\"first_seq\":{},\"last_seq\":{},\"next_seq\":{},\"dropped\":{},"
        "\"coalesced\":{},\"remaining\":{},\"gap\":{},\"window_s\":{},\"table_slots\":{},"
        "\"tracked\":{},\"active\":{},\"distinct\":{},\"evictions\":{},"
        "\"totals\":{{\"requests\":{},\"answered\":{},\"kod\":{},\"limited\":{},"
        "\"malformed\":{},\"malformed_short\":{},\"malformed_v1\":{},"
        "\"malformed_version\":{},\"malformed_mode\":{},\"failed\":{},\"control\":{}}},"
        "\"events\":[",
        table.epoch, table.seq, table.uptime_s, since, meta.oldest_seq, meta.last_seq,
        meta.next_seq, meta.dropped, meta.coalesced, meta.remaining, meta.gap,
        client_table::kWindowS, static_cast<unsigned>(client_table::kSlots), table.tracked,
        table.active, table.distinct, table.evictions, table.totals.requests,
        table.totals.answered, table.totals.kod, table.totals.limited, table.totals.malformed,
        table.totals.malformed_short, table.totals.malformed_v1,
        table.totals.malformed_version, table.totals.malformed_mode, table.totals.failed,
        table.totals.control);
    const uint32_t minute = table.uptime_s / 60;
    for (size_t i = 0; i < got; ++i) {
        const client_table::Event &event = s_events[i];
        if (i != 0) {
            body += ',';
        }
        body += std::format("{{\"seq\":{},\"first_seq\":{},\"updates\":{}", event.seq,
                            event.first_seq, event.updates);
        if (event.has_evicted != 0) {
            body += std::format(",\"evicted\":\"{}\"", clientAddressText(event.evicted));
        }
        body += ",\"client\":";
        body += clientRowJson(event.entry, minute);
        body += '}';
    }
    body += "]}";

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body.c_str(), body.size());
}

esp_err_t NtpWebServer::config_get_handler(httpd_req_t *req)
{
    return sendJson(req, Settings::instance().toJson(), 200);
}

esp_err_t NtpWebServer::config_post_handler(httpd_req_t *req)
{
    /* Reads a JSON object body (4 KB cap), sending the error reply itself. */
    JsonWrapper doc;
    if (!readJsonBodyTimed(req, doc)) {
        return ESP_FAIL;
    }

    const std::string caller = callerAddress(req);

    Settings &settings = Settings::instance();

    /* Read, apply and save as one transaction, so a concurrent POST cannot
     * install a stale snapshot last. Scoped: afterChange() takes NtpTime's
     * switch lock, which the GPS task holds while it reads settings, so holding
     * this one across it would invert the order and can deadlock. */
    std::string hostname_before;
    bool        logChanged = false;
    {
        Settings::Guard guard;

        hostname_before = settings.hostname();

        /* Only write NVS when something changed. */
        const std::string before = settings.toJson().ToString();
        if (!settings.applyJson(doc)) {
            /* Nothing was applied; the reason is in the log line. */
            return sendJsonError(req, 400, "a value was rejected; nothing changed");
        }

        /* Here rather than in an onChange hook, which also runs at boot before lwIP. */
        logChanged = doc.ContainsField("logHost") || doc.ContainsField("logPort");
        if (settings.toJson().ToString() != before) {
            settings.save();
        }
        settings.log();
    }

    /* Shared with the console, so changes apply now and in the same order. */
    config_apply::afterChange(hostname_before, logChanged);
    ESP_LOGI(TAG, "POST /config from %s", caller.c_str());

    return sendJson(req, settings.toJson(), 200);
}

esp_err_t NtpWebServer::config_reset_post_handler(httpd_req_t *req)
{
    const std::string caller = callerAddress(req);

    Settings   &settings = Settings::instance();
    std::string hostname_before;
    {
        Settings::Guard guard;
        hostname_before = settings.hostname();
        /* The network and serving configuration goes back to defaults; the survey,
         * the delays and the receiver's other measurements stay, since they cannot
         * be recovered without going back to site. */
        settings.resetToDefaultsKeepingCalibration(); /* fires the tz change callback */
        settings.save();
        settings.log();
    }
    config_apply::afterChange(hostname_before, true);
    ESP_LOGW(TAG, "POST /config/reset from %s: back to compiled-in defaults", caller.c_str());

    JsonWrapper resp;
    resp.AddItem("status", "reset");
    return sendJson(req, resp, 200);
}

/* POST /ntp/txlag {"enabled":true|false}: switch the sendto() path's transmit
 * correction off, to measure the raw sendto() delay. */
esp_err_t NtpWebServer::txlag_post_handler(httpd_req_t *req)
{
    JsonWrapper doc;
    if (!readJsonBodyTimed(req, doc)) {
        return ESP_FAIL;
    }

    bool enabled = true;
    if (!doc.GetField("enabled", enabled)) {
        return sendJsonError(req, 400, "expected {\"enabled\": true|false}");
    }

    TxLag &lag = TxLag::instance();
    lag.setEnabled(enabled);
    ESP_LOGW(TAG, "POST /ntp/txlag from %s: transmit correction %s", callerAddress(req).c_str(),
             enabled ? "on" : "off");

    JsonWrapper resp;
    resp.AddItem("enabled", lag.enabled());
    return sendJson(req, resp, 200);
}

esp_err_t NtpWebServer::sync_post_handler(httpd_req_t *req)
{
    const std::string caller   = callerAddress(req);
    const Settings   &settings = Settings::instance();

    /* The GPS is not polled, so while it is serving this reports its state
     * instead of forcing a poll. off/dhcp/static always use the client below. */
    const Settings::TimeSource configured = settings.timeSource();
    const bool                 gpsServing = configured == Settings::TimeSource::Gps ||
                            (configured == Settings::TimeSource::Auto &&
                             ClockSource::instance().owner() != ClockOwner::Upstream);
    if (gpsServing) {
        const GpsTime::Status gps = GpsTime::instance().status();
        if (!gps.locked) {
            ESP_LOGW(TAG, "POST /ntp/sync from %s: no GPS lock", caller.c_str());
            return sendJsonError(req, 504, "no GPS fix with PPS: the clock is not disciplined");
        }

        const std::string now = isoTimestamp(time(nullptr));
        JsonWrapper       doc;
        doc.AddItem("synced", true);
        doc.AddItem("time", now);
        doc.AddItem("source", "gps");
        doc.AddItem("gps_fix", static_cast<double>(gps.fixType));
        doc.AddItem("gps_sats", static_cast<double>(gps.satellites));
        ESP_LOGI(TAG, "POST /ntp/sync from %s: %s (GPS, %u satellites)", caller.c_str(),
                 now.c_str(), gps.satellites);
        return sendJson(req, doc, 200);
    }

    NtpTime        &ntp = NtpTime::instance();
    const esp_err_t err = ntp.syncNow(pdMS_TO_TICKS(kSyncWaitMs));
    if (err == ESP_ERR_INVALID_STATE) {
        return sendJsonError(req, 409, "no time source: set timeSource to dhcp, static or gps");
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "POST /ntp/sync from %s: %s", caller.c_str(), esp_err_to_name(err));
        return sendJsonError(req, 504, "no time sync from the upstream server");
    }

    const std::string now = isoTimestamp(time(nullptr));

    JsonWrapper doc;
    doc.AddItem("synced", true);
    doc.AddItem("time", now);
    if (const std::optional<std::string> upstream = ntp.upstreamName()) {
        doc.AddItem("ntp_server", *upstream);
    }
    ESP_LOGI(TAG, "POST /ntp/sync from %s: %s", caller.c_str(), now.c_str());

    return sendJson(req, doc, 200);
}

esp_err_t NtpWebServer::gps_pps_post_handler(httpd_req_t *req)
{
    /* Holdover test: the PPS line is soldered on, so the interrupt ignores
     * edges for a while. /healthz reports the time left. */
    JsonWrapper doc;
    if (!readJsonBodyTimed(req, doc)) {
        return ESP_FAIL;
    }

    int seconds = 0;
    if (!doc.GetField("suppress_s", seconds) || seconds < 0 ||
        seconds > GpsTime::kMaxSuppressS) {
        return sendJsonError(req, 400, "suppress_s out of range, or 0 to end the test");
    }

    const std::string     caller  = callerAddress(req);
    const uint32_t        applied = GpsTime::instance().suppressPps(static_cast<uint32_t>(seconds));
    const GpsTime::Status gps     = GpsTime::instance().status();

    JsonWrapper resp;
    resp.AddItem("pps_suppressed_s", static_cast<double>(applied));
    resp.AddItem("locked", gps.locked);
    resp.AddItem("stratum", static_cast<double>(NtpServer::instance().reference().stratum));
    resp.AddItem("holdover_s", static_cast<double>(gps.ppsAgeUs > 0 ? gps.ppsAgeUs / 1000000 : 0));
    ESP_LOGW(TAG, "POST /gps/pps from %s: suppress_s=%u", caller.c_str(),
             static_cast<unsigned>(applied));
    return sendJson(req, resp, 200);
}

esp_err_t NtpWebServer::gps_samples_get_handler(httpd_req_t *req)
{
    /* GET /gps/samples?since=<seq>&max=<n>. since=0 starts from the oldest record.
     * `lost` is how many records fell out of the ring before the cursor. */
    uint32_t since = 0;
    size_t   max   = 120;
    char     buf[96];
    if (httpd_req_get_url_query_len(req) > 0 &&
        httpd_req_get_url_query_str(req, buf, sizeof(buf)) == ESP_OK) {
        char value[16];
        if (httpd_query_key_value(buf, "since", value, sizeof(value)) == ESP_OK) {
            if (const auto asked = text::toNumber<uint32_t>(value)) {
                since = *asked;
            }
        }
        if (httpd_query_key_value(buf, "max", value, sizeof(value)) == ESP_OK) {
            if (const auto asked = text::toNumber<unsigned>(value);
                asked && *asked > 0 && *asked <= kSamplePage) {
                max = *asked;
            }
        }
    }

    static GpsTime::Sample page[kSamplePage];
    uint32_t               first = 0;
    uint32_t               last  = 0;
    uint32_t               lost  = 0;
    const size_t got = GpsTime::instance().drainSamples(since, page, max, first, last, lost);

    /* Arrays of nine fields, built by hand: much smaller than named objects. The
     * ninth is the dispersion stated for that second. */
    std::string body;
    body.reserve(got * 82 + 128);
    body += std::format("{{\"firstSeq\":{},\"lastSeq\":{},\"lost\":{},\"samples\":[", first, last,
                        lost);
    for (size_t i = 0; i < got; ++i) {
        const GpsTime::Sample &s = page[i];
        if (i != 0) {
            body += ',';
        }
        body += std::format("[{},{},{},{},{},{},{},{},{}]", s.seq, s.epoch,
                            s.kind == 0 ? s.offsetNs : 0, s.ratePpb, s.jitterNs, s.flags, s.sats,
                            s.kind, s.dispersionNs);
    }
    body += "]}";

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body.c_str(), body.size());
}

/* The receiver diagnostics. /gps/info sends the keys in kPolled; /gps/bench
 * sends everything. */
static void emitGpsInfo(const GpsTime::Status &gps, JsonWrapper &doc)
{
    /* Who owns the clock, which the offsets below are measured against. */
    const ClockSource &arbiter = ClockSource::instance();
    doc.AddItem("time_owner", ClockSource::name(arbiter.owner()));
    doc.AddItem("gps_fallback", arbiter.owner() != ClockOwner::Gps);

    if (!gps.moduleId.empty()) {
        doc.AddItem("module", gps.moduleId);
    }
    doc.AddItem("ant_cfg", gps.antCfgRejected ? "rejected"
                           : gps.antCfgAcked  ? "accepted"
                                              : "silent");
    doc.AddItem("tp5_ok", !gps.tp5Rejected);
    doc.AddItem("timtp", gps.timTpRejected ? "rejected" : gps.timTpAcked ? "accepted" : "silent");

    doc.AddItem("offset_us", static_cast<double>(gps.offsetUs));
    doc.AddItem("offset_ns", static_cast<double>(gps.offsetNs));
    doc.AddItem("slew_lag_ns", static_cast<double>(gps.slewLagNs));
    doc.AddItem("pps_ptp_ns", static_cast<double>(gps.ppsPtpNs));
    doc.AddItem("phc_mono_delta_ns", static_cast<double>(gps.phcMonoDeltaNs));
    doc.AddItem("anchor_mono_ns", static_cast<double>(gps.anchorMonoNs));
    doc.AddItem("anchor_phc_ns", static_cast<double>(gps.anchorPhcNs));
    doc.AddItem("phc_phase_ns", static_cast<double>(gps.phcPhaseNs));
    doc.AddItem("phc_phase_filt_ns", static_cast<double>(gps.phcPhaseFiltNs));
    doc.AddItem("phc_steps", static_cast<double>(gps.phcSteps));
    doc.AddItem("phc_slew_ppb", static_cast<double>(gps.phcSlewPpb));
    doc.AddItem("rate_ppm", static_cast<double>(gps.ratePpb) / 1000.0);
    doc.AddItem("rate_n", static_cast<double>(gps.rateSamples));
    doc.AddItem("fit_us", static_cast<double>(gps.fitUs));
    doc.AddItem("bridge_active", gps.bridgeActive);
    doc.AddItem("bridge_clients", static_cast<double>(gps.bridgeClients));
    doc.AddItem("bridge_sessions", static_cast<double>(gps.bridgeSessions));
    doc.AddItem("bridge_refused", static_cast<double>(gps.bridgeRefused));
    doc.AddItem("bridge_dropped_crc", static_cast<double>(gps.bridgeDroppedCrc));
    doc.AddItem("bridge_rx", static_cast<double>(gps.bridgeRx));
    doc.AddItem("bridge_tx", static_cast<double>(gps.bridgeTx));
    doc.AddItem("bridge_end", gps.bridgeEnd);
    doc.AddItem("bridge_last", gps.bridgeLast);
    doc.AddItem("gnss", gps.gnss);
    doc.AddItem("gnss_cfg", gps.gnssCfg);
    doc.AddItem("time_mode", gps.timeMode);
    if (gps.svinAgeS >= 0) {
        doc.AddItem("svin_dur_s", gps.svinDurS);
        doc.AddItem("svin_acc_mm", gps.svinAccMm);
        doc.AddItem("svin_var_mm2", gps.svinVarMm2);
        doc.AddItem("svin_obs", gps.svinObs);
        doc.AddItem("svin_mean_x_cm", static_cast<double>(gps.svinMeanCm[0]));
        doc.AddItem("svin_mean_y_cm", static_cast<double>(gps.svinMeanCm[1]));
        doc.AddItem("svin_mean_z_cm", static_cast<double>(gps.svinMeanCm[2]));
        doc.AddItem("svin_target_s", gps.svinTargetS);
        doc.AddItem("svin_limit_mm", gps.svinLimitMm);
        doc.AddItem("svin_valid", gps.svinValid);
        doc.AddItem("svin_age_s", gps.svinAgeS);
        doc.AddItem("hold_validated", gps.holdValidated);
    }
    if (gps.locked) {
        doc.AddItem("dispersion_us", static_cast<double>(gps.dispersionNs) / 1000.0);
        doc.AddItem("lock_window_s", static_cast<double>(gps.lockWindowUs) / 1000000);
        /* Present only while the pulse position is unobserved. */
        if (gps.pulseUnobservedNs > 0) {
            doc.AddItem("pulse_unobserved_us", static_cast<double>(gps.pulseUnobservedNs) / 1000.0);
        }
    }
    /* Our stamping jitter from the rate fit; does not need TIM-TP. */
    doc.AddItem("tp_jitter_ns", static_cast<double>(gps.jitterNs));
    /* Edge-to-frame delay, against kPairWindowUs; the maximum is the one to read. */
    if (gps.pairAgeS >= 0) {
        doc.AddItem("pair_age_us", static_cast<double>(gps.pairAgeUs));
        doc.AddItem("pair_age_max_us", static_cast<double>(gps.pairAgeMaxUs));
        doc.AddItem("pair_age_s", gps.pairAgeS);
    }
    if (gps.tosCfg != 0) {
        doc.AddItem("tos_cfg", gps.tosCfg == 1 ? "accepted" : "rejected");
    }
    if (gps.tosFlags != 0) {
        doc.AddItem("tos_locked", (gps.tosFlags & (1u << 13)) != 0);
        doc.AddItem("tos_coherent", (gps.tosFlags & (1u << 12)) != 0);
        doc.AddItem("tos_utc_offset_ns", static_cast<double>(gps.tosUtcOffsetNs));
        doc.AddItem("tos_utc_unc_ns", static_cast<double>(gps.tosUtcUncNs));
    }
    doc.AddItem("tp5_cable_ns", static_cast<double>(gps.tp5CableNs));
    doc.AddItem("tp5_user_ns", static_cast<double>(gps.tp5UserNs));
    doc.AddItem("tp5_flags", static_cast<double>(gps.tp5Flags));
    doc.AddItem("tp5_period_us", static_cast<double>(gps.tp5PeriodUs));
    doc.AddItem("tp5_ratio", static_cast<double>(gps.tp5Ratio));
    if (gps.rateCfg != 0) {
        doc.AddItem("rate_cfg", gps.rateCfg == 1 ? "accepted" : "rejected");
    }
    if (gps.nav5Cfg != 0) {
        doc.AddItem("nav5_cfg", gps.nav5Cfg == 1 ? "accepted" : "rejected");
    }
    doc.AddItem("timtp_tim_replies", static_cast<double>(gps.timTpTimN));
    doc.AddItem("timtp_nav_replies", static_cast<double>(gps.timTpNavN));
    if (gps.timTpCount != 0) {
        if (gps.qErrValid) {
            doc.AddItem("tp_qerr_ns", static_cast<double>(gps.qErrNs));
        }
        doc.AddItem("tp_on_second", gps.pulseOnSecond);
        /* The pulse's offset in its second, per TIM-TP. */
        doc.AddItem("tp_offset_ns", static_cast<double>(gps.pulseOffsetNs));
        /* The same epoch's milliseconds on the GPS time base; should agree with
         * pvt_nano_ns, since GPS and UTC differ by whole seconds. */
        doc.AddItem("pvt_itow_ms", static_cast<double>(gps.pvtItowMs % 1000));
        /* bit 0 time base (0 GNSS, 1 UTC), bit 1 UTC available, bit 4 qErr invalid. */
        doc.AddItem("timtp_flags", static_cast<double>(gps.timTpFlags));
    }

    /* Servo counters and root delay (0). */
    doc.AddItem("root_delay_ns", static_cast<double>(gps.rootDelayNs));
    doc.AddItem("servo_steps", static_cast<double>(gps.servoSteps));
    doc.AddItem("servo_clamps", static_cast<double>(gps.servoClamps));
    doc.AddItem("edge_spikes", static_cast<double>(gps.edgeSpikes));
    doc.AddItem("edge_outliers", static_cast<double>(gps.edgeOutliers));
    doc.AddItem("status_seq", static_cast<double>(gps.snapshotSeq));
    doc.AddItem("status_age_ms", static_cast<double>(gps.snapshotAgeUs) / 1000.0);
    /* Refused edges, and whether the newest passed. */
    doc.AddItem("edge_rejects", static_cast<double>(gps.edgeRejects));
    doc.AddItem("last_edge_trusted", gps.lastEdgeTrusted);
    doc.AddItem("tie_max_ns", gps.tieMaxNs);
    doc.AddItem("tie_rms_ns", gps.tieRmsNs);
    /* PPS interrupt latency from the GPTimer capture; min is the fixed path. */
    pps_latency::Stats latency = {};
    if (pps_latency::stats(&latency)) {
        doc.AddItem("pps_latency_last_ns", static_cast<double>(latency.lastNs));
        doc.AddItem("pps_latency_min_ns", static_cast<double>(latency.minNs));
        doc.AddItem("pps_latency_max_ns", static_cast<double>(latency.maxNs));
        doc.AddItem("pps_latency_edges", static_cast<double>(latency.edges));
        doc.AddItem("pps_latency_unmatched", static_cast<double>(latency.unmatched));
        doc.AddItem("pps_latency_dropped", static_cast<double>(latency.dropped));
        doc.AddItem("pps_latency_stamp_stalls", static_cast<double>(latency.stampStalls));
        doc.AddItem("pps_latency_phc_stalls", static_cast<double>(latency.phcStalls));
        doc.AddItem("pps_latency_stamp_span_ns", static_cast<double>(latency.lastStampSpanNs));
        doc.AddItem("pps_latency_phc_span_ns", static_cast<double>(latency.lastPhcSpanNs));
        doc.AddItem("pps_latency_stamp_span_min_ns", static_cast<double>(latency.minStampSpanNs));
        doc.AddItem("pps_latency_phc_span_min_ns", static_cast<double>(latency.minPhcSpanNs));
        doc.AddItem("pps_latency_last_stamp_stall_span_ns",
                    static_cast<double>(latency.lastStampStallSpanNs));
        doc.AddItem("pps_latency_last_phc_stall_span_ns",
                    static_cast<double>(latency.lastPhcStallSpanNs));
        doc.AddItem("pps_latency_max_stamp_span_ns", static_cast<double>(latency.maxStampSpanNs));
        doc.AddItem("pps_latency_max_phc_span_ns", static_cast<double>(latency.maxPhcSpanNs));
        /* The two floors, and this edge's corrections, so the difference
         * between the served-time anchors can be read off. */
        doc.AddItem("pps_stamp_floor_ns", static_cast<double>(latency.stampFloorNs));
        doc.AddItem("pps_phc_floor_ns", static_cast<double>(latency.phcFloorNs));
        doc.AddItem("pps_stamp_trim_ns", static_cast<double>(latency.lastStampTrimNs));
        doc.AddItem("pps_phc_late_ns", static_cast<double>(latency.lastPhcLateNs));
        doc.AddItem("pps_phc_read_ns", static_cast<double>(latency.lastPhcReadNs));
        doc.AddItem("pps_phc_read_min_ns", static_cast<double>(latency.phcReadMinNs));
        doc.AddItem("pps_phc_read_max_ns", static_cast<double>(latency.phcReadMaxNs));
        doc.AddItem("pps_phc_read_hist",
                    std::format("{}/{}/{}/{}/{}/{}", latency.phcReadHist[0],
                                latency.phcReadHist[1], latency.phcReadHist[2],
                                latency.phcReadHist[3], latency.phcReadHist[4],
                                latency.phcReadHist[5]));
        /* What NVS holds as far as this boot knows, what it was seeded with,
         * what this boot reaches on its own, and how many times the floors have
         * been saved. Equal stored figures on two consecutive boots mean this
         * boot kept the last calibration. storedNs below seedNs means this boot
         * has since found a faster path. */
        doc.AddItem("pps_floor_seeded", latency.seeded);
        doc.AddItem("pps_floor_writes", static_cast<double>(latency.writes));
        doc.AddItem("pps_floor_stored_stamp_ns", static_cast<double>(latency.storedStampNs));
        doc.AddItem("pps_floor_stored_phc_ns", static_cast<double>(latency.storedPhcNs));
        doc.AddItem("pps_floor_seed_stamp_ns", static_cast<double>(latency.seedStampNs));
        doc.AddItem("pps_floor_seed_phc_ns", static_cast<double>(latency.seedPhcNs));
        doc.AddItem("pps_floor_seen_stamp_ns", static_cast<double>(latency.seenStampNs));
        doc.AddItem("pps_floor_seen_phc_ns", static_cast<double>(latency.seenPhcNs));
        doc.AddItem("pps_latency_hist",
                    std::format("{}/{}/{}/{}/{}/{}", latency.hist[0], latency.hist[1],
                                latency.hist[2], latency.hist[3], latency.hist[4],
                                latency.hist[5]));
    }
    mono::Stats monoStats = {};
    if (mono::stats(&monoStats)) {
        doc.AddItem("mono_reads", static_cast<double>(monoStats.reads));
        doc.AddItem("mono_snapshot_spins", static_cast<double>(monoStats.snapshotSpins));
        doc.AddItem("mono_max_snapshot_spins", static_cast<double>(monoStats.maxSnapshotSpins));
        doc.AddItem("mono_snapshot_slow_reads",
                    static_cast<double>(monoStats.snapshotSlowReads));
        doc.AddItem("mono_lowhigh_loops", static_cast<double>(monoStats.lowHighLoops));
        doc.AddItem("mono_slow_reads", static_cast<double>(monoStats.slowReads));
        doc.AddItem("mono_max_lowhigh_loops", static_cast<double>(monoStats.maxLowHighLoops));
    }
    /* NAV-PVT's offset into its second. */
    doc.AddItem("pvt_nano_ns", gps.pvtNanoNs);
    doc.AddItem("pulse_offset_ns", gps.pulseOffsetNs);
    doc.AddItem("pulse_on_second", gps.pulseOnSecond);
    doc.AddItem("hold_wanted", gps.holdWanted);
    doc.AddItem("hold_assert_in_s", gps.holdAssertInS);
    doc.AddItem("hold_ready", gps.holdReady);
    doc.AddItem("last_edge_age_ms", gps.lastEdgeAgeMs);

    /* Each with its age, so a message that stops shows as a growing age. */
    if (gps.dopAgeUs >= 0) {
        doc.AddItem("gdop", static_cast<double>(gps.gDop));
        doc.AddItem("pdop", static_cast<double>(gps.pDop));
        doc.AddItem("hdop", static_cast<double>(gps.hDop));
        doc.AddItem("vdop", static_cast<double>(gps.vDop));
        doc.AddItem("dop_age_s", static_cast<double>(gps.dopAgeUs) / 1e6);
    }
    if (gps.clockAgeUs >= 0) {
        doc.AddItem("clk_bias_ns", static_cast<double>(gps.clkBiasNs));
        doc.AddItem("clk_drift_ns_s", static_cast<double>(gps.clkDriftNsPerS));
        doc.AddItem("t_acc_ns", static_cast<double>(gps.tAccNs));
        doc.AddItem("f_acc_ps_s", static_cast<double>(gps.fAccPsPerS));
        doc.AddItem("clock_age_s", static_cast<double>(gps.clockAgeUs) / 1e6);
    }
    if (gps.navStatusAgeUs >= 0) {
        doc.AddItem("nav_status_flags", static_cast<double>(gps.navStatusFlags));
        doc.AddItem("nav_status_flags2", static_cast<double>(gps.navStatusFlags2));
        doc.AddItem("ttff_ms", static_cast<double>(gps.ttffMs));
        doc.AddItem("nav_status_age_s", static_cast<double>(gps.navStatusAgeUs) / 1e6);
    }
    /* UART link health. Byte counters are cumulative. */
    /* Not gated on any message having arrived. */
    doc.AddItem("baud", static_cast<double>(gps.baud));
    doc.AddItem("ticks_per_us", static_cast<double>(gps.ticksPerUs));
    doc.AddItem("recent_frames", gps.recentFrames);
    {
        if (gps.ioSeen && gps.ioAgeUs >= 0) {
            doc.AddItem("io_rx_bytes", static_cast<double>(gps.ioRxBytes));
            doc.AddItem("io_tx_bytes", static_cast<double>(gps.ioTxBytes));
            doc.AddItem("io_parity", static_cast<double>(gps.ioParity));
            doc.AddItem("io_framing", static_cast<double>(gps.ioFraming));
            doc.AddItem("io_overrun", static_cast<double>(gps.ioOverrun));
            doc.AddItem("rbuf_pending", static_cast<double>(gps.rbufPending));
            doc.AddItem("rbuf_peak", static_cast<double>(gps.rbufPeak));
            doc.AddItem("tbuf_pending", static_cast<double>(gps.tbufPending));
            doc.AddItem("tbuf_peak", static_cast<double>(gps.tbufPeak));
            doc.AddItem("tbuf_errors", static_cast<double>(gps.tbufErrors));
            doc.AddItem("msg_ubx", static_cast<double>(gps.msgUbx));
            doc.AddItem("msg_skipped", static_cast<double>(gps.msgSkipped));
            doc.AddItem("msgpp_hex", gps.msgppHex);
            doc.AddItem("io_age_s", static_cast<double>(gps.ioAgeUs) / 1e6);
            doc.AddItem("io_hex", gps.ioHex);
        }
    }

    /* Reported even when the message is refused. */
    {
        static constexpr const char *kRfCfg[] = {"silent", "accepted", "rejected"};
        doc.AddItem("rf_cfg", gps.rfCfg <= 2 ? kRfCfg[gps.rfCfg] : "silent");
    }
    if (gps.rfSeen && gps.rfAgeUs >= 0) {
        doc.AddItem("rf_bands", static_cast<double>(gps.rfBands));
        doc.AddItem("rf_jam_worst", static_cast<double>(gps.rfJamWorst));
        doc.AddItem("rf_ant_worst", static_cast<double>(gps.rfAntWorst));
        doc.AddItem("rf_agc_min", static_cast<double>(gps.rfAgcMin));
        doc.AddItem("rf_age_s", static_cast<double>(gps.rfAgeUs) / 1e6);
    }
    /* C/N0 for the antenna; AGC, noise and jamming for front-end overload. */
    if (gps.monHwValid) {
        static constexpr const char *kAntStatus[] = {"init", "unknown", "ok", "short", "open"};
        static constexpr const char *kAntPower[]  = {"off", "on", "unknown"};
        static constexpr const char *kJam[]       = {"unknown", "ok", "warning", "critical"};
        doc.AddItem("ant", gps.antStatus <= 4 ? kAntStatus[gps.antStatus] : "unknown");
        doc.AddItem("ant_power", gps.antPower <= 2 ? kAntPower[gps.antPower] : "unknown");
        doc.AddItem("ant_bias", gps.antBiasOn ? "on" : "off");
        doc.AddItem("ant_short", gps.antShort);
        doc.AddItem("ant_delay_ns", gps.antDelayNs);
        doc.AddItem("user_delay_ns", gps.userDelayNs);
        doc.AddItem("noise_dbm", -static_cast<double>(gps.noisePerMs));
        doc.AddItem("agc", static_cast<double>(gps.agcCnt));
        doc.AddItem("jam_ind", static_cast<double>(gps.jamInd));
        doc.AddItem("jam", gps.jamState <= 3 ? kJam[gps.jamState] : "unknown");
    }
    doc.AddItem("cn0_max", static_cast<double>(gps.cn0Max));
    doc.AddItem("cn0_mean", static_cast<double>(gps.cn0Mean));
    doc.AddItem("cn0_used", static_cast<double>(gps.cn0Used));
    if (gps.leapValid) {
        doc.AddItem("leap_s", static_cast<double>(gps.leapSeconds));
        const bool pending = gps.leapChange != 0 && gps.leapInS > 0;
        doc.AddItem("leap_pending", pending);
        if (pending) {
            doc.AddItem("leap_in_s", static_cast<double>(gps.leapInS));
        }
    }
    if (gps.lastHoldoverUs > 0) {
        /* The previous outage, not the current edge age. */
        doc.AddItem("last_holdover_s", static_cast<double>(gps.lastHoldoverUs) / 1e6);
        doc.AddItem("last_holdover_error_us", static_cast<double>(gps.lastHoldoverErrNs) / 1000.0);
    }

    if (gps.monHwValid) {
        /* Bit maps, as hex. */
        doc.AddItem("pin_sel", std::format("{:08x}", gps.pinSel));
        doc.AddItem("pin_dir", std::format("{:08x}", gps.pinDir));
        doc.AddItem("pin_val", std::format("{:08x}", gps.pinVal));
        doc.AddItem("mon_hw_age_s", static_cast<double>(gps.monHwAgeUs) / 1e6);
    }
    if (gps.navSatAgeUs >= 0) {
        doc.AddItem("cn0_age_s", static_cast<double>(gps.navSatAgeUs) / 1e6);
    }
}

/* Keys /gps/info keeps; everything else is only in /gps/bench. */
static constexpr const char *kPolled[] = {
    "module",
    "tp5_ok",
    "timtp",
    "offset_ns",
    "slew_lag_ns",
    "pps_ptp_ns",
    "phc_mono_delta_ns",
    "phc_phase_ns",
    "phc_phase_filt_ns",
    "phc_steps",
    "phc_slew_ppb",
    "rate_ppm",
    "rate_n",
    "bridge_active",
    "bridge_clients",
    "gnss",
    "gnss_cfg",
    "time_mode",
    "svin_dur_s",
    "svin_acc_mm",
    "svin_var_mm2",
    "svin_obs",
    "svin_target_s",
    "svin_limit_mm",
    "svin_valid",
    "dispersion_us",
    "lock_window_s",
    "tp_jitter_ns",
    "root_delay_ns",
    "servo_steps",
    "servo_clamps",
    "edge_spikes",
    "edge_outliers",
    "status_seq",
    "status_age_ms",
    "tie_max_ns",
    "tie_rms_ns",
    "pps_latency_last_ns",
    "pps_latency_min_ns",
    "pps_latency_max_ns",
    "pps_latency_dropped",
    "pps_latency_stamp_stalls",
    "pps_latency_phc_stalls",
    "pps_latency_stamp_span_ns",
    "pps_latency_phc_span_ns",
    "pps_latency_stamp_span_min_ns",
    "pps_latency_phc_span_min_ns",
    "pps_latency_last_stamp_stall_span_ns",
    "pps_latency_last_phc_stall_span_ns",
    "pps_latency_max_stamp_span_ns",
    "pps_latency_max_phc_span_ns",
    "pps_latency_hist",
    "pps_stamp_floor_ns",
    "pps_phc_floor_ns",
    "pps_stamp_trim_ns",
    "pps_phc_late_ns",
    "pps_phc_read_ns",
    "pps_phc_read_min_ns",
    "pps_phc_read_max_ns",
    "pps_phc_read_hist",
    "mono_reads",
    "mono_snapshot_spins",
    "mono_max_snapshot_spins",
    "mono_snapshot_slow_reads",
    "mono_lowhigh_loops",
    "mono_slow_reads",
    "mono_max_lowhigh_loops",
    "pps_floor_seeded",
    "pps_floor_writes",
    "pps_floor_seed_stamp_ns",
    "pps_floor_seed_phc_ns",
    "pps_floor_stored_stamp_ns",
    "pps_floor_stored_phc_ns",
    "pps_floor_seen_stamp_ns",
    "pps_floor_seen_phc_ns",
    "pvt_nano_ns",
    "pulse_offset_ns",
    "pulse_on_second",
    "hold_wanted",
    "hold_assert_in_s",
    "hold_ready",
    "last_edge_age_ms",
    "gdop",
    "pdop",
    "hdop",
    "vdop",
    "dop_age_s",
    "clk_bias_ns",
    "clk_drift_ns_s",
    "t_acc_ns",
    "f_acc_ps_s",
    "nav_status_flags",
    "nav_status_flags2",
    "ttff_ms",
    "baud",
    "recent_frames",
    "io_rx_bytes",
    "io_tx_bytes",
    "io_parity",
    "io_framing",
    "io_overrun",
    "rbuf_pending",
    "rbuf_peak",
    "tbuf_pending",
    "tbuf_peak",
    "tbuf_errors",
    "msg_ubx",
    "msg_skipped",
    "msgpp_hex",
    "io_hex",
    "rf_cfg",
    "rf_bands",
    "rf_jam_worst",
    "rf_agc_min",
    "ant",
    "ant_power",
    "ant_bias",
    "ant_short",
    "ant_delay_ns",
    "noise_dbm",
    "agc",
    "jam_ind",
    "jam",
    "cn0_max",
    "cn0_mean",
    "cn0_used",
    "leap_pending",
    "leap_in_s",
    "last_holdover_s",
    "last_holdover_error_us",
    "edge_rejects",
    "last_edge_trusted",
    "pair_age_us",
    "pair_age_max_us",
    "pair_age_s",
    "time_owner",
    "gps_fallback",
};

/* Remove keys not in kPolled. Names are collected first, since deleting an
 * item invalidates the iteration. */
static void stripToPolled(cJSON *obj)
{
    std::vector<std::string> drop;
    for (const cJSON *item = obj->child; item != nullptr; item = item->next) {
        bool keep = false;
        for (const char *name : kPolled) {
            if (item->string != nullptr && std::strcmp(item->string, name) == 0) {
                keep = true;
                break;
            }
        }
        if (!keep && item->string != nullptr) {
            drop.emplace_back(item->string);
        }
    }
    for (const std::string &name : drop) {
        cJSON_DeleteItemFromObjectCaseSensitive(obj, name.c_str());
    }
}

esp_err_t NtpWebServer::gps_info_get_handler(httpd_req_t *req)
{
    const GpsTime::Status gps = GpsTime::instance().status();
    JsonWrapper           doc;
    emitGpsInfo(gps, doc);

    /* Strip the tree in place rather than print and reparse. */
    cJSON *obj = doc.Release();
    if (obj == nullptr) {
        return sendJsonError(req, 500, "out of memory");
    }
    stripToPolled(obj);
    char *text = cJSON_PrintUnformatted(obj);
    cJSON_Delete(obj);
    if (text == nullptr) {
        return sendJsonError(req, 500, "out of memory");
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const esp_err_t err = httpd_resp_send(req, text, HTTPD_RESP_USE_STRLEN);
    free(text);
    return err;
}

esp_err_t NtpWebServer::gps_bench_get_handler(httpd_req_t *req)
{
    /* Everything, for a bench session or a bug report. */
    const GpsTime::Status gps = GpsTime::instance().status();
    JsonWrapper           doc;
    emitGpsInfo(gps, doc);
    return sendJson(req, doc, 200);
}

esp_err_t NtpWebServer::gps_sats_get_handler(httpd_req_t *req)
{
    /* Per-satellite C/N0, elevation and azimuth for the sky view, separate from
     * /gps/info because its size follows the sky. flags is the receiver's word:
     * qualityInd bits 0-2, svUsed 3, health 4-5, orbitSource 8-10, ephAvail 11. */
    const GpsTime::Status gps = GpsTime::instance().status();

    cJSON *root = cJSON_CreateObject();
    if (root == nullptr) {
        return sendJsonError(req, 500, "out of memory");
    }
    cJSON_AddNumberToObject(root, "used", gps.cn0Used);
    cJSON_AddNumberToObject(root, "mean", gps.cn0Mean);
    cJSON_AddNumberToObject(root, "max", gps.cn0Max);
    if (gps.navSatAgeUs >= 0) {
        cJSON_AddNumberToObject(root, "age_ms", static_cast<double>(gps.navSatAgeUs) / 1000.0);
    } else {
        cJSON_AddNullToObject(root, "age_ms");
    }

    /* On the httpd task's 12 KB stack, not in the Status copied by every call. */
    GpsTime::Sat  sats[GpsTime::kMaxSats];
    const uint8_t have = GpsTime::instance().copySats(sats, GpsTime::kMaxSats);

    cJSON *list = cJSON_AddArrayToObject(root, "sats");
    if (list != nullptr) {
        for (uint8_t i = 0; i < have; ++i) {
            const GpsTime::Sat &s   = sats[i];
            cJSON              *row = cJSON_CreateObject();
            if (row == nullptr) {
                break;
            }
            cJSON_AddNumberToObject(row, "gnss", s.gnss);
            cJSON_AddNumberToObject(row, "sv", s.sv);
            cJSON_AddNumberToObject(row, "cno", s.cno);
            cJSON_AddNumberToObject(row, "elev", s.elev);
            cJSON_AddNumberToObject(row, "azim", s.azim);
            cJSON_AddNumberToObject(row, "flags", static_cast<double>(s.flags));
            /* Omitted when not available, since 0 is a valid residual. NAV-SAT
             * prRes is in 0.1 m, so centimetres are ten times it. */
            if (s.prResValid) {
                cJSON_AddNumberToObject(row, "prres_cm", static_cast<double>(s.prRes) * 10.0);
            }
            cJSON_AddItemToArray(list, row);
        }
    }

    return sendJson(req, JsonWrapper(root), 200);
}

esp_err_t NtpWebServer::gps_ant_post_handler(httpd_req_t *req)
{
    /* Antenna bench settings: bias, cable delay, user delay, pulse width and
     * period. */
    JsonWrapper doc;
    if (!readJsonBodyTimed(req, doc)) {
        return ESP_FAIL;
    }

    std::string bias;
    const bool  haveBias   = doc.GetField("bias", bias);
    double      delayNs    = 0;
    const bool  haveDelay  = doc.GetField("delay_ns", delayNs);
    double      pulseMs    = 0;
    const bool  havePulse  = doc.GetField("pulse_ms", pulseMs);
    double      userNs     = 0;
    const bool  haveUser   = doc.GetField("user_ns", userNs);
    double      periodUs   = 0;
    const bool  havePeriod = doc.GetField("period_us", periodUs);

    if (!haveBias && !haveDelay && !havePulse && !haveUser && !havePeriod) {
        return sendJsonError(req, 400, "give \"bias\" (on|off), \"delay_ns\" and/or \"pulse_ms\"");
    }
    if (haveBias && bias != "on" && bias != "off") {
        return sendJsonError(req, 400, "bias must be \"on\" or \"off\"");
    }
    /* 200 us is over 40 km of coax. */
    if (haveDelay && (delayNs < 0 || delayNs > 200000)) {
        return sendJsonError(req, 400, "delay_ns must be 0..200000");
    }
    if (havePulse && (pulseMs < 1 || pulseMs > 500)) {
        return sendJsonError(req, 400, "pulse_ms must be 1..500");
    }
    /* Period 0.1 to 10 s; user delay up to +/-10 ms. */
    if (havePeriod && (periodUs < 100000 || periodUs > 10000000)) {
        return sendJsonError(req, 400, "period_us must be 100000..10000000");
    }
    if (haveUser && (userNs < -10000000 || userNs > 10000000)) {
        return sendJsonError(req, 400, "user_ns must be -10000000..10000000");
    }

    JsonWrapper resp;
    if (haveBias) {
        GpsTime::instance().requestAntennaBias(bias == "on");
        ESP_LOGW(TAG, "POST /gps/ant from %s: bias %s", callerAddress(req).c_str(), bias.c_str());
        resp.AddItem("requested", bias);
    }
    if (haveDelay) {
        /* Coax is about 5 ns per metre. */
        /* save() writes NVS; set alone is lost at reboot. */
        Settings::instance().setAntDelayNs(std::format("{}", static_cast<unsigned>(delayNs)));
        Settings::instance().save();
        GpsTime::instance().requestAntDelay();
        ESP_LOGW(TAG, "POST /gps/ant from %s: cable delay %u ns", callerAddress(req).c_str(),
                 static_cast<unsigned>(delayNs));
        resp.AddItem("delay_ns", delayNs);
    }

    if (haveUser) {
        Settings::instance().setGpsUserDelayNs(std::format("{}", static_cast<long>(userNs)));
        Settings::instance().save();
        GpsTime::instance().requestAntDelay();
        ESP_LOGW(TAG, "POST /gps/ant from %s: user delay %ld ns", callerAddress(req).c_str(),
                 static_cast<long>(userNs));
        resp.AddItem("user_ns", userNs);
    }
    if (havePeriod) {
        GpsTime::instance().requestPeriodUs(static_cast<uint32_t>(periodUs));
        ESP_LOGW(TAG, "POST /gps/ant from %s: period %u us", callerAddress(req).c_str(),
                 static_cast<unsigned>(periodUs));
        resp.AddItem("period_us", periodUs);
    }
    if (havePulse) {
        GpsTime::instance().requestPulseMs(static_cast<uint32_t>(pulseMs));
        ESP_LOGW(TAG, "POST /gps/ant from %s: pulse width %u ms", callerAddress(req).c_str(),
                 static_cast<unsigned>(pulseMs));
        resp.AddItem("pulse_ms", pulseMs);
    }

    /* Queued for the GPS task, which owns the UART. */
    resp.AddItem("read_back_after_s", 3.0);
    resp.AddItem("note", "drives GPIO17 for the bias; ant_bias, ant_short and ant_delay_ns at "
                         "/gps/info report the result");
    return sendJson(req, resp, 200);
}

esp_err_t NtpWebServer::gps_gnss_post_handler(httpd_req_t *req)
{
    /* Constellations. This receiver NAKs BeiDou with GLONASS or Galileo, so the
     * named sets are "max" (GPS, Galileo, GLONASS, QZSS) and "beidou" (GPS,
     * BeiDou, QZSS). A raw mask is accepted too, and a refusal is reported. */
    JsonWrapper doc;
    if (!readJsonBodyTimed(req, doc)) {
        return ESP_FAIL;
    }

    /* SBAS and IMES are off in both sets. */
    std::string set;
    uint8_t     mask = 0;
    if (doc.GetField("set", set)) {
        if (set == "max") {
            mask = (1u << 0) | (1u << 2) | (1u << 5) | (1u << 6);
        } else if (set == "beidou") {
            mask = (1u << 0) | (1u << 3) | (1u << 5);
        } else {
            return sendJsonError(req, 400, "set must be \"max\" or \"beidou\"");
        }
    } else {
        double raw = 0;
        if (!doc.GetField("mask", raw) || raw < 1 || raw > 127) {
            return sendJsonError(req, 400,
                                 "need {\"set\":\"max\"|\"beidou\"} or {\"mask\":1..127}");
        }
        mask = static_cast<uint8_t>(raw);
    }

    GpsTime::instance().requestGnss(mask);
    ESP_LOGW(TAG, "POST /gps/gnss from %s: mask 0x%02x", callerAddress(req).c_str(),
             static_cast<unsigned>(mask));

    JsonWrapper resp;
    resp.AddItem("requested_mask", static_cast<double>(mask));
    resp.AddItem("read_back_after_s", 20.0);
    resp.AddItem("note", "gps_gnss and gps_gnss_cfg at /gps/info report what was set and "
                         "what the receiver said; a mask it refuses leaves the old set");
    return sendJson(req, resp, 200);
}

esp_err_t NtpWebServer::gps_baud_post_handler(httpd_req_t *req)
{
    /* Host side only: the scan finds the receiver again, which tests that path. */
    JsonWrapper doc;
    if (!readJsonBodyTimed(req, doc)) {
        return ESP_FAIL;
    }
    double baud = 0;
    if (!doc.GetField("baud", baud) || baud < 4800 || baud > 921600) {
        return sendJsonError(req, 400, "baud must be 4800..921600");
    }

    /* "module" changes the receiver first, then the host, and restores the old
     * rate if frames do not resume within four silence windows. */
    bool moduleToo = false;
    doc.GetField("module", moduleToo);

    GpsTime::instance().requestBaud(static_cast<uint32_t>(baud), moduleToo);
    ESP_LOGW(TAG, "POST /gps/baud from %s: %u (module %s)", callerAddress(req).c_str(),
             static_cast<unsigned>(baud), moduleToo ? "yes" : "no");

    JsonWrapper resp;
    resp.AddItem("host_baud", baud);
    resp.AddItem("module", moduleToo);
    resp.AddItem("note", moduleToo
                             ? "receiver written too; reverts if frames do not resume in 10 s"
                             : "the receiver is untouched; gps_rescans at /healthz counts the "
                               "scan that puts the two back together");
    return sendJson(req, resp, 200);
}

esp_err_t NtpWebServer::gps_reset_post_handler(httpd_req_t *req)
{
    /* Hot start by default: keeps the almanac. */
    bool cold     = false;
    bool hard     = false;
    bool power    = false;
    bool defaults = false;
    /* A body that is present must parse. */
    if (req->content_len > 0) {
        JsonWrapper doc;
        if (!readJsonBodyTimed(req, doc)) {
            return ESP_FAIL;
        }
        doc.GetField("cold", cold);
        doc.GetField("hardware", hard);
        doc.GetField("power", power);
        doc.GetField("defaults", defaults);
    }

    if (defaults) {
        GpsTime::instance().requestDefaults();
    } else {
        GpsTime::instance().requestReset(cold, hard, power);
    }
    ESP_LOGW(TAG, "POST /gps/reset from %s: %s%s%s start", callerAddress(req).c_str(),
             power ? "power-cycle " : "", hard ? "hardware " : "", cold ? "cold" : "hot");

    JsonWrapper resp;
    resp.AddItem("reset", defaults ? "configuration cleared to defaults"
                          : power  ? "power-cycle reset queued"
                          : hard   ? "hardware reset queued"
                          : cold   ? "cold start queued"
                                   : "hot start queued");
    resp.AddItem("note", cold ? "the almanac is discarded; expect a slow reacquisition"
                              : "the almanac is kept; send {\"cold\":true} to discard it");
    return sendJson(req, resp, 200);
}

esp_err_t NtpWebServer::gps_survey_post_handler(httpd_req_t *req)
{
    /* Survey-in, then hold the position fixed. The survey ends only when both the
     * duration and the accuracy limit are met, and the limit is compared with the
     * receiver's mean variance, so a limit below the site's scatter never ends. */
    JsonWrapper doc;
    if (!readJsonBodyTimed(req, doc)) {
        return ESP_FAIL;
    }

    std::string action;
    if (!doc.GetField("action", action)) {
        return sendJsonError(req, 400, "action must be \"start\", \"stop\" or \"fix\"");
    }

    if (action == "fix") {
        GpsTime::instance().requestFixPosition();
        ESP_LOGW(TAG, "POST /gps/survey from %s: lock the surveyed position",
                 callerAddress(req).c_str());
        JsonWrapper resp;
        resp.AddItem("action", "fix");
        resp.AddItem("note", "locks the receiver's own mean position; gps_time_mode and "
                             "gps_svin_* at /gps/info report the result");
        return sendJson(req, resp, 200);
    }

    if (action == "stop") {
        GpsTime::instance().requestSurvey(false);
        JsonWrapper resp;
        resp.AddItem("action", "stop");
        resp.AddItem("note", "back to a moving position; the last mean is kept for \"fix\"");
        return sendJson(req, resp, 200);
    }

    if (action != "start") {
        return sendJsonError(req, 400, "action must be \"start\", \"stop\" or \"fix\"");
    }

    /* Hours, 2 to 48. */
    double hours = 24;
    doc.GetField("hours", hours);
    if (hours < 2 || hours > 48) {
        return sendJsonError(req, 400, "hours must be 2..48");
    }
    /* Default 30 m: this site's scatter measured about 26 m, and a 3 m limit
     * never completed. */
    double accMm = 30000;
    doc.GetField("acc_mm", accMm);
    if (accMm < 50 || accMm > 60000) {
        return sendJsonError(req, 400, "acc_mm must be 50..60000");
    }

    GpsTime::instance().requestSurvey(true, static_cast<uint32_t>(hours * 3600),
                                      static_cast<uint32_t>(accMm));
    ESP_LOGW(TAG, "POST /gps/survey from %s: start, %.1f h, %u mm limit",
             callerAddress(req).c_str(), hours, static_cast<unsigned>(accMm));

    JsonWrapper resp;
    resp.AddItem("action", "start");
    resp.AddItem("hours", hours);
    resp.AddItem("acc_mm", static_cast<double>(accMm));
    resp.AddItem("note", "gps_time_mode and gps_svin_* at /gps/info report progress; "
                         "lock it with {\"action\":\"fix\"} once it has finished");
    return sendJson(req, resp, 200);
}

esp_err_t NtpWebServer::firmware_get_handler(httpd_req_t *req)
{
    const esp_app_desc_t  *desc    = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *target  = esp_ota_get_next_update_partition(nullptr);

    JsonWrapper doc;
    if (desc != nullptr) {
        doc.AddItem("version", desc->version);
        doc.AddItem("idf_ver", desc->idf_ver);
        doc.AddItem("built", std::string(desc->date) + " " + desc->time);
    }
    doc.AddItem("partition", running != nullptr ? running->label : "?");

    /* PENDING_VERIFY until eth_link.cpp confirms it; an unconfirmed image is
     * rolled back at the next reset. */
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    doc.AddItem("confirmed", running != nullptr &&
                                 esp_ota_get_state_partition(running, &state) == ESP_OK &&
                                 state == ESP_OTA_IMG_VALID);

    /* `ota` false: no second slot, so POST /firmware is refused. */
    doc.AddItem("ota", target != nullptr);
    if (target != nullptr) {
        doc.AddItem("next_partition", target->label);
        doc.AddItem("slot_size", static_cast<double>(target->size));
    } else {
        doc.AddNull("next_partition");
    }

    return sendJson(req, doc, 200);
}

bool NtpWebServer::readJsonBodyTimed(httpd_req_t *req, JsonWrapper &out)
{
    /* Budgets for a caller that has stopped sending. They are checked only when
     * httpd_req_recv() times out (5 s), so "gone" is noticed at 10 s. */
    constexpr int64_t kBodyIdleUs  = 6000000;
    constexpr int64_t kBodyTotalUs = 10000000;
    constexpr size_t  kBodyMax     = 4096;

    if (req->content_len <= 0) {
        return sendJsonError(req, 400, "JSON body required") == ESP_OK;
    }
    if (static_cast<size_t>(req->content_len) > kBodyMax) {
        return sendJsonError(req, 413, "request body too large") == ESP_OK;
    }

    std::string   body(static_cast<size_t>(req->content_len), '\0');
    const int64_t started = esp_timer_get_time();
    int64_t       last    = started;
    size_t        got     = 0;
    while (got < body.size()) {
        const int r = httpd_req_recv(req, body.data() + got, body.size() - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            const int64_t nowUs = esp_timer_get_time();
            if (nowUs - last > kBodyIdleUs || nowUs - started > kBodyTotalUs) {
                /* Reply 408 and let the server close, rather than drain the body. */
                ESP_LOGW(TAG, "body stalled at %zu/%zu bytes, giving up", got, body.size());
                return sendJsonError(req, 408, "request body stalled") == ESP_OK;
            }
            continue;
        }
        if (r <= 0) {
            return sendJsonError(req, 400, "request body truncated") == ESP_OK;
        }
        got += static_cast<size_t>(r);
        last = esp_timer_get_time();
    }

    /* JsonWrapper cannot test for an object, so a throwaway parse does. */
    const cJSON *parsed   = cJSON_Parse(body.c_str());
    const bool   isObject = parsed != nullptr && cJSON_IsObject(parsed);
    cJSON_Delete(const_cast<cJSON *>(parsed));
    if (!isObject) {
        return sendJsonError(req, 400, "invalid JSON (expected an object)") == ESP_OK;
    }
    out = JsonWrapper::Parse(body);
    return true;
}

esp_err_t NtpWebServer::eth_restart_post_handler(httpd_req_t *req)
{
    /* Restart the MAC remotely, to exercise the stall recovery. Reply first. */
    JsonWrapper resp;
    resp.AddItem("restarts_so_far", static_cast<double>(EthernetLink::instance().restarts()));
    resp.AddItem("down_ms", static_cast<double>(EthernetLink::kRestartSettleMs));
    const esp_err_t err = sendJson(req, resp, 200);
    if (err != ESP_OK) {
        return err;
    }

    /* Long enough for the reply to leave. */
    vTaskDelay(pdMS_TO_TICKS(100));
    const esp_err_t restartErr = EthernetLink::instance().restart("http hook");
    ESP_LOGW(TAG, "POST /eth/restart from %s: %s", callerAddress(req).c_str(),
             esp_err_to_name(restartErr));
    return ESP_OK;
}

/* Writes the body to the inactive slot and reboots into it. esp_ota_end()
 * checks it is an app image for this chip; a valid but bad image is caught by
 * the rollback in eth_link.cpp. The route needs the token once one is set. */
/* Reboot without a flash. The OTA path was the only reboot this box had, which
 * makes "boot it again and watch" cost an upload. */
esp_err_t NtpWebServer::reboot_post_handler(httpd_req_t *req)
{
    JsonWrapper doc;
    doc.AddItem("rebooting", true);
    sendJson(req, doc, 202);
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

esp_err_t NtpWebServer::firmware_post_handler(httpd_req_t *req)
{
    if (req->content_len <= 0) {
        return sendJsonError(req, 400, "Content-Length required");
    }

    const esp_partition_t *target = esp_ota_get_next_update_partition(nullptr);
    if (target == nullptr) {
        return sendJsonError(req, 500, "no OTA partition: flash a table with two app slots");
    }
    if (static_cast<uint32_t>(req->content_len) > target->size) {
        return sendJsonError(req, 413, "image larger than the OTA partition");
    }

    const std::string caller = callerAddress(req);
    ESP_LOGW(TAG, "POST /firmware from %s: %d bytes -> %s @ 0x%08" PRIx32, caller.c_str(),
             req->content_len, target->label, target->address);

    esp_ota_handle_t handle = 0;
    esp_err_t        err    = esp_ota_begin(target, OTA_WITH_SEQUENTIAL_WRITES, &handle);
    if (err == ESP_ERR_OTA_ROLLBACK_INVALID_STATE) {
        /* Refused until this image has confirmed itself. */
        return sendJsonError(req, 409, "running image unconfirmed: retry once it has a lease");
    }
    if (err != ESP_OK) {
        return sendJsonError(req, 500, esp_err_to_name(err));
    }

    /* Abandon an upload idle this long; it blocks the only httpd task. */
    constexpr int64_t kOtaIdleUs = 15000000;

    char    buf[kOtaChunkBytes];
    int     remaining = req->content_len;
    int     written   = 0;
    int64_t lastData  = esp_timer_get_time();
    while (remaining > 0) {
        const int got = httpd_req_recv(req, buf, std::min(remaining, kOtaChunkBytes));
        if (got == HTTPD_SOCK_ERR_TIMEOUT) {
            if (esp_timer_get_time() - lastData > kOtaIdleUs) {
                esp_ota_abort(handle);
                ESP_LOGW(TAG, "firmware upload stalled at %d bytes, abandoned", written);
                return sendJsonError(req, 408, "request body stalled");
            }
            continue;
        }
        lastData = esp_timer_get_time();
        if (got <= 0) {
            esp_ota_abort(handle);
            return sendJsonError(req, 400, "request body truncated");
        }
        err = esp_ota_write(handle, buf, got);
        if (err != ESP_OK) {
            esp_ota_abort(handle);
            if (err == ESP_ERR_OTA_VALIDATE_FAILED) {
                return sendJsonError(req, 400, kNotAnImage);
            }
            return sendJsonError(req, 500, esp_err_to_name(err));
        }
        written += got;
        remaining -= got;
    }

    err = esp_ota_end(handle); /* re-reads the header and validates the image */
    if (err == ESP_ERR_OTA_VALIDATE_FAILED) {
        return sendJsonError(req, 400, kNotAnImage);
    }
    if (err != ESP_OK) {
        return sendJsonError(req, 500, esp_err_to_name(err));
    }

    /* It is an app image for this chip. It may still be another project's, or
     * an older build of this one: esp_image_verify checks chip id, checksum and
     * segment lengths, and compares neither the project name nor the version.
     * The bytes are already in the inactive slot, but otadata has not moved, so
     * a refusal leaves the running image where it is. */
    esp_app_desc_t incoming = {};
    if (esp_ota_get_partition_description(target, &incoming) != ESP_OK) {
        return sendJsonError(req, 400, "no app description in the uploaded image");
    }
    const esp_app_desc_t *running = esp_app_get_description();
    if (!appversion::sameProject(incoming.project_name,
                                 running != nullptr ? running->project_name : nullptr)) {
        ESP_LOGW(TAG, "OTA: refused '%s' %s; this is '%s' %s", incoming.project_name,
                 incoming.version, running->project_name, running->version);
        return sendJsonError(req, 400, "not this device's firmware");
    }
    /* An explicit downgrade is allowed, because a bad new image is exactly when
     * the operator wants the old one back. */
    char query[32] = {};
    char forceValue[4] = {};
    const bool force =
        httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "force", forceValue, sizeof(forceValue)) == ESP_OK &&
        std::strcmp(forceValue, "1") == 0;
    if (!force && running != nullptr && appversion::older(incoming.version, running->version)) {
        ESP_LOGW(TAG, "OTA: %s is older than the running %s", incoming.version, running->version);
        return sendJsonError(req, 400, "older than the running image: add ?force=1");
    }

    err = esp_ota_set_boot_partition(target);
    if (err != ESP_OK) {
        return sendJsonError(req, 500, esp_err_to_name(err));
    }
    ESP_LOGW(TAG, "OTA: %d bytes written to %s; rebooting into it", written, target->label);

    JsonWrapper doc;
    doc.AddItem("written", written);
    doc.AddItem("partition", target->label);
    doc.AddItem("rebooting", true);
    sendJson(req, doc, 200);

    /* Let the reply leave before rebooting. */
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}
