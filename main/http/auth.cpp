#include "http/auth.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <string>

#include "esp_log.h"
#include "nvs.h"

namespace {

constexpr const char *TAG = "auth";

/* Its own namespace: not Settings, so it is never printed by `config` and never
 * reset by a config reset. */
constexpr const char *kNvsNamespace = "auth";
constexpr const char *kNvsKey       = "token";

/* Long enough for 32 random bytes in hex, short enough to type. */
constexpr size_t kMaxTokenLen = 64;

/* The header a caller presents the token in. Two spellings, because both are in
 * the wild: ours in X-Auth-Token, and the one curl --oauth2-bearer sends. */
constexpr const char *kHeaders[] = {"X-Auth-Token", "Authorization"};

bool readHeader(httpd_req_t *req, const char *name, std::string &out)
{
    const size_t len = httpd_req_get_hdr_value_len(req, name);
    if (len == 0 || len > kMaxTokenLen + 16) {
        return false;
    }
    std::string buffer(len + 1, '\0');
    if (httpd_req_get_hdr_value_str(req, name, buffer.data(), buffer.size()) != ESP_OK) {
        return false;
    }
    out.assign(buffer.c_str());
    return true;
}

/* Compares without an early exit, so the time taken depends on the length the
 * caller sent and not on how much of the token was right. */
bool equal(const std::string &a, const std::string &b)
{
    const size_t len = std::max(a.size(), b.size());
    unsigned     diff = a.size() == b.size() ? 0u : 1u;
    for (size_t i = 0; i < len; ++i) {
        const unsigned left  = i < a.size() ? static_cast<unsigned char>(a[i]) : 0u;
        const unsigned right = i < b.size() ? static_cast<unsigned char>(b[i]) : 0u;
        diff |= left ^ right;
    }
    return diff == 0u;
}

/* "Bearer <token>" or the bare token. */
std::string stripBearer(std::string value)
{
    constexpr const char *kPrefix = "bearer ";
    constexpr size_t      kLen    = 7;
    if (value.size() > kLen) {
        bool match = true;
        for (size_t i = 0; i < kLen; ++i) {
            if (std::tolower(static_cast<unsigned char>(value[i])) != kPrefix[i]) {
                match = false;
                break;
            }
        }
        if (match) {
            value.erase(0, kLen);
        }
    }
    return value;
}

}  // namespace

ApiAuth &ApiAuth::instance()
{
    static ApiAuth auth;
    return auth;
}

ApiAuth::ApiAuth()
{
    m_lock = xSemaphoreCreateMutex();
}

std::string ApiAuth::copy() const
{
    if (m_lock == nullptr || xSemaphoreTake(m_lock, portMAX_DELAY) != pdTRUE) {
        return {};
    }
    std::string token = m_token;
    xSemaphoreGive(m_lock);
    return token;
}

bool ApiAuth::required() const
{
    return !copy().empty();
}

size_t ApiAuth::length() const
{
    return copy().size();
}

bool ApiAuth::valid(const std::string &token)
{
    if (token.empty() || token.size() > kMaxTokenLen) {
        return false;
    }
    for (const char c : token) {
        if (c < 0x21 || c > 0x7e) { /* printable, no space */
            return false;
        }
    }
    return true;
}

bool ApiAuth::allow(httpd_req_t *req) const
{
    const std::string expected = copy();
    if (expected.empty()) {
        return true;
    }

    for (const char *header : kHeaders) {
        std::string presented;
        if (!readHeader(req, header, presented)) {
            continue;
        }
        if (equal(stripBearer(presented), expected)) {
            return true;
        }
    }
    return false;
}

void ApiAuth::begin()
{
    /* Before the web server exists, so no lock: nothing else can read it yet. */
    m_token.clear();

    nvs_handle_t handle = 0;
    esp_err_t    err    = nvs_open(kNvsNamespace, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "no API token: any caller can write, and can read the log and "
                      "the last panic. Set one with `token set <value>` or POST /auth");
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "open '%s': %s", kNvsNamespace, esp_err_to_name(err));
        return;
    }

    size_t size = 0;
    err         = nvs_get_str(handle, kNvsKey, nullptr, &size);
    if (err == ESP_OK && size > 1) {
        std::string stored(size, '\0');
        if (nvs_get_str(handle, kNvsKey, stored.data(), &size) == ESP_OK) {
            stored.resize(std::strlen(stored.c_str()));
            m_token = stored;
        }
    }
    nvs_close(handle);

    if (m_token.empty()) {
        ESP_LOGW(TAG, "no API token: any caller can write, and can read the log and "
                      "the last panic. Set one with `token set <value>` or POST /auth");
    } else {
        ESP_LOGI(TAG, "API token set (%u characters): writes need X-Auth-Token",
                 static_cast<unsigned>(m_token.size()));
    }
}

bool ApiAuth::set(const std::string &token)
{
    if (m_lock == nullptr || xSemaphoreTake(m_lock, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    nvs_handle_t handle = 0;
    esp_err_t    err    = nvs_open(kNvsNamespace, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        /* An empty token is stored as empty rather than erased, so "no token" is
         * the same state whether it was never set or was cleared. */
        err = nvs_set_str(handle, kNvsKey, token.c_str());
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }

    if (err == ESP_OK) {
        m_token = token;
    } else {
        ESP_LOGE(TAG, "store token: %s", esp_err_to_name(err));
    }
    xSemaphoreGive(m_lock);
    return err == ESP_OK;
}
