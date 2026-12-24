// Standalone ASan/UBSan fuzz harness for main/ptp/ptp.cpp network-facing paths.
// ptp.cpp is included directly so the anonymous-namespace receive hook and
// parsers are called exactly as the firmware calls them.
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "ptp/ptp.cpp"

// ---- minimal SDK stub implementations ----
static uint8_t gStubMac[6] = {0x02, 0x00, 0x00, 0xaa, 0xbb, 0xcc};
static int gStubIp6Count = 1;
static uint8_t gStubIp6[3][16] = {{0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
                                  {0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2},
                                  {0}};
GpsTime &GpsTime::instance() { static GpsTime g; return g; }
int GpsTime::leapSeconds() const { return 18; }
GpsTime::ReplyFacts GpsTime::replyFacts() const { return {}; }
void GpsTime::dropPhcAnchor() {}
EthernetLink &EthernetLink::instance() { static EthernetLink e; return e; }
bool EthernetLink::restart(const char *) { return true; }
NtpServer &NtpServer::instance() { static NtpServer n; return n; }
bool NtpServer::fastPathActive() { return false; }
void NtpServer::noteFastIngress(bool) {}
void NtpServer::wake() {}

esp_err_t esp_eth_ioctl(esp_eth_handle_t, esp_eth_io_cmd_t cmd, void *p)
{
    if (cmd == ETH_CMD_G_MAC_ADDR && p != nullptr) std::memcpy(p, gStubMac, 6);
    return ESP_OK;
}
esp_err_t esp_eth_update_input_path_info(esp_eth_handle_t, esp_err_t (*)(esp_eth_handle_t, uint8_t *, uint32_t, void *, void *), void *) { return ESP_OK; }
esp_err_t esp_eth_transmit_ctrl_vargs(esp_eth_handle_t, void *, int, ...) { return ESP_OK; }
esp_err_t esp_eth_mac_ptp_enable(esp_eth_mac_t *, eth_mac_ptp_config_t *) { return ESP_OK; }
esp_err_t esp_eth_mac_ptp_disable(esp_eth_mac_t *) { return ESP_OK; }
esp_err_t esp_eth_mac_enable_ts4all(esp_eth_mac_t *, bool) { return ESP_OK; }
esp_err_t esp_eth_mac_set_ptp_time(esp_eth_mac_t *, eth_mac_time_t *) { return ESP_OK; }
esp_err_t esp_eth_mac_adj_ptp_time(esp_eth_mac_t *, int32_t) { return ESP_OK; }
esp_err_t esp_netif_get_ip_info(esp_netif_t *, esp_netif_ip_info_t *info)
{
    if (info != nullptr) info->ip.addr = 0x0200630a; // 10.99.0.2 in network order
    return ESP_OK;
}
int esp_netif_get_all_ip6(esp_netif_t *, esp_ip6_addr_t *out)
{
    if (out != nullptr) {
        for (int i = 0; i < gStubIp6Count && i < 3; ++i) std::memcpy(out[i].addr, gStubIp6[i], 16);
    }
    return gStubIp6Count;
}
esp_err_t esp_netif_receive(esp_netif_t *, void *, size_t, void *) { return ESP_OK; }
int64_t esp_timer_get_time() { return 1000000000LL; }
SemaphoreHandle_t xSemaphoreCreateMutex() { static int m; return &m; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t, const char *, uint32_t, void *, UBaseType_t, TaskHandle_t *, int) { return pdPASS; }
void vTaskDelay(TickType_t) {}
void vTaskDelayUntil(TickType_t *, TickType_t) {}
TickType_t xTaskGetTickCount() { return 0; }
void vTaskDelete(TaskHandle_t) {}

static uint64_t s = 0xdeadbeefcafebabeULL;
static uint32_t rnd()
{
    s ^= s >> 12;
    s ^= s << 25;
    s ^= s >> 27;
    return static_cast<uint32_t>((s * 0x2545F4914F6CDD1DULL) >> 32);
}
static uint32_t rndn(uint32_t n) { return n == 0 ? 0 : rnd() % n; }

static void callInput(std::vector<uint8_t> &frame, uint32_t length, bool valid)
{
    const size_t alloc = frame.size() < 1 ? 1 : frame.size();
    uint8_t *buf = static_cast<uint8_t *>(std::malloc(alloc));
    if (buf == nullptr) std::abort();
    if (!frame.empty()) std::memcpy(buf, frame.data(), frame.size());
    eth_mac_time_t t = {};
    if (valid) { t.seconds = 1700000000u + rndn(1000); t.nanoseconds = rndn(1000000000u); }
    inputHandler(nullptr, buf, length, reinterpret_cast<void *>(0x1), valid ? &t : nullptr);
}

int main()
{
    // Set up as the firmware does after attach/enable.
    std::memcpy(gOwnMac, gStubMac, 6);
    s_eth = reinterpret_cast<esp_eth_handle_t>(0x1);
    s_netif = reinterpret_cast<esp_netif_t *>(0x1);
    s_mac = reinterpret_cast<esp_eth_mac_t *>(0x1);
    s_enabled = true;
    s_txMux = reinterpret_cast<SemaphoreHandle_t>(0x1);
    gSourceIp4 = 0x0200630a;
    gSourceIp6Count = 2;
    std::memcpy(gSourceIp6, gStubIp6, sizeof(gSourceIp6));

    long long cases = 0;
    // 1. PTP frames: every message type and length around parse thresholds.
    for (int iter = 0; iter < 2000000; ++iter) {
        size_t len = rndn(180);
        if ((iter & 3) == 0) {
            static const size_t edge[] = {0, 1, 13, 14, 15, 33, 34, 47, 48, 49, 57, 58,
                                          59, 61, 62, 71, 72, 73, 88, 89, 93, 94, 97, 98,
                                          101, 102, 113, 114, 125, 126, 127, 1514};
            len = edge[rndn(sizeof(edge) / sizeof(edge[0]))];
        }
        std::vector<uint8_t> b(len + 1, 0);
        for (auto &x : b) x = static_cast<uint8_t>(rnd());
        if (len >= 14) {
            b[12] = 0x88; b[13] = 0xf7;
        }
        if (len >= 15) {
            static const uint8_t types[] = {0x00, 0x01, 0x08, 0x09, 0x0b, 0x02, 0x03, 0x0c, 0xff};
            b[14] = types[rndn(sizeof(types))];
        }
        gMode = static_cast<uint8_t>(rndn(3));
        gSeq[rndn(16)] = static_cast<uint16_t>(rnd());
        callInput(b, static_cast<uint32_t>(len), (rndn(4) != 0));
        ++cases;
    }

    // 2. Non-PTP Ethernet: IPv4/IPv6 UDP 123, random types and lengths.
    for (int iter = 0; iter < 2000000; ++iter) {
        size_t len = rndn(260);
        if ((iter & 7) == 0) len = 0 + rndn(8);
        if ((iter & 31) == 0) {
            static const size_t edge[] = {0, 13, 14, 33, 34, 41, 42, 53, 54, 61, 62, 63,
                                          101, 102, 114, 126, 1500};
            len = edge[rndn(sizeof(edge) / sizeof(edge[0]))];
        }
        std::vector<uint8_t> b(len + 1, 0);
        for (auto &x : b) x = static_cast<uint8_t>(rnd());
        if (len >= 14) {
            if (rndn(3) == 0) { b[12] = 0x08; b[13] = 0x00; }
            else if (rndn(2) == 0) { b[12] = 0x86; b[13] = 0xdd; }
        }
        if (len > 23) b[23] = (rndn(4) == 0) ? static_cast<uint8_t>(rnd()) : 17;
        if (len > 20) b[20] = (rndn(4) == 0) ? static_cast<uint8_t>(rnd()) : 17;
        if (len >= 62) { b[56] = 0; b[57] = 123; }
        if (len >= 26) { b[24] = 0; b[25] = 123; }
        // Sometimes set a plausible dport at the computed UDP offset.
        if (len > 34 && rndn(2)) {
            size_t ihl = (b[14] & 0x0f) * 4;
            if (14 + ihl + 4 <= len) { b[14 + ihl + 2] = 0; b[14 + ihl + 3] = 123; }
            if (14 + ihl + 8 <= len && rndn(2)) {
                uint8_t v = static_cast<uint8_t>(1 + rndn(4));
                b[14 + ihl + 8] = static_cast<uint8_t>((v << 3) | 3);
            }
        }
        if (rndn(3) == 0 && len >= 6) std::memcpy(b.data(), gOwnMac, 6);
        gMode = static_cast<uint8_t>(rndn(3));
        callInput(b, static_cast<uint32_t>(len), (rndn(2) != 0));
        ++cases;
    }

    // 3. sendUdp frame builder with arbitrary addresses/payload/lengths/dscp.
    for (int iter = 0; iter < 500000; ++iter) {
        uint8_t addr[20] = {};
        for (auto &x : addr) x = static_cast<uint8_t>(rnd());
        uint8_t mac[6] = {};
        for (auto &x : mac) x = static_cast<uint8_t>(rnd());
        size_t alen = rndn(20);
        if ((iter & 1) == 0) alen = (iter & 2) ? 4 : 16;
        size_t plen = rndn(90);
        std::vector<uint8_t> payload(plen ? plen : 1);
        for (auto &x : payload) x = static_cast<uint8_t>(rnd());
        int64_t stamp = 0;
        (void)ptp::sendUdp(addr, alen, static_cast<uint16_t>(rnd()), mac, payload.data(), plen,
                           (iter & 1) ? &stamp : nullptr, static_cast<uint8_t>(rnd()));
        if (rndn(4) == 0) {
            (void)ptp::sendUdp(nullptr, alen, 123, nullptr, nullptr, plen, nullptr, 0);
        }
    }

    // 4. takeRx with arbitrary keys.
    for (int iter = 0; iter < 200000; ++iter) {
        uint8_t addr[20] = {};
        for (auto &x : addr) x = static_cast<uint8_t>(rnd());
        ptp::Rx out;
        (void)ptp::takeRx(addr, rndn(20), static_cast<uint16_t>(rnd()), &out);
    }

    std::printf("ptp: %lld receive cases + sends, no overflow\n", cases);
    return 0;
}
