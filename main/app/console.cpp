#include "app/console.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_app_desc.h"
#include "esp_console.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "cmd_nvs.h"
#include "cmd_system.h"

#include "clock/clock_source.h"
#include "app/config_apply.h"
#include "app/cores.h"
#include "app/logring.h"
#include "http/auth.h"
#include "net/eth_link.h"
#include "gps/gps_time.h"
#include "ntp/fastpath.h"
#include "ntp/ntp_server.h"
#include "ptp/ptp.h"
#include "net/net_addr.h"
#include "net/net_state.h"
#include "app/settings.h"

#include "lwip/memp.h"
#include "lwip/netif.h"
#include "lwip/stats.h"

#include "esp_netif_net_stack.h"
#include "soc/emac_reg.h"
#include "soc/soc.h"

namespace {

constexpr const char *TAG = "console";

/* Filled by start(): Settings needs NVS, which is initialised in app_main. */
struct Context {
    Settings     *settings = nullptr;
    EthernetLink *link     = nullptr;
};

Context s_ctx;

/* The port is either a log stream (default) or a prompt: `console on` holds
 * the log and shows a prompt, `console off` returns to the stream.
 *
 * The console component's REPL task is created but never started, so this task
 * is the only reader of the UART and linenoise's terminal probes (ESC[6n)
 * never arrive as input. Backspace works; arrows and history do not. */
constexpr const char *kPrompt = "ntp> ";

bool s_prompted = false;
/* This file owns the runtime log level for the whole app. A file that logs at
 * debug level defines LOG_LOCAL_LEVEL as ESP_LOG_DEBUG to compile its ESP_LOGD
 * lines in. They stay hidden until the runtime level allows debug. */
esp_log_level_t s_logLevel = ESP_LOG_INFO;

int cmdConsole(void *, int argc, char **argv)
{
    const char *what = argc > 1 ? argv[1] : "";

    if (std::strcmp(what, "on") == 0) {
        if (s_prompted) {
            std::printf("console is already up\n");
            return 0;
        }
        const esp_log_level_t now = esp_log_level_get("*");
        if (now != ESP_LOG_NONE) {
            s_logLevel = now;
        }
        s_prompted = true;
        esp_log_level_set("*", ESP_LOG_NONE);
        std::printf("console up: prompt, log held. 'console off' returns to the log.\n");
        return 0;
    }

    if (std::strcmp(what, "off") == 0) {
        if (!s_prompted) {
            std::printf("console is already down\n");
            return 0;
        }
        s_prompted = false;
        esp_log_level_set("*", s_logLevel);
        std::printf("console down: log back at its level. 'console on' for the prompt.\r\n");
        return 0;
    }

    if (argc > 1) {
        std::printf("usage: console [on | off]\n");
        return 1;
    }
    std::printf("console %s\n", s_prompted ? "up (prompt, log held)" : "down (log stream)");
    return 0;
}

/* The only UART reader; dispatches through esp_console_run(). */
void readerTask(void *)
{
    std::string line;

    for (;;) {
        if (s_prompted) {
            std::printf("%s", kPrompt);
            std::fflush(stdout);
        }
        line.clear();

        for (;;) {
            char c = 0;
            if (read(STDIN_FILENO, &c, 1) != 1) {
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            if (c == '\r' || c == '\n') {
                break;
            }
            if (c == 0x7f || c == 0x08) {
                if (!line.empty()) {
                    line.pop_back();
                    std::fputs("\b \b", stdout);
                    std::fflush(stdout);
                }
                continue;
            }
            if (line.size() < 512) {
                line.push_back(c);
                std::putchar(c);
                std::fflush(stdout);
            }
        }

        std::printf("\r\n");
        if (!line.empty()) {
            int ret = 0;
            esp_console_run(line.c_str(), &ret);
        }
    }
}

void printAddressing()
{
    const Settings *settings = s_ctx.settings;
    if (settings == nullptr) {
        std::printf("settings not ready\n");
        return;
    }

    std::printf("mode    : %s\n", settings->ipMode().c_str());
    std::printf("address : %s\n",
                settings->ipAddress().empty() ? "(unset)" : settings->ipAddress().c_str());
    std::printf("gateway : %s\n",
                settings->ipGateway().empty() ? "(unset)" : settings->ipGateway().c_str());
    std::printf("dns     : %s\n",
                settings->ipDns().empty() ? "(unset)" : settings->ipDns().c_str());
    std::printf("link    : %s\n", net_state::linkUp() ? "up" : "down");
}

/* Set one key through applyJson(), save, and reapply. Success means the key
 * holds the value afterwards, so re-setting the current value succeeds and a
 * refused value fails. */
bool applyOne(const char *key, const std::string &value)
{
    if (s_ctx.settings == nullptr) {
        std::printf("not started yet\n");
        return false;
    }

    const std::string host = s_ctx.settings->hostname();

    /* Refused here: applyJson would truncate it and keep it. */
    if (std::strcmp(key, "hostname") != 0 && value.size() > Settings::kMaxValueLen) {
        std::printf("'%s': value longer than %u characters -- nothing changed\n", key,
                    static_cast<unsigned>(Settings::kMaxValueLen));
        return false;
    }

    /* The same steps as POST /config: read back, apply, save, echo. Scoped,
     * because afterChange() acquires NtpTime's switch lock, and the GPS task
     * holds that before it reads settings. */
    {
        Settings::Guard guard;

        JsonWrapper doc;
        doc.AddItem(key, value);
        if (!s_ctx.settings->applyJson(doc)) {
            std::printf("'%s' = '%s' rejected -- nothing changed\n", key, value.c_str());
            return false;
        }

        const std::string wanted =
            std::strcmp(key, "hostname") == 0 ? value.substr(0, Settings::kMaxHostnameLen) : value;
        std::string now;
        s_ctx.settings->toJson().GetField(key, now);
        if (now != wanted) {
            std::printf("'%s' = '%s' unknown or rejected -- nothing changed\n", key, value.c_str());
            return false;
        }

        s_ctx.settings->save();
        s_ctx.settings->log();
    }

    config_apply::afterChange(host,
                              std::strcmp(key, "logHost") == 0 || std::strcmp(key, "logPort") == 0);
    return true;
}

int cmdNet(void *, int argc, char **argv)
{
    if (argc == 1) {
        printAddressing();
        return 0;
    }

    if (std::strcmp(argv[1], "dhcp") == 0) {
        if (!applyOne("ipMode", "dhcp")) {
            return 1;
        }
        std::printf("mode dhcp: the client is requesting a lease\n");
        printAddressing();
        return 0;
    }

    if (std::strcmp(argv[1], "static") != 0) {
        std::printf("usage: net [dhcp | static <cidr> <gateway> [dns]]\n");
        return 1;
    }
    if (argc < 4) {
        std::printf("usage: net static <a.b.c.d/len> <gateway> [dns]\n");
        return 1;
    }

    esp_ip4_addr_t addr{};
    uint8_t        prefix = 0;
    if (!net_addr::parseCidr(argv[2], addr, prefix)) {
        std::printf("'%s' is not a.b.c.d/len with len 1..30\n", argv[2]);
        return 1;
    }
    esp_ip4_addr_t gw{};
    if (!net_addr::parseQuad(argv[3], gw)) {
        std::printf("gateway '%s' is not a dotted quad\n", argv[3]);
        return 1;
    }
    if (argc > 4) {
        esp_ip4_addr_t dns{};
        if (!net_addr::parseQuad(argv[4], dns)) {
            std::printf("resolver '%s' is not a dotted quad\n", argv[4]);
            return 1;
        }
        if (!applyOne("ipDns", argv[4])) {
            return 1;
        }
    }

    /* Mode last, so the address is complete before it is used. */
    if (!applyOne("ipAddress", argv[2]) || !applyOne("ipGateway", argv[3]) ||
        !applyOne("ipMode", "static")) {
        return 1;
    }
    std::printf("static address set -- this is the one that can strand the box\n");
    printAddressing();
    return 0;
}

int cmdConfig(void *, int argc, char **argv)
{
    if (s_ctx.settings == nullptr) {
        std::printf("not started yet\n");
        return 1;
    }

    if (argc == 1 || (argc > 1 && std::strcmp(argv[1], "raw") == 0)) {
        const std::string compact = s_ctx.settings->toJson().ToString();
        if (argc > 1) {
            std::printf("%s\n", compact.c_str());
            return 0;
        }
        /* Pretty-printed, since this is where a person reads the whole config. */
        cJSON *root   = cJSON_Parse(compact.c_str());
        char  *pretty = root != nullptr ? cJSON_Print(root) : nullptr;
        if (pretty != nullptr) {
            std::printf("%s\n", pretty);
            cJSON_free(pretty);
        } else {
            std::printf("%s\n", compact.c_str());
        }
        cJSON_Delete(root);
        return 0;
    }

    if (std::strcmp(argv[1], "reset") == 0) {
        const std::string before = s_ctx.settings->hostname();
        s_ctx.settings->resetToDefaultsKeepingCalibration();
        s_ctx.settings->save();
        s_ctx.settings->log();
        config_apply::afterChange(before, true);
        std::printf("back to the compiled-in defaults; the receiver's calibration is kept\n");
        return 0;
    }

    if (std::strcmp(argv[1], "set") != 0) {
        std::printf("usage: config [raw | reset | set <key> <value>]\n");
        return 1;
    }
    if (argc < 4) {
        std::printf("usage: config set <key> <value>\n");
        return 1;
    }
    if (!applyOne(argv[2], argv[3])) {
        return 1;
    }
    std::printf("%s = %s\n", argv[2], argv[3]);
    return 0;
}

int cmdHostname(void *, int argc, char **argv)
{
    if (s_ctx.settings == nullptr) {
        std::printf("not started yet\n");
        return 1;
    }
    if (argc < 2) {
        std::printf("hostname: %s\n", s_ctx.settings->hostname().c_str());
        return 0;
    }
    if (std::strlen(argv[1]) > Settings::kMaxHostnameLen) {
        std::printf("at most %u characters -- truncating\n",
                    static_cast<unsigned>(Settings::kMaxHostnameLen));
    }
    return applyOne("hostname", argv[1]) ? 0 : 1;
}

int cmdServe(void *, int argc, char **argv)
{
    if (s_ctx.settings == nullptr) {
        std::printf("not started yet\n");
        return 1;
    }
    if (argc < 2) {
        std::printf("serveNtp: %s\n", s_ctx.settings->serveNtp() ? "on" : "off");
        return 0;
    }
    const std::string value = argv[1];
    if (value != "on" && value != "off") {
        std::printf("usage: serve <on|off>\n");
        return 1;
    }
    return applyOne("serveNtp", value) ? 0 : 1;
}

int cmdPtp(void *, int argc, char **argv)
{
    if (s_ctx.settings == nullptr) {
        std::printf("not started yet\n");
        return 1;
    }
    if (argc < 2) {
        const ptp::Stats st = ptp::stats();
        std::printf("ptp %s, domain %u, priority1 %u\n", ptp::modeText(ptp::mode()),
                    static_cast<unsigned>(s_ctx.settings->ptpDomain()),
                    static_cast<unsigned>(s_ctx.settings->ptpPriority1()));
        std::printf("frames %u  sync %u  announce %u  delay_resp %u  tx_errors %u\n",
                    static_cast<unsigned>(st.frames), static_cast<unsigned>(st.syncSent),
                    static_cast<unsigned>(st.announceSent), static_cast<unsigned>(st.delayResp),
                    static_cast<unsigned>(st.txErrors));
        return 0;
    }
    const std::string value = argv[1];
    if (value != "off" && value != "master" && value != "slave") {
        std::printf("usage: ptp [off|master|slave]\n");
        return 1;
    }
    return applyOne("ptpMode", value) ? 0 : 1;
}

int cmdTimesource(void *, int argc, char **argv)
{
    if (s_ctx.settings == nullptr) {
        std::printf("not started yet\n");
        return 1;
    }
    if (argc < 2) {
        std::printf("timeSource: %s\n", s_ctx.settings->timeSourceText().c_str());
        return 0;
    }
    const std::string value = argv[1];
    if (value != "off" && value != "dhcp" && value != "static" && value != "gps" &&
        value != "auto") {
        std::printf("usage: timesource <off|dhcp|static|gps|auto>\n");
        return 1;
    }
    return applyOne("timeSource", value) ? 0 : 1;
}

int cmdNtpServer(void *, int argc, char **argv)
{
    if (s_ctx.settings == nullptr) {
        std::printf("not started yet\n");
        return 1;
    }
    if (argc < 2) {
        std::printf("ntpServer: %s\n", s_ctx.settings->ntpServer().c_str());
        return 0;
    }
    return applyOne("ntpServer", argv[1]) ? 0 : 1;
}

int cmdLog(void *, int argc, char **argv)
{
    if (s_ctx.settings == nullptr) {
        std::printf("not started yet\n");
        return 1;
    }
    if (argc < 3) {
        std::printf("log sink: %s:%s\n", s_ctx.settings->logHost().c_str(),
                    s_ctx.settings->logPort().c_str());
        return 0;
    }
    return applyOne("logHost", argv[1]) && applyOne("logPort", argv[2]) ? 0 : 1;
}

/* Status in one screen; everything here is also in /healthz. */
int cmdStatus(void *, int, char **)
{
    if (s_ctx.settings == nullptr) {
        std::printf("not started yet\n");
        return 1;
    }
    const esp_app_desc_t *desc = esp_app_get_description();
    std::printf("version  : %s\n", desc != nullptr ? desc->version : "?");
    std::printf("uptime   : %lld s, %s boots\n",
                static_cast<long long>(esp_timer_get_time() / 1000000),
                s_ctx.settings->boots().c_str());
    std::printf("link     : %s\n", net_state::linkUp() ? "up" : "down");
    printAddressing();
    const std::string global = net_state::ipv6Global();
    std::printf("ipv6     : %s / %s\n", net_state::ipv6LinkLocal().c_str(),
                global.empty() ? "(no global)" : global.c_str());

    const GpsTime::Status     gps = GpsTime::instance().status();
    const GpsTime::ReplyFacts rf  = GpsTime::instance().replyFacts();
    std::printf("fix      : %u, %u satellites, anchored %s\n", static_cast<unsigned>(gps.fixType),
                static_cast<unsigned>(gps.satellites), gps.anchored ? "yes" : "no");
    std::printf("mode     : %s%s\n", gps.timeMode.c_str(),
                gps.holdValidated ? " (survey-validated)" : "");
    std::printf("serving  : owner %s for %u s, stratum %u%s, locked %s\n",
                ClockSource::name(ClockSource::instance().owner()),
                static_cast<unsigned>(ClockSource::instance().ageS()),
                static_cast<unsigned>(rf.stratum), rf.demoted ? " (demoted)" : "",
                gps.locked ? "yes" : "no");
    std::printf("dispersion: %.1f us\n", static_cast<double>(rf.dispersionNs) / 1000.0);
    return 0;
}

/* The API token, which is what makes POST /config and POST /firmware refuse a
 * stranger. Set over the console when the token is unknown or lost: that needs
 * the cable, which is the point. */
int cmdToken(void *, int argc, char **argv)
{
    ApiAuth    &auth = ApiAuth::instance();
    const char *what = argc > 1 ? argv[1] : "";

    if (argc == 1) {
        std::printf("token %s\n", auth.required() ? "set" : "not set: writes are open");
        return 0;
    }
    if (std::strcmp(what, "clear") == 0) {
        if (!auth.set("")) {
            std::printf("clearing the token failed: NVS refused\n");
            return 1;
        }
        std::printf("token cleared: POST /config and POST /firmware are open again\n");
        return 0;
    }
    if (std::strcmp(what, "set") != 0 || argc < 3) {
        std::printf("usage: token [set <value> | clear]\n");
        return 1;
    }
    if (!ApiAuth::valid(argv[2])) {
        std::printf("1..64 printable characters, no spaces\n");
        return 1;
    }
    if (!auth.set(argv[2])) {
        std::printf("storing the token failed: NVS refused\n");
        return 1;
    }
    std::printf("token set (%u characters): writes need X-Auth-Token\n",
                static_cast<unsigned>(auth.length()));
    return 0;
}

/* The log tail, which is otherwise only on the UART that resets the board when
 * it is opened. */
int cmdLogs(void *, int argc, char **argv)
{
    unsigned long want = 4096;
    if (argc > 1) {
        char *end = nullptr;
        want      = std::strtoul(argv[1], &end, 10);
        if (argv[1][0] < '0' || argv[1][0] > '9' || *end != '\0' || want == 0) {
            std::printf("usage: logs [bytes]\n");
            return 1;
        }
    }
    const std::string text = logring::tail(want);
    if (text.empty()) {
        std::printf("ring empty: %u bytes dropped since boot\n",
                    static_cast<unsigned>(logring::evicted()));
        return 0;
    }
    std::printf("%s", text.c_str());
    if (!text.empty() && text.back() != '\n') {
        std::printf("\n");
    }
    std::printf("-- %u bytes dropped since boot\n", static_cast<unsigned>(logring::evicted()));
    return 0;
}

/* MAC restart without HTTP, for a wedged link. */
int cmdEth(void *, int argc, char **argv)
{
    if (s_ctx.link == nullptr) {
        std::printf("not started yet\n");
        return 1;
    }
    if (argc == 1) {
        std::printf("link:%s  restarts:%u\n", net_state::linkUp() ? "up" : "down",
                    static_cast<unsigned>(s_ctx.link->restarts()));
        printAddressing();
        return 0;
    }
    if (std::strcmp(argv[1], "kick") == 0) {
        s_ctx.link->kickRx();
        std::printf("RX task kicked and poll demand issued\n");
        return 0;
    }
    if (std::strcmp(argv[1], "hardreset") == 0) {
        const esp_err_t err = s_ctx.link->hardRestart("console");
        std::printf("hardreset: %s (restarts now %u)\n", esp_err_to_name(err),
                    static_cast<unsigned>(s_ctx.link->restarts()));
        return err == ESP_OK ? 0 : 1;
    }
    if (std::strcmp(argv[1], "restart") != 0) {
        std::printf("usage: eth [restart|hardreset|kick]\n");
        return 1;
    }
    const esp_err_t err = s_ctx.link->restart("console");
    std::printf("restart: %s (restarts now %u)\n", esp_err_to_name(err),
                static_cast<unsigned>(s_ctx.link->restarts()));
    return err == ESP_OK ? 0 : 1;
}

/* Receiver commands that start or stop something; settings are under
 * `config set`. */
int cmdGps(void *, int argc, char **argv)
{
    GpsTime &gps = GpsTime::instance();
    if (argc == 3 && std::strcmp(argv[1], "pause") == 0) {
        /* Stops the heartbeat without blocking the task, so the supervisor can
         * be tested on demand. Two minutes of pause is a reboot. */
        const long s = std::strtol(argv[2], nullptr, 10);
        gps.pauseFor(static_cast<uint32_t>(s < 1 ? 1 : s));
        std::printf("gps task paused for %ld s\n", s);
        return 0;
    }
    if (argc == 1) {
        const GpsTime::Status st = gps.status();
        std::printf("fix %u, %u satellites, anchored %s, mode %s\n",
                    static_cast<unsigned>(st.fixType), static_cast<unsigned>(st.satellites),
                    st.anchored ? "yes" : "no", st.timeMode.c_str());
        std::printf("survey: %s, %.0f s of %.0f s, %u obs\n",
                    st.svinValid ? "valid" : "not validated", st.svinDurS, st.svinTargetS,
                    static_cast<unsigned>(st.svinObs));
        return 0;
    }
    if (std::strcmp(argv[1], "survey") == 0) {
        const char *what = argc > 2 ? argv[2] : "";
        if (std::strcmp(what, "stop") == 0) {
            gps.requestSurvey(false);
            std::printf("survey stop queued: back to a moving position\n");
            return 0;
        }
        if (std::strcmp(what, "fix") == 0) {
            gps.requestFixPosition();
            std::printf("lock queued: the receiver's own mean becomes the held position\n");
            return 0;
        }
        std::printf("usage: gps survey <stop|fix>  (parameters: config set gpsSurvey H,MM)\n");
        return 1;
    }
    if (std::strcmp(argv[1], "reset") == 0) {
        const char *what = argc > 2 ? argv[2] : "soft";
        if (std::strcmp(what, "soft") == 0) {
            gps.requestReset();
        } else if (std::strcmp(what, "hard") == 0) {
            gps.requestReset(false, true);
        } else if (std::strcmp(what, "power") == 0) {
            gps.requestReset(false, false, true);
        } else if (std::strcmp(what, "cold") == 0) {
            gps.requestReset(true);
        } else {
            std::printf("usage: gps reset [soft|hard|power|cold]\n");
            return 1;
        }
        std::printf("reset (%s) queued\n", what);
        return 0;
    }
    if (std::strcmp(argv[1], "ant") == 0) {
        const char *what = argc > 2 ? argv[2] : "";
        if (std::strcmp(what, "on") != 0 && std::strcmp(what, "off") != 0) {
            std::printf("usage: gps ant <on|off>\n");
            return 1;
        }
        gps.requestAntennaBias(std::strcmp(what, "on") == 0);
        std::printf("antenna bias %s queued\n", what);
        return 0;
    }
    if (std::strcmp(argv[1], "gnss") == 0) {
        if (argc < 3) {
            std::printf("usage: gps gnss <hex mask>\n");
            return 1;
        }
        char      *end  = nullptr;
        const long mask = std::strtol(argv[2], &end, 16);
        /* The same 7-bit mask HTTP uses. */
        if (end == argv[2] || *end != '\0' || mask <= 0 || mask > 0x7F) {
            std::printf("'%s' is not a hex mask, 1..7f\n", argv[2]);
            return 1;
        }
        gps.requestGnss(static_cast<uint8_t>(mask));
        std::printf("constellation mask 0x%02lx queued\n", mask);
        return 0;
    }
    if (std::strcmp(argv[1], "suppress") == 0) {
        if (argc < 3) {
            std::printf("usage: gps suppress <seconds>  (0 to stop)\n");
            return 1;
        }
        /* The same limit as HTTP, digits only: strtoul would read "-1" as huge. */
        char               *end    = nullptr;
        const unsigned long parsed = std::strtoul(argv[2], &end, 10);
        if (argv[2][0] < '0' || argv[2][0] > '9' || *end != '\0' || parsed > GpsTime::kMaxSuppressS) {
            std::printf("gps suppress: 0..3600 seconds\n");
            return 1;
        }
        const uint32_t seconds = static_cast<uint32_t>(parsed);
        gps.suppressPps(seconds);
        std::printf("edges %s\n", seconds == 0 ? "counted again"
                                               : "ignored: this is a holdover "
                                                 "and the reply says so");
        return 0;
    }
    if (std::strcmp(argv[1], "defaults") == 0) {
        gps.requestDefaults();
        std::printf("receiver configuration clear queued\n");
        return 0;
    }
    std::printf("usage: gps [survey <stop|fix> | reset [soft|hard|power|cold] | ant <on|off> | "
                "defaults]\n");
    return 1;
}

/* A hung task is invisible otherwise: the box keeps serving from what it already
 * knows, and a quiet receiver looks like a quiet receiver. */
int cmdTasks(void *, int, char **)
{
    static char buf[1400];
    std::memset(buf, 0, sizeof(buf));
    vTaskList(buf);
    std::printf("%-16s %-2s %-4s %-6s %-5s %s\n", "name", "st", "prio", "stack", "core", "state");
    std::printf("%s", buf);
    return 0;
}

int cmdIntr(void *, int, char **)
{
    return esp_intr_dump(stdout) == ESP_OK ? 0 : 1;
}

/* Where the network stops when the stack stops answering. lwIP's receive
 * counters show whether a frame reached the stack at all; the NTP and PTP
 * counters separate the socket from the raw receive hook. */
int cmdNetstat(void *, int, char **)
{
    const NtpServer          &server = NtpServer::instance();
    const NtpServer::Counters c      = server.counters();
    const ptp::Stats          p      = ptp::stats();
    std::printf("ntp  req %lu ans %lu kod %lu drop %lu limited %lu malformed %lu\n",
                static_cast<unsigned long>(server.requests()),
                static_cast<unsigned long>(c.answered), static_cast<unsigned long>(c.kod),
                static_cast<unsigned long>(c.dropped),
                static_cast<unsigned long>(server.limited()),
                static_cast<unsigned long>(server.malformed()));
    const ntp_fastpath::Counters fast = ntp_fastpath::counters();
    const NtpServer::Profile prof = server.profile();
    std::printf("prof n %llu avg total %u ref %u build %u send %u us | max total %u send %u\n",
                static_cast<unsigned long long>(prof.count),
                static_cast<unsigned>(prof.totalAvgUs),
                static_cast<unsigned>(prof.refAvgUs),
                static_cast<unsigned>(prof.buildAvgUs),
                static_cast<unsigned>(prof.sendAvgUs),
                static_cast<unsigned>(prof.totalMaxUs),
                static_cast<unsigned>(prof.sendMaxUs));
    std::printf("fast on %u depth %lu max %lu pushed %lu popped %lu dropped %lu serverDrops %lu\n",
                server.fastPathActive() ? 1u : 0u,
                static_cast<unsigned long>(ntp_fastpath::depth()),
                static_cast<unsigned long>(fast.maxDepth),
                static_cast<unsigned long>(fast.pushed),
                static_cast<unsigned long>(fast.popped),
                static_cast<unsigned long>(fast.dropped),
                static_cast<unsigned long>(server.fastDrops()));
    std::printf("ptp  rxstamps %lu txstamps %lu txmissing %lu txerrors %lu hits %lu\n",
                static_cast<unsigned long>(p.rxStamps),
                static_cast<unsigned long>(p.txStamps),
                static_cast<unsigned long>(p.txMissing),
                static_cast<unsigned long>(p.txErrors), static_cast<unsigned long>(p.hits));
    std::printf("rx   own %lu other %lu broadcast %lu multicast %lu arp %lu udp %lu\n",
                static_cast<unsigned long>(p.rxOwn), static_cast<unsigned long>(p.rxOther),
                static_cast<unsigned long>(p.rxBroadcast),
                static_cast<unsigned long>(p.rxMulticast),
                static_cast<unsigned long>(p.rxArp), static_cast<unsigned long>(p.rxUdp));
#if defined(CONFIG_LWIP_STATS)
    std::printf("lwip link rx %lu drop %lu | ip rx %lu drop %lu | udp rx %lu drop %lu memerr "
                "%lu | arp rx %lu drop %lu\n",
                static_cast<unsigned long>(lwip_stats.link.recv),
                static_cast<unsigned long>(lwip_stats.link.drop),
                static_cast<unsigned long>(lwip_stats.ip.recv),
                static_cast<unsigned long>(lwip_stats.ip.drop),
                static_cast<unsigned long>(lwip_stats.udp.recv),
                static_cast<unsigned long>(lwip_stats.udp.drop),
                static_cast<unsigned long>(lwip_stats.udp.memerr),
                static_cast<unsigned long>(lwip_stats.etharp.recv),
                static_cast<unsigned long>(lwip_stats.etharp.drop));
#endif
    esp_netif_t *esp_netif = net_state::netif();
    if (esp_netif != nullptr) {
        struct netif *netif = static_cast<struct netif *>(esp_netif_get_netif_impl(esp_netif));
        std::printf("netif up %d, flags 0x%04x, link %d\n", esp_netif_is_netif_up(esp_netif) ? 1 : 0,
                    netif != nullptr ? static_cast<unsigned>(netif->flags) : 0u,
                    netif != nullptr ? static_cast<int>(netif_is_link_up(netif)) : -1);
    }
    std::printf("macfilter 0x%08x\n", static_cast<unsigned>(REG_READ(EMAC_MACFRAMEFILTER_REG)));
    const uint32_t maccfg = REG_READ(EMAC_MACCONFIGURATION_REG);
    std::printf("maccfg 0x%08x receiver %u\n", static_cast<unsigned>(maccfg),
                (maccfg & EMAC_RE) ? 1u : 0u);
    const uint32_t dma = REG_READ(EMAC_STATUS_REG);
    std::printf("dma 0x%08x rxstate %u txstate %u ri %u ru %u rps %u ovf %u\n",
                static_cast<unsigned>(dma), static_cast<unsigned>((dma >> EMAC_RS_S) & 7u),
                static_cast<unsigned>((dma >> EMAC_TS_S) & 7u), (dma & EMAC_RI_M) ? 1u : 0u,
                (dma & EMAC_RU_M) ? 1u : 0u, (dma & EMAC_RPS_M) ? 1u : 0u,
                (dma & EMAC_OVF_M) ? 1u : 0u);
    return 0;
}

void add(const char *name, const char *help, const char *hint,
         esp_console_cmd_func_with_context_t func)
{
    const esp_console_cmd_t cmd = {
        .command        = name,
        .help           = help,
        .hint           = hint,
        .func           = nullptr,
        .argtable       = nullptr,
        .func_w_context = func,
        .context        = &s_ctx,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
}

}  // namespace

esp_err_t console::start()
{
    s_ctx.settings = &Settings::instance();
    s_ctx.link     = &EthernetLink::instance();

    esp_console_repl_config_t repl = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl.prompt                    = kPrompt;
    repl.max_cmdline_length        = 512;
    repl.task_stack_size = 6144;
    repl.task_core_id    = cores::kWork;

    esp_console_register_help_command();
    register_system_common();
    register_nvs();

    add("net", "Show or set addressing", "[dhcp | static <cidr> <gateway> [dns]]", cmdNet);
    add("config", "Show (pretty, or raw), set or reset the stored config",
        "[raw | reset | set <key> <value>]", cmdConfig);
    add("console", "Debug console on (prompt, log silenced) or off (log stream)", "[on | off]",
        cmdConsole);
    add("hostname", "Show or set the DHCP hostname", "[name]", cmdHostname);
    add("serve", "Serve NTP on udp/123", "<on|off>", cmdServe);
    add("ptp", "PTP state, or off / master / slave", "[off|master|slave]", cmdPtp);
    add("timesource", "Where the clock comes from", "<off|dhcp|static|gps|auto>", cmdTimesource);
    add("ntpserver", "Upstream server for timeSource=static", "[host]", cmdNtpServer);
    add("log", "UDP log sink", "[<ip> <port>]", cmdLog);
    add("status", "One screen: link, addressing, fix, serving", "", cmdStatus);
    add("logs", "Print the tail of the log kept in RAM", "[bytes]", cmdLogs);
    add("token", "Show, set or clear the API token that writes and the log need", "[set <value> | clear]",
        cmdToken);
    add("intr", "Which interrupt is on which core", "", cmdIntr);
    add("tasks", "Every task with its state and stack high-water mark", "", cmdTasks);
    add("netstat", "Responder, fast ring, raw stamp and DMA counters", "", cmdNetstat);
    add("eth", "Link state, MAC restart or a receive recovery", "[restart|hardreset|kick]",
        cmdEth);
    add("gps", "Receiver state, survey, reset, antenna, mask, holdover test",
        "[survey <stop|fix> | reset [soft|hard|power|cold] | ant <on|off> | gnss <hex> | "
        "suppress <s> | defaults]",
        cmdGps);

    /* UART0 on this board (the USB-C port is a CH343 bridge to it). */
    esp_console_repl_t *handle = nullptr;
    esp_err_t           err    = ESP_FAIL;
#if defined(CONFIG_ESP_CONSOLE_UART_DEFAULT) || defined(CONFIG_ESP_CONSOLE_UART_CUSTOM)
    const esp_console_dev_uart_config_t hw = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    err                                    = esp_console_new_repl_uart(&hw, &repl, &handle);
#elif defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG)
    const esp_console_dev_usb_serial_jtag_config_t hw =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    err = esp_console_new_repl_usb_serial_jtag(&hw, &repl, &handle);
#elif defined(CONFIG_ESP_CONSOLE_USB_CDC)
    const esp_console_dev_usb_cdc_config_t hw = ESP_CONSOLE_DEV_CDC_CONFIG_DEFAULT();
    err                                       = esp_console_new_repl_usb_cdc(&hw, &repl, &handle);
#endif
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "repl: %s", esp_err_to_name(err));
        return err;
    }
    /* The REPL task stays parked; the reader task owns the port. */
    (void)handle;

    if (xTaskCreatePinnedToCore(&readerTask, "console_in", 6144, nullptr, 5, nullptr,
                                cores::kWork) != pdPASS) {
        ESP_LOGE(TAG, "no reader task");
        return ESP_ERR_NO_MEM;
    }
    std::printf("logging -- 'console on' for the prompt\r\n");
    std::fflush(stdout);
    return ESP_OK;
}
