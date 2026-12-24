// ASan/UBSan harness for settings JSON application and parsing helpers.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "app/text.h"

static uint64_t s = 0xabcdef123456789ULL;
static uint32_t rnd()
{
    s ^= s >> 12;
    s ^= s << 25;
    s ^= s >> 27;
    return static_cast<uint32_t>((s * 0x2545F4914F6CDD1DULL) >> 32);
}
static uint32_t rndn(uint32_t n) { return n == 0 ? 0 : rnd() % n; }

int main()
{
    long long cases = 0;
    for (int iter = 0; iter < 2000000; ++iter) {
        size_t len = rndn(300);
        std::vector<uint8_t> b(len);
        for (auto &x : b) x = static_cast<uint8_t>(rnd());
        std::string_view sv(reinterpret_cast<const char *>(b.data()), b.size());
        char buf[32];
        std::memcpy(buf, b.empty() ? "" : reinterpret_cast<const char *>(b.data()),
                    b.size() < sizeof(buf) - 1 ? b.size() : sizeof(buf) - 1);
        buf[b.size() < sizeof(buf) - 1 ? b.size() : sizeof(buf) - 1] = '\0';
        text::put(buf, "{}", sv);
        if (std::strlen(buf) >= sizeof(buf)) { std::printf("put not terminated\n"); return 2; }
        unsigned u = 0;
        (void)text::getList(sv, ',', u, u, u);
        (void)text::toNumber<unsigned>(sv);
        ++cases;
    }
    std::printf("settings/text: %lld cases, no overflow\n", cases);
    return 0;
}
