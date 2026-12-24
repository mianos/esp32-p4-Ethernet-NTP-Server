#include "ntp/request.h"

#include <cstdint>
#include <cstdio>

using ntp_request::classify;
using ntp_request::ParseResult;

namespace {

int checks = 0;
int failed = 0;

void check(const char *what, bool ok)
{
    ++checks;
    if (!ok) {
        ++failed;
        std::printf("FAIL %s\n", what);
    }
}

}  // namespace

int main()
{
    /* Modern client requests. */
    check("v3 mode 3 accepted", classify(48, 0x1b) == ParseResult::Ok);
    check("v4 mode 3 accepted", classify(48, 0x23) == ParseResult::Ok);
    /* Legacy v1/v2 clients share the 48-byte header and are now answered. */
    check("v1 mode 3 accepted", classify(48, 0x0b) == ParseResult::Ok);
    check("v2 mode 3 accepted", classify(48, 0x13) == ParseResult::Ok);
    check("v1 with extension accepted", classify(68, 0x0b) == ParseResult::Ok);

    check("short rejected", classify(47, 0x1b) == ParseResult::Short);
    check("zero length rejected", classify(0, 0x00) == ParseResult::Short);
    check("v1 mode 0 legacy bucket", classify(48, 0x08) == ParseResult::BadVersion);
    check("v2 mode 7 wrong mode", classify(48, 0x17) == ParseResult::BadMode);
    check("v3 mode 1 wrong mode", classify(48, 0x19) == ParseResult::BadMode);
    check("v4 mode 4 server reply wrong mode", classify(48, 0x24) == ParseResult::BadMode);
    check("version 0 bad version", classify(48, 0x03) == ParseResult::BadVersion);
    check("version 5 bad version", classify(48, 0x2b) == ParseResult::BadVersion);
    check("version 7 bad version", classify(48, 0x3b) == ParseResult::BadVersion);
    check("mode 6 with version 3 deferred as wrong mode", classify(48, 0x1e) == ParseResult::BadMode);

    std::printf("request: %d checks, %d failed\n", checks, failed);
    return failed == 0 ? 0 : 1;
}
