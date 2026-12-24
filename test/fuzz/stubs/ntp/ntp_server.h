#pragma once
#include <cstdint>
class NtpServer {
public:
    static NtpServer &instance();
    bool fastPathActive();
    void noteFastIngress(bool);
    void wake();
};
