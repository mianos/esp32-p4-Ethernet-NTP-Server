#pragma once
#include <cstdint>
class GpsTime {
public:
    struct ReplyFacts { bool locked = false; bool demoted = false; };
    static GpsTime &instance();
    int leapSeconds() const;
    ReplyFacts replyFacts() const;
    void dropPhcAnchor();
};
