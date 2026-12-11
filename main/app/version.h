/* Ordering for the version strings this build produces.
 *
 * `git describe` gives "v1.0.0-117-gc91c382", or with a dirty tree
 * "v1.0.0-117-gc91c382-dirty". The upload path uses this to refuse an image
 * older than the one running, which it can only do if it can order the two.
 *
 * Plain values in, a decision out, no ESP-IDF headers: the host test states
 * each case (test/version_test.cpp). */
#pragma once

#include <cstddef>

namespace appversion {

struct Parsed {
    int  field[3] = {0, 0, 0}; /* major, minor, patch */
    int  count    = 0;         /* commits since the tag, 0 when absent */
    bool ok       = false;     /* false: nothing to order by */
};

/* Read "v?MAJOR[.MINOR[.PATCH]][-COUNT]"; anything else is not parsed. */
inline Parsed parse(const char *text)
{
    Parsed p;
    if (text == nullptr || text[0] == '\0') {
        return p;
    }
    const char *s = text;
    if (*s == 'v' || *s == 'V') {
        ++s;
    }
    bool any = false;
    for (int i = 0; i < 3; ++i) {
        if (*s < '0' || *s > '9') {
            break;
        }
        int v = 0;
        while (*s >= '0' && *s <= '9') {
            if (v < 100000) { /* a silly field cannot overflow the compare */
                v = v * 10 + (*s - '0');
            }
            ++s;
            any = true;
        }
        p.field[i] = v;
        if (*s != '.') {
            break;
        }
        ++s;
    }
    if (!any) {
        return p;
    }
    /* The commit count follows a hyphen, when there is one. */
    if (*s == '-') {
        ++s;
        int v = 0;
        bool digits = false;
        while (*s >= '0' && *s <= '9') {
            if (v < 1000000) {
                v = v * 10 + (*s - '0');
            }
            ++s;
            digits = true;
        }
        if (digits) {
            p.count = v;
        }
    }
    p.ok = true;
    return p;
}

/* True only when both parse and `a` is strictly older than `b`. An
 * unparseable version never blocks an upload: refuse only what is understood. */
inline bool older(const char *a, const char *b)
{
    const Parsed pa = parse(a);
    const Parsed pb = parse(b);
    if (!pa.ok || !pb.ok) {
        return false;
    }
    for (int i = 0; i < 3; ++i) {
        if (pa.field[i] != pb.field[i]) {
            return pa.field[i] < pb.field[i];
        }
    }
    return pa.count < pb.count;
}

/* True when an uploaded image belongs to this project.
 *
 * `running` may be null on a build without a description, in which case there is
 * nothing to compare against and the upload is allowed; an incoming image with
 * no name is refused, because an empty name matches nothing. */
inline bool sameProject(const char *incoming, const char *running)
{
    if (running == nullptr) {
        return true;
    }
    if (incoming == nullptr || incoming[0] == '\0') {
        return false;
    }
    const char *a = incoming;
    const char *b = running;
    while (*a != '\0' && *a == *b) {
        ++a;
        ++b;
    }
    return *a == *b;
}

}  // namespace appversion
