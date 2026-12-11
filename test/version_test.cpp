/* Host tests for the version ordering the upload path uses to refuse an older
 * image: `git describe` output, which is what the build actually stamps.
 *
 * These compile main/app/version.h itself, not a twin of it.
 *
 *     ./test/run.sh
 */
#include <cstdio>

#include "app/version.h"

namespace {

int gChecks = 0;
int gFailed = 0;

void expectEq(const char *what, long want, long got, int line)
{
    ++gChecks;
    if (want != got) {
        ++gFailed;
        std::printf("  FAIL %s:%d  %s: want %ld, got %ld\n", __FILE__, line, what, want, got);
    }
}

#define EXPECT(what, want, got) \
    expectEq((what), static_cast<long>(want), static_cast<long>(got), __LINE__)

void testFields()
{
    const appversion::Parsed p = appversion::parse("v1.2.3-45-gabc1234");
    EXPECT("major", 1, p.field[0]);
    EXPECT("minor", 2, p.field[1]);
    EXPECT("patch", 3, p.field[2]);
    EXPECT("count", 45, p.count);
    EXPECT("parses", 1, p.ok);

    EXPECT("no leading v", 2, appversion::parse("2.0.5").field[0]);
    EXPECT("bare major parses", 1, appversion::parse("7").ok);
    EXPECT("bare major has no count", 0, appversion::parse("7").count);
    EXPECT("dirty suffix keeps the count", 117, appversion::parse("v1.0.0-117-gc91c382-dirty").count);
    EXPECT("dirty alone is no count", 0, appversion::parse("v1.0.0-dirty").count);
}

void testUnparseable()
{
    EXPECT("empty is not parsed", 0, appversion::parse("").ok);
    EXPECT("null is not parsed", 0, appversion::parse(nullptr).ok);
    EXPECT("a name is not parsed", 0, appversion::parse("head").ok);
    EXPECT("v alone is not parsed", 0, appversion::parse("v").ok);
}

void testOrdering()
{
    EXPECT("older patch", 1, appversion::older("v1.0.1", "v1.0.2"));
    EXPECT("older minor", 1, appversion::older("v1.1.9", "v1.2.0"));
    EXPECT("older major", 1, appversion::older("v0.9.9", "v1.0.0"));
    EXPECT("newer patch", 0, appversion::older("v1.0.3", "v1.0.2"));
    EXPECT("same version", 0, appversion::older("v1.0.0", "v1.0.0"));
    EXPECT("fewer commits is older", 1, appversion::older("v1.0.0-116-gabc", "v1.0.0-117-gdef"));
    EXPECT("more commits is newer", 0, appversion::older("v1.0.0-118-gabc", "v1.0.0-117-gdef"));
    EXPECT("a tag beats its own commits", 1, appversion::older("v1.0.0", "v1.0.0-1-gabc"));

    /* An unparseable version never blocks an upload. */
    EXPECT("unparseable is not older", 0, appversion::older("head", "v1.0.0"));
    EXPECT("nothing running is not older", 0, appversion::older("v1.0.0", ""));
}

/* The upload path refuses an image whose project name is not this one. */
void testProject()
{
    EXPECT("same name", 1, appversion::sameProject("esp32p4_ntp", "esp32p4_ntp"));
    EXPECT("another project", 0, appversion::sameProject("bedroom_panel", "esp32p4_ntp"));
    EXPECT("a prefix is not the same name", 0, appversion::sameProject("esp32p4", "esp32p4_ntp"));
    EXPECT("a longer name is not the same", 0,
           appversion::sameProject("esp32p4_ntp2", "esp32p4_ntp"));
    EXPECT("case differs", 0, appversion::sameProject("ESP32P4_NTP", "esp32p4_ntp"));
    EXPECT("an unnamed image is refused", 0, appversion::sameProject("", "esp32p4_ntp"));
    EXPECT("a null name is refused", 0, appversion::sameProject(nullptr, "esp32p4_ntp"));
    EXPECT("nothing running allows the upload", 1, appversion::sameProject("anything", nullptr));
}

}  // namespace

int main()
{
    testFields();
    testUnparseable();
    testOrdering();
    testProject();

    std::printf("%d checks, %d failed\n", gChecks, gFailed);
    return gFailed == 0 ? 0 : 1;
}
