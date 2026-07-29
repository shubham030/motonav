// Host unit test for the DS3231 time/BCD core. Compile + run:
//   g++ -std=c++17 -I ../main test_time.cpp -o test_time && ./test_time
// Uses the host's timegm() as an independent oracle for the epoch math.
#include "rtc/time_bcd.hpp"

#include <ctime>
#include <cstdio>
#include <cstdlib>

using namespace motonav::rtc;

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); ++fails; } } while (0)

static int64_t oracle(int y, int mo, int d, int h, int mi, int s) {
    std::tm tm{};
    tm.tm_year = y - 1900; tm.tm_mon = mo - 1; tm.tm_mday = d;
    tm.tm_hour = h; tm.tm_min = mi; tm.tm_sec = s;
    return static_cast<int64_t>(timegm(&tm));
}

int main() {
    // BCD round-trips
    for (int v = 0; v < 100; ++v)
        CHECK(bcd2dec(dec2bcd(static_cast<uint8_t>(v))) == v, "bcd roundtrip %d", v);
    CHECK(dec2bcd(45) == 0x45, "dec2bcd 45");
    CHECK(bcd2dec(0x59) == 59, "bcd2dec 0x59");

    // to_epoch vs timegm oracle across a range of dates
    const int cases[][6] = {
        {1970, 1, 1, 0, 0, 0}, {2000, 1, 1, 0, 0, 0}, {2026, 7, 15, 14, 30, 22},
        {2024, 2, 29, 23, 59, 59}, {2099, 12, 31, 12, 0, 0}, {2026, 1, 1, 0, 0, 0},
        {2036, 6, 30, 6, 15, 45},
    };
    for (auto& c : cases) {
        DateTime t{c[0], (uint8_t)c[1], (uint8_t)c[2], (uint8_t)c[3], (uint8_t)c[4], (uint8_t)c[5]};
        int64_t got = to_epoch(t), want = oracle(c[0], c[1], c[2], c[3], c[4], c[5]);
        CHECK(got == want, "to_epoch %04d-%02d-%02d %02d:%02d:%02d got %lld want %lld",
              c[0], c[1], c[2], c[3], c[4], c[5], (long long)got, (long long)want);
        // from_epoch inverse
        DateTime b = from_epoch(got);
        CHECK(b.year == t.year && b.month == t.month && b.day == t.day && b.hour == t.hour &&
              b.minute == t.minute && b.second == t.second, "from_epoch inverse %lld", (long long)got);
    }

    // DS3231 register <-> epoch round-trip
    {
        int64_t e = oracle(2026, 7, 15, 14, 30, 22);
        uint8_t r[7];
        epoch_to_regs(e, r);
        CHECK(r[0] == 0x22 && r[1] == 0x30 && r[2] == 0x14 && r[4] == 0x15 && r[5] == 0x07 && r[6] == 0x26,
              "epoch_to_regs BCD");
        CHECK(regs_to_epoch(r) == e, "regs roundtrip");
    }

    // build_epoch parses compiler date/time strings
    CHECK(build_epoch("Jul 15 2026", "14:30:22") == oracle(2026, 7, 15, 14, 30, 22), "build_epoch");
    CHECK(build_epoch("Jan  1 2026", "00:00:00") == oracle(2026, 1, 1, 0, 0, 0), "build_epoch pad-day");

    if (fails == 0) std::printf("all time tests passed\n");
    return fails ? 1 : 0;
}
