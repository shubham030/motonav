#pragma once
// Pure time helpers for the DS3231 RTC — no ESP/hardware deps, so they compile
// and unit-test on the host (see test/test_time.cpp). The DS3231 stores the
// calendar in BCD; we convert to/from a Unix epoch (UTC) using Howard Hinnant's
// civil-days algorithm (timezone-free and deterministic — mktime/timegm depend
// on TZ and aren't reliable in newlib on the C3).
#include <cstdint>

namespace motonav::rtc {

inline uint8_t bcd2dec(uint8_t b) { return static_cast<uint8_t>((b >> 4) * 10 + (b & 0x0F)); }
inline uint8_t dec2bcd(uint8_t d) { return static_cast<uint8_t>(((d / 10) << 4) | (d % 10)); }

// Days from 1970-01-01 to y-m-d (proleptic Gregorian; m in 1..12, d in 1..31).
inline int64_t days_from_civil(int y, unsigned m, unsigned d) {
    y -= (m <= 2);
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + static_cast<int64_t>(doe) - 719468;
}

inline void civil_from_days(int64_t z, int& y, unsigned& m, unsigned& d) {
    z += 719468;
    const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = static_cast<unsigned>(z - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const int yr = static_cast<int>(yoe) + static_cast<int>(era) * 400;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    d = doy - (153 * mp + 2) / 5 + 1;
    m = mp + (mp < 10 ? 3 : -9);
    y = yr + (m <= 2);
}

struct DateTime {
    int year = 1970;      // full year (e.g. 2026)
    uint8_t month = 1;    // 1..12
    uint8_t day = 1;      // 1..31
    uint8_t hour = 0;     // 0..23
    uint8_t minute = 0;   // 0..59
    uint8_t second = 0;   // 0..59
};

inline int64_t to_epoch(const DateTime& t) {
    return days_from_civil(t.year, t.month, t.day) * 86400 +
           t.hour * 3600 + t.minute * 60 + t.second;
}

inline DateTime from_epoch(int64_t epoch) {
    int64_t days = epoch / 86400;
    int64_t secs = epoch % 86400;
    if (secs < 0) { secs += 86400; --days; }
    int y; unsigned m, d;
    civil_from_days(days, y, m, d);
    DateTime t{};
    t.year = y; t.month = static_cast<uint8_t>(m); t.day = static_cast<uint8_t>(d);
    t.hour = static_cast<uint8_t>(secs / 3600);
    t.minute = static_cast<uint8_t>((secs % 3600) / 60);
    t.second = static_cast<uint8_t>(secs % 60);
    return t;
}

// DS3231 registers 0x00..0x06: sec, min, hour(24h), day-of-week, date, month(+century bit7), year(00-99).
inline int64_t regs_to_epoch(const uint8_t r[7]) {
    DateTime t{};
    t.second = bcd2dec(r[0] & 0x7F);
    t.minute = bcd2dec(r[1] & 0x7F);
    t.hour   = bcd2dec(r[2] & 0x3F);   // assume 24-hour mode (bit6 == 0)
    t.day    = bcd2dec(r[4] & 0x3F);
    t.month  = bcd2dec(r[5] & 0x1F);
    t.year   = 2000 + bcd2dec(r[6]);
    return to_epoch(t);
}

inline void epoch_to_regs(int64_t epoch, uint8_t r[7]) {
    const DateTime t = from_epoch(epoch);
    const int64_t days = days_from_civil(t.year, t.month, t.day);
    r[0] = dec2bcd(t.second);
    r[1] = dec2bcd(t.minute);
    r[2] = dec2bcd(t.hour);            // 24-hour mode (bit6 = 0)
    r[3] = static_cast<uint8_t>((((days % 7) + 11) % 7) + 1);  // day-of-week 1..7 (Mon=1)
    r[4] = dec2bcd(t.day);
    r[5] = dec2bcd(t.month);           // century bit (bit7) = 0
    r[6] = dec2bcd(static_cast<uint8_t>(t.year - 2000));
}

// Compiler build timestamp -> epoch, from __DATE__ ("Mmm  d yyyy") + __TIME__ ("hh:mm:ss").
// Seeds the RTC on first boot when it has never been set. Note: this is the build
// machine's LOCAL time, so it's only approximate until GPS/phone sets true UTC.
inline int64_t build_epoch(const char* date, const char* time) {
    const char* mons = "JanFebMarAprMayJunJulAugSepOctNovDec";
    DateTime t{};
    for (int i = 0; i < 12; ++i)
        if (date[0] == mons[i * 3] && date[1] == mons[i * 3 + 1] && date[2] == mons[i * 3 + 2]) {
            t.month = static_cast<uint8_t>(i + 1);
            break;
        }
    const int d10 = (date[4] == ' ') ? 0 : (date[4] - '0');
    t.day    = static_cast<uint8_t>(d10 * 10 + (date[5] - '0'));
    t.year   = (date[7] - '0') * 1000 + (date[8] - '0') * 100 + (date[9] - '0') * 10 + (date[10] - '0');
    t.hour   = static_cast<uint8_t>((time[0] - '0') * 10 + (time[1] - '0'));
    t.minute = static_cast<uint8_t>((time[3] - '0') * 10 + (time[4] - '0'));
    t.second = static_cast<uint8_t>((time[6] - '0') * 10 + (time[7] - '0'));
    return to_epoch(t);
}

}  // namespace motonav::rtc
