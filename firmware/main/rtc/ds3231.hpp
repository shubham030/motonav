#pragma once
#include <cstdint>

#include "sw_i2c.hpp"

// DS3231 real-time clock (I2C addr 0x68, on the software bus). Gives the sensor
// a real wall-clock even before any GPS fix, so every SD log is dated. The OSF
// ("oscillator stop") flag tells us if backup power was ever lost — if so the
// held time is meaningless and must be re-set (from GPS or the phone).
namespace motonav::rtc {

class Ds3231 {
public:
    static constexpr uint8_t kAddr = 0x68;

    bool begin(SwI2c* bus);          // probe the chip
    bool lostPower();                // OSF set -> time was lost, needs re-setting
    bool readEpoch(int64_t& epoch);  // current time as Unix epoch (UTC seconds)
    bool setEpoch(int64_t epoch);    // set the clock + clear OSF
    bool readTempC(float& c);        // on-chip temperature (bonus, ±3 °C)

private:
    SwI2c* bus_ = nullptr;
    void clearOsf();
};

}  // namespace motonav::rtc
