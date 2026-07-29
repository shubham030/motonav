#include "ds3231.hpp"

#include "time_bcd.hpp"

namespace motonav::rtc {

namespace {
constexpr uint8_t kRegTime = 0x00;    // sec,min,hour,dow,date,month,year
constexpr uint8_t kRegStatus = 0x0F;  // bit7 = OSF (oscillator stop flag)
constexpr uint8_t kRegTemp = 0x11;    // int8 °C + 0x12 fractional (bits 7:6)
}  // namespace

bool Ds3231::begin(SwI2c* bus) {
    bus_ = bus;
    return bus_ != nullptr && bus_->probe(kAddr);
}

bool Ds3231::lostPower() {
    uint8_t s = 0;
    if (!bus_ || !bus_->readReg(kAddr, kRegStatus, &s, 1)) return true;  // treat unreadable as lost
    return (s & 0x80) != 0;
}

void Ds3231::clearOsf() {
    uint8_t s = 0;
    if (bus_ && bus_->readReg(kAddr, kRegStatus, &s, 1)) {
        s &= ~0x80;
        bus_->writeReg(kAddr, kRegStatus, &s, 1);
    }
}

bool Ds3231::readEpoch(int64_t& epoch) {
    uint8_t r[7] = {};
    if (!bus_ || !bus_->readReg(kAddr, kRegTime, r, 7)) return false;
    epoch = regs_to_epoch(r);
    return true;
}

bool Ds3231::setEpoch(int64_t epoch) {
    uint8_t r[7] = {};
    epoch_to_regs(epoch, r);
    if (!bus_ || !bus_->writeReg(kAddr, kRegTime, r, 7)) return false;
    clearOsf();  // time is now valid
    return true;
}

bool Ds3231::readTempC(float& c) {
    uint8_t t[2] = {};
    if (!bus_ || !bus_->readReg(kAddr, kRegTemp, t, 2)) return false;
    c = static_cast<int8_t>(t[0]) + (t[1] >> 6) * 0.25f;
    return true;
}

}  // namespace motonav::rtc
