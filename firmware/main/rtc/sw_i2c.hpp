#pragma once
#include <cstdint>

// Minimal bit-banged I2C master. The DS3231 (fixed address 0x68) collides with
// the MPU6050 on the hardware I2C bus, and the ESP32-C3 has only one hardware
// I2C controller — so the RTC gets its own software bus on two spare GPIOs.
// ~100 kHz, no clock-stretching (the DS3231 doesn't stretch). Open-drain pins
// with pull-ups (the DS3231 breakout also has pull-ups).
namespace motonav::rtc {

class SwI2c {
public:
    void begin(int sda_gpio, int scl_gpio);
    bool probe(uint8_t addr);
    bool writeReg(uint8_t addr, uint8_t reg, const uint8_t* data, int len);
    bool readReg(uint8_t addr, uint8_t reg, uint8_t* data, int len);

private:
    int sda_ = -1, scl_ = -1;
    void sda(int level);
    void scl(int level);
    int  readSda();
    void half();
    void start();
    void stop();
    bool writeByte(uint8_t b);   // returns true if ACKed
    uint8_t readByte(bool ack);
};

}  // namespace motonav::rtc
