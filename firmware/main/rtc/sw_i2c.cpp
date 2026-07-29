#include "sw_i2c.hpp"

#include "driver/gpio.h"
#include "esp_rom_sys.h"

namespace motonav::rtc {

namespace {
constexpr int kHalfUs = 5;  // ~100 kHz
}

void SwI2c::begin(int sda_gpio, int scl_gpio) {
    sda_ = sda_gpio;
    scl_ = scl_gpio;
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << sda_) | (1ULL << scl_);
    cfg.mode = GPIO_MODE_INPUT_OUTPUT_OD;   // open-drain: level 1 = release (pulled high)
    cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&cfg);
    gpio_set_level(static_cast<gpio_num_t>(sda_), 1);
    gpio_set_level(static_cast<gpio_num_t>(scl_), 1);
}

void SwI2c::sda(int level) { gpio_set_level(static_cast<gpio_num_t>(sda_), level); }
void SwI2c::scl(int level) { gpio_set_level(static_cast<gpio_num_t>(scl_), level); }
int  SwI2c::readSda() { return gpio_get_level(static_cast<gpio_num_t>(sda_)); }
void SwI2c::half() { esp_rom_delay_us(kHalfUs); }

void SwI2c::start() {
    sda(1); scl(1); half();
    sda(0); half();
    scl(0); half();
}

void SwI2c::stop() {
    sda(0); half();
    scl(1); half();
    sda(1); half();
}

bool SwI2c::writeByte(uint8_t b) {
    for (int i = 0; i < 8; ++i) {
        sda((b & 0x80) ? 1 : 0);
        b <<= 1;
        half(); scl(1); half(); scl(0);
    }
    sda(1);                       // release for ACK
    half(); scl(1); half();
    const bool ack = (readSda() == 0);
    scl(0);
    return ack;
}

uint8_t SwI2c::readByte(bool ack) {
    uint8_t v = 0;
    sda(1);                       // release so the slave drives it
    for (int i = 0; i < 8; ++i) {
        half(); scl(1); half();
        v = static_cast<uint8_t>((v << 1) | (readSda() & 1));
        scl(0);
    }
    sda(ack ? 0 : 1);             // ACK (low) to continue, NACK (high) to end
    half(); scl(1); half(); scl(0);
    sda(1);
    return v;
}

bool SwI2c::probe(uint8_t addr) {
    start();
    const bool ack = writeByte(static_cast<uint8_t>(addr << 1));
    stop();
    return ack;
}

bool SwI2c::writeReg(uint8_t addr, uint8_t reg, const uint8_t* data, int len) {
    start();
    bool ok = writeByte(static_cast<uint8_t>(addr << 1));   // write
    ok = ok && writeByte(reg);
    for (int i = 0; ok && i < len; ++i) ok = writeByte(data[i]);
    stop();
    return ok;
}

bool SwI2c::readReg(uint8_t addr, uint8_t reg, uint8_t* data, int len) {
    start();
    bool ok = writeByte(static_cast<uint8_t>(addr << 1));   // write reg pointer
    ok = ok && writeByte(reg);
    if (!ok) { stop(); return false; }
    start();                                                // repeated start
    ok = writeByte(static_cast<uint8_t>((addr << 1) | 1));  // read
    if (!ok) { stop(); return false; }
    for (int i = 0; i < len; ++i) data[i] = readByte(i < len - 1);
    stop();
    return true;
}

}  // namespace motonav::rtc
