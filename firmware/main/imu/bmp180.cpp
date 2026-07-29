#include "bmp180.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <cmath>

namespace motonav::imu {

namespace {
constexpr uint8_t REG_ID     = 0xD0;  // chip id, expect 0x55
constexpr uint8_t REG_CTRL   = 0xF4;
constexpr uint8_t REG_RESULT = 0xF6;
constexpr uint8_t CMD_TEMP   = 0x2E;
constexpr uint8_t CMD_PRESS  = 0x34;
constexpr TickType_t kT = pdMS_TO_TICKS(1000);
}  // namespace

esp_err_t Bmp180::readU16(uint8_t reg, uint16_t& v) {
    uint8_t b[2] = {};
    esp_err_t e = i2c_master_transmit_receive(dev_, &reg, 1, b, 2, kT);
    v = static_cast<uint16_t>(b[0] << 8 | b[1]);
    return e;
}

esp_err_t Bmp180::readS16(uint8_t reg, int16_t& v) {
    uint16_t u = 0;
    esp_err_t e = readU16(reg, u);
    v = static_cast<int16_t>(u);
    return e;
}

esp_err_t Bmp180::begin(i2c_master_bus_handle_t bus, uint8_t addr) {
    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address  = addr;
    cfg.scl_speed_hz    = 400000;
    if (i2c_master_bus_add_device(bus, &cfg, &dev_) != ESP_OK) return ESP_FAIL;

    uint8_t reg = REG_ID;
    if (i2c_master_transmit_receive(dev_, &reg, 1, &chip_id_, 1, kT) != ESP_OK) return ESP_FAIL;
    present_ = (chip_id_ == 0x55);

    // Factory calibration coefficients (0xAA..0xBF).
    readS16(0xAA, ac1_); readS16(0xAC, ac2_); readS16(0xAE, ac3_);
    readU16(0xB0, ac4_); readU16(0xB2, ac5_); readU16(0xB4, ac6_);
    readS16(0xB6, b1_);  readS16(0xB8, b2_);
    readS16(0xBA, mb_);  readS16(0xBC, mc_);  readS16(0xBE, md_);
    dumpCal();
    return ESP_OK;
}

void Bmp180::dumpCal() const {
    ESP_LOGI("bmp180",
             "cal AC1=%d AC2=%d AC3=%d AC4=%u AC5=%u AC6=%u B1=%d B2=%d MB=%d MC=%d MD=%d",
             ac1_, ac2_, ac3_, ac4_, ac5_, ac6_, b1_, b2_, mb_, mc_, md_);
}

bool Bmp180::readRaw(uint8_t cmd, int wait_ms, uint8_t nbytes, int32_t& raw) {
    uint8_t ctrl[2] = {REG_CTRL, cmd};
    if (i2c_master_transmit(dev_, ctrl, sizeof(ctrl), kT) != ESP_OK) return false;
    // FREERTOS_HZ=100 → 1 tick = 10 ms, so pdMS_TO_TICKS(5..8) rounds to 0 and
    // the old vTaskDelay never waited — the read then returned the previous
    // (temperature) conversion still latched in the result register, so UP==UT
    // and pressure was garbage. Guarantee at least ~10 ms so the ADC conversion
    // (≤4.5 ms at oss=0) actually completes before we read it.
    TickType_t ticks = pdMS_TO_TICKS(wait_ms);
    if (ticks < 2) ticks = 2;
    vTaskDelay(ticks);
    uint8_t reg = REG_RESULT, b[3] = {};
    if (i2c_master_transmit_receive(dev_, &reg, 1, b, nbytes, kT) != ESP_OK) return false;
    if (nbytes == 2) raw = (b[0] << 8) | b[1];
    else             raw = ((b[0] << 16) | (b[1] << 8) | b[2]) >> (8 - oss_);
    return true;
}

bool Bmp180::read(BaroSample& out) {
    if (dev_ == nullptr) return false;

    int32_t UT = 0, UP = 0;
    if (!readRaw(CMD_TEMP, 5, 2, UT)) return false;
    if (!readRaw(CMD_PRESS | (oss_ << 6), 8, 3, UP)) return false;

    // Temperature (datasheet fixed-point).
    int32_t X1 = ((UT - static_cast<int32_t>(ac6_)) * static_cast<int32_t>(ac5_)) >> 15;
    int32_t X2 = (static_cast<int32_t>(mc_) << 11) / (X1 + static_cast<int32_t>(md_));
    int32_t B5 = X1 + X2;
    out.temp_c = ((B5 + 8) >> 4) / 10.0f;

    // Pressure.
    int32_t B6 = B5 - 4000;
    X1 = (static_cast<int32_t>(b2_) * ((B6 * B6) >> 12)) >> 11;
    X2 = (static_cast<int32_t>(ac2_) * B6) >> 11;
    int32_t X3 = X1 + X2;
    int32_t B3 = (((static_cast<int32_t>(ac1_) * 4 + X3) << oss_) + 2) >> 2;
    X1 = (static_cast<int32_t>(ac3_) * B6) >> 13;
    X2 = (static_cast<int32_t>(b1_) * ((B6 * B6) >> 12)) >> 16;
    X3 = ((X1 + X2) + 2) >> 2;
    uint32_t B4 = (static_cast<uint32_t>(ac4_) * static_cast<uint32_t>(X3 + 32768)) >> 15;
    uint32_t B7 = (static_cast<uint32_t>(UP) - B3) * static_cast<uint32_t>(50000 >> oss_);
    int32_t p = (B7 < 0x80000000UL) ? static_cast<int32_t>((B7 * 2) / B4)
                                    : static_cast<int32_t>((B7 / B4) * 2);
    X1 = (p >> 8) * (p >> 8);
    X1 = (X1 * 3038) >> 16;
    X2 = (-7357 * p) >> 16;
    p = p + ((X1 + X2 + 3791) >> 4);

    out.pressure_pa = static_cast<float>(p);
    out.altitude_m  = 44330.0f * (1.0f - powf(p / sea_level_pa_, 1.0f / 5.255f));
    out.valid = true;
    return true;
}

}  // namespace motonav::imu
