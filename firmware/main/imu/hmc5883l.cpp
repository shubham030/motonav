#include "hmc5883l.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cmath>

namespace motonav::imu {

namespace {
constexpr uint8_t REG_CONFIG_A = 0x00;
constexpr uint8_t REG_CONFIG_B = 0x01;
constexpr uint8_t REG_MODE     = 0x02;
constexpr uint8_t REG_DATA     = 0x03;  // X MSB; order on the wire is X, Z, Y
constexpr uint8_t REG_ID_A     = 0x0A;  // reads 'H','4','3' on a genuine HMC5883L
constexpr TickType_t kTimeout  = pdMS_TO_TICKS(1000);
constexpr float kPi = 3.14159265f;

int16_t be16(uint8_t hi, uint8_t lo) {
    return static_cast<int16_t>(static_cast<uint16_t>(hi) << 8 | lo);
}
}  // namespace

esp_err_t Hmc5883l::begin(i2c_master_bus_handle_t bus, uint8_t addr) {
    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address  = addr;
    cfg.scl_speed_hz    = 400000;
    if (i2c_master_bus_add_device(bus, &cfg, &dev_) != ESP_OK) return ESP_FAIL;

    uint8_t reg = REG_ID_A;
    if (i2c_master_transmit_receive(dev_, &reg, 1, id_, 3, kTimeout) != ESP_OK) return ESP_FAIL;
    present_ = (id_[0] == 'H' && id_[1] == '4' && id_[2] == '3');

    auto w = [&](uint8_t r, uint8_t v) {
        uint8_t b[2] = {r, v};
        return i2c_master_transmit(dev_, b, sizeof(b), kTimeout);
    };
    w(REG_CONFIG_A, 0x70);  // 8 samples averaged, 15 Hz output, normal measurement
    w(REG_CONFIG_B, 0x20);  // gain ±1.3 Gauss (1090 LSB/Gauss)
    w(REG_MODE, 0x00);      // continuous-measurement mode
    vTaskDelay(pdMS_TO_TICKS(10));
    return ESP_OK;
}

bool Hmc5883l::read(MagSample& out) {
    uint8_t reg = REG_DATA, b[6] = {};
    if (i2c_master_transmit_receive(dev_, &reg, 1, b, sizeof(b), kTimeout) != ESP_OK) return false;

    // Data order is X, Z, Y (big-endian).
    int16_t x = be16(b[0], b[1]);
    int16_t z = be16(b[2], b[3]);
    int16_t y = be16(b[4], b[5]);
    if (x == -4096 || y == -4096 || z == -4096) return false;  // saturation flag

    out.mx = x * scale_uT_;
    out.my = y * scale_uT_;
    out.mz = z * scale_uT_;
    float h = std::atan2(static_cast<float>(y), static_cast<float>(x)) * 180.0f / kPi;
    if (h < 0.0f) h += 360.0f;
    out.heading_deg = h;
    out.valid = true;
    return true;
}

}  // namespace motonav::imu
