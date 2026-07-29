#pragma once
#include <cmath>
#include <cstdint>
#include "driver/i2c_master.h"
#include "esp_err.h"

namespace motonav::imu {

struct BaroSample {
    float temp_c      = 0;
    float pressure_pa = 0;
    float altitude_m  = 0;   // derived from pressure vs sea level (101325 Pa)
    bool  valid       = false;
};

// BMP180 barometer + temperature. On the GY-87 it sits at 0x77 on the MPU6050's
// aux bus, reachable once the MPU bypass is enabled. Uses the datasheet's fixed-
// point compensation from the 11 factory calibration coefficients.
class Bmp180 {
public:
    esp_err_t begin(i2c_master_bus_handle_t bus, uint8_t addr = 0x77);
    bool read(BaroSample& out);
    bool present() const { return present_; }      // chip id == 0x55
    uint8_t chipId() const { return chip_id_; }
    void dumpCal() const;                           // log factory coefficients

    // Sea-level pressure reference (QNH) used to turn station pressure into
    // altitude. Defaults to the standard atmosphere; calibrate it to make the
    // absolute altitude true (barometric altitude is otherwise weather-offset).
    void  setSeaLevelPa(float p) { if (p > 0.0f) sea_level_pa_ = p; }
    float seaLevelPa() const { return sea_level_pa_; }

    // Back-solve the sea-level pressure so the given station pressure reads as
    // `known_alt_m` — the QNH calibration: the caller passes the current
    // pressure + the rider's true elevation.
    static float seaLevelFor(float station_pa, float known_alt_m) {
        return station_pa / powf(1.0f - known_alt_m / 44330.0f, 5.255f);
    }

private:
    esp_err_t readU16(uint8_t reg, uint16_t& v);
    esp_err_t readS16(uint8_t reg, int16_t& v);
    bool      readRaw(uint8_t cmd, int wait_ms, uint8_t nbytes, int32_t& raw);

    i2c_master_dev_handle_t dev_ = nullptr;
    bool    present_ = false;
    uint8_t chip_id_ = 0;
    int     oss_     = 0;  // oversampling (0..3); 1 = standard
    float   sea_level_pa_ = 101325.0f;  // QNH reference; standard atmosphere

    int16_t  ac1_ = 0, ac2_ = 0, ac3_ = 0, b1_ = 0, b2_ = 0, mb_ = 0, mc_ = 0, md_ = 0;
    uint16_t ac4_ = 0, ac5_ = 0, ac6_ = 0;
};

}  // namespace motonav::imu
