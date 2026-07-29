#pragma once
#include <cstdint>
#include "driver/i2c_master.h"
#include "esp_err.h"

namespace motonav::imu {

struct MagSample {
    float mx = 0, my = 0, mz = 0;   // µT
    float heading_deg = 0;          // raw atan2(y,x), 0..360 (no tilt-comp/declination)
    bool  valid = false;
};

// HMC5883L 3-axis magnetometer. On the GY-87 it sits behind the MPU6050's aux
// I2C bus at 0x1E, reachable once the MPU bypass is enabled.
class Hmc5883l {
public:
    esp_err_t begin(i2c_master_bus_handle_t bus, uint8_t addr = 0x1E);
    bool read(MagSample& out);

    bool present() const { return present_; }       // true if ID register == "H43"
    void id(uint8_t out[3]) const { out[0] = id_[0]; out[1] = id_[1]; out[2] = id_[2]; }

private:
    i2c_master_dev_handle_t dev_ = nullptr;
    bool    present_ = false;
    uint8_t id_[3]   = {0, 0, 0};
    float   scale_uT_ = 100.0f / 1090.0f;  // gain 0x20: 1090 LSB/Gauss, 1 Gauss=100 µT
};

}  // namespace motonav::imu
