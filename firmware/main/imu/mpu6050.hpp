#pragma once
#include <cstddef>
#include <cstdint>
#include "driver/i2c_master.h"
#include "esp_err.h"

namespace motonav::imu {

struct ImuSample {
    float ax = 0, ay = 0, az = 0;  // acceleration, g
    float gx = 0, gy = 0, gz = 0;  // angular rate, deg/s (bias-corrected once calibrated)
    float temp_c = 0;              // die temperature, °C
    float pitch_deg = 0;           // nose up/down, relative to the calibrated rest
    float roll_deg = 0;            // lean left/right, relative to the calibrated rest
};

// MPU6050/MPU6500 accelerometer + gyroscope over the ESP-IDF I2C master bus.
// begin() also enables the chip's I2C bypass, which exposes whatever sits on its
// auxiliary bus (on a GY-87: the HMC5883L compass and BMP180 barometer) to the
// host on the main I2C bus.
class Mpu6050 {
public:
    esp_err_t begin(i2c_master_bus_handle_t bus, uint8_t addr = 0x68);

    // Sample the IMU at rest to learn the gyro zero-rate bias and the full
    // mounting orientation. Instead of a small pitch/roll offset (which assumes a
    // roughly-flat mount), it captures the gravity direction in the body frame —
    // so the unit can be mounted at ANY angle, on its side, even upside down, and
    // read() still returns lean/pitch in the bike frame. Keep the unit STILL in
    // the mounted pose while this runs (~1 s); "forward" is then chosen with
    // setMountRotation (a 90° pick about the captured up-axis).
    esp_err_t calibrate(int samples = 200);
    bool calibrated() const { return calibrated_; }

    // Persist/restore the learned calibration so it survives reboots — we
    // calibrate manually (on install), not automatically at every boot. The
    // orientation is stored as the body-frame gravity ("up") vector, which
    // captures any mounting tilt; the blob size doubles as a version tag so an
    // old (pitch/roll) calibration is ignored and the rider simply re-zeros.
    struct Calibration { float gx0, gy0, gz0, upx, upy, upz; };
    Calibration getCalibration() const {
        return {gx0_, gy0_, gz0_, up_[0], up_[1], up_[2]};
    }
    void setCalibration(const Calibration& c) {
        gx0_ = c.gx0;
        gy0_ = c.gy0;
        gz0_ = c.gz0;
        up_[0] = c.upx;
        up_[1] = c.upy;
        up_[2] = c.upz;
        calibrated_ = true;
        recomputeFrame();
    }

    esp_err_t read(ImuSample& out);
    uint8_t whoAmI() const { return who_am_i_; }  // 0x68 MPU6050, 0x70 MPU6500

    // Forward pick about the captured up-axis: 0/1/2/3 = 0/90/180/270°. After a
    // level capture this chooses which horizontal direction is "forward" so lean
    // and pitch land on the right axes for the physical mount.
    void setMountRotation(uint8_t r) {
        mount_rot_ = r & 3;
        recomputeFrame();
    }
    uint8_t mountRotation() const { return mount_rot_; }

private:
    esp_err_t writeReg(uint8_t reg, uint8_t val);
    esp_err_t readRegs(uint8_t reg, uint8_t* buf, size_t len);

    // Rebuild the cached body→bike axes (rx_=forward, ry_=left, rz_=up) from the
    // captured up-vector and the forward pick. Called whenever either changes.
    void recomputeFrame();

    i2c_master_dev_handle_t dev_ = nullptr;
    uint8_t who_am_i_  = 0;
    float   accel_scale_ = 0.0f;  // g per LSB
    float   gyro_scale_  = 0.0f;  // dps per LSB

    // Calibration state (set by calibrate()).
    float gx0_ = 0, gy0_ = 0, gz0_ = 0;  // gyro bias, dps
    float up_[3] = {0, 0, 1};            // gravity ("up") direction in body frame
    bool  calibrated_ = false;
    uint8_t mount_rot_ = 0;              // forward pick: 0/1/2/3 = 0/90/180/270°

    // Cached bike-frame axes expressed in the body frame (unit vectors), derived
    // from up_ + mount_rot_. read() projects accel/gyro onto these to get lean/
    // pitch for any mounting orientation. Default = identity (flat, Z-up).
    float rx_[3] = {1, 0, 0};  // forward
    float ry_[3] = {0, 1, 0};  // left
    float rz_[3] = {0, 0, 1};  // up

    // Complementary-filter state: fuse gyro (fast, drifts) with accel (stable, but
    // corrupted by linear acceleration) so braking/bumps don't fake pitch/lean.
    float fused_roll_ = 0, fused_pitch_ = 0;
    int64_t last_us_ = 0;
    bool fused_init_ = false;

    // Zero-rate-update (ZUPT) state: consecutive gravity-only samples. When the
    // sensor sits still we re-learn the gyro bias in the background so a one-time
    // mount zero keeps holding as the MPU6050's bias drifts with temperature —
    // the rider never has to re-zero.
    int rest_count_ = 0;
};

}  // namespace motonav::imu
