#include "mpu6050.hpp"

#include <cmath>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace motonav::imu {

namespace {
constexpr float kRad2Deg = 57.2957795f;
constexpr uint8_t  REG_WHO_AM_I     = 0x75;
constexpr uint8_t  REG_PWR_MGMT_1   = 0x6B;
constexpr uint8_t  REG_PWR_MGMT_2   = 0x6C;
constexpr uint8_t  REG_CONFIG       = 0x1A;  // DLPF
constexpr uint8_t  REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t  REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t  REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t  REG_INT_PIN_CFG  = 0x37;
constexpr uint8_t  REG_USER_CTRL    = 0x6A;
constexpr uint32_t kI2cSpeedHz      = 400000;
constexpr TickType_t kTimeout       = pdMS_TO_TICKS(1000);

int16_t be16(uint8_t hi, uint8_t lo) {
    return static_cast<int16_t>(static_cast<uint16_t>(hi) << 8 | lo);
}
}  // namespace

esp_err_t Mpu6050::writeReg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(dev_, buf, sizeof(buf), kTimeout);
}

esp_err_t Mpu6050::readRegs(uint8_t reg, uint8_t* buf, size_t len) {
    return i2c_master_transmit_receive(dev_, &reg, 1, buf, len, kTimeout);
}

esp_err_t Mpu6050::begin(i2c_master_bus_handle_t bus, uint8_t addr) {
    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address  = addr;
    cfg.scl_speed_hz    = kI2cSpeedHz;
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &dev_);
    if (err != ESP_OK) return err;

    writeReg(REG_PWR_MGMT_1, 0x80);          // device reset
    vTaskDelay(pdMS_TO_TICKS(100));
    err = readRegs(REG_WHO_AM_I, &who_am_i_, 1);
    if (err != ESP_OK) return err;

    writeReg(REG_PWR_MGMT_1, 0x01);          // wake, auto-select PLL clock
    vTaskDelay(pdMS_TO_TICKS(10));
    writeReg(REG_PWR_MGMT_2, 0x00);          // all axes enabled

    // Digital low-pass ~21 Hz (DLPF_CFG=4): filters engine/road vibration in
    // hardware before we sample. Lean/pitch dynamics are <5 Hz, so this keeps the
    // signal while killing the single-cylinder buzz. Lower the value for sharper
    // response, raise it (toward 6 = ~5 Hz) for more smoothing.
    writeReg(REG_CONFIG, 0x04);

    writeReg(REG_GYRO_CONFIG, 0x18);         // gyro ±2000 dps
    gyro_scale_ = 2000.0f / 32768.0f;
    writeReg(REG_ACCEL_CONFIG, 0x10);        // accel ±8 g
    accel_scale_ = 8.0f / 32768.0f;

    // Enable I2C bypass so aux-bus devices (GY-87 compass + barometer) are
    // reachable on the main bus.
    writeReg(REG_USER_CTRL, 0x00);           // disable internal I2C master
    writeReg(REG_INT_PIN_CFG, 0x02);         // BYPASS_EN
    vTaskDelay(pdMS_TO_TICKS(10));
    return ESP_OK;
}

esp_err_t Mpu6050::read(ImuSample& out) {
    // ACCEL_XOUT_H .. GYRO_ZOUT_L: accel(6) temp(2) gyro(6), big-endian.
    uint8_t b[14] = {};
    esp_err_t err = readRegs(REG_ACCEL_XOUT_H, b, sizeof(b));
    if (err != ESP_OK) return err;

    out.ax = be16(b[0], b[1]) * accel_scale_;
    out.ay = be16(b[2], b[3]) * accel_scale_;
    out.az = be16(b[4], b[5]) * accel_scale_;
    out.temp_c = be16(b[6], b[7]) / 340.0f + 36.53f;  // MPU6050 datasheet formula
    out.gx = be16(b[8], b[9]) * gyro_scale_;
    out.gy = be16(b[10], b[11]) * gyro_scale_;
    out.gz = be16(b[12], b[13]) * gyro_scale_;

    // Gyro bias (body frame — the raw channels stay in body coordinates for
    // streaming/debug; orientation is applied to the derived lean/pitch below).
    if (calibrated_) {
        out.gx -= gx0_;
        out.gy -= gy0_;
        out.gz -= gz0_;
    }

    // |accel| is rotation-invariant, so compute it in the body frame — a
    // maneuvering bike leaves 1 g regardless of how the unit is mounted.
    const float amag = sqrtf(out.ax * out.ax + out.ay * out.ay + out.az * out.az);
    const bool gravity_only = fabsf(amag - 1.0f) < 0.06f;

    // Zero-rate update (ZUPT): once the accel has read pure gravity for ~1.5 s,
    // the sensor is genuinely at rest (a maneuvering bike shows centripetal /
    // linear accel, so |accel| leaves 1 g). At rest the true turn rate is 0, so
    // any bias-corrected gyro reading is live bias error — bleed it into the
    // stored bias so it tracks temperature drift. Detection is accel-anchored,
    // not gyro-magnitude-gated, so even a large stale bias still gets corrected
    // (no deadlock). This is what makes the one-time mount zero keep holding.
    if (gravity_only) {
        if (rest_count_ < 1000) ++rest_count_;
    } else {
        rest_count_ = 0;
    }
    const bool at_rest = calibrated_ && rest_count_ >= 15;
    if (at_rest) {
        constexpr float kBiasTrack = 0.02f;  // ~5 s to absorb a bias shift
        gx0_ += kBiasTrack * out.gx;
        gy0_ += kBiasTrack * out.gy;
        gz0_ += kBiasTrack * out.gz;
        out.gx -= kBiasTrack * out.gx;  // benefit this sample too
        out.gy -= kBiasTrack * out.gy;
        out.gz -= kBiasTrack * out.gz;
    }

    // Project body-frame accel/gyro onto the calibrated bike axes (forward/left/
    // up). rx_/ry_/rz_ come from the captured gravity vector + forward pick, so
    // this yields lean/pitch in the bike frame for ANY mounting orientation —
    // flat, tilted, on its side, upside down. (Default axes = identity = flat.)
    const float axb = rx_[0] * out.ax + rx_[1] * out.ay + rx_[2] * out.az;
    const float ayb = ry_[0] * out.ax + ry_[1] * out.ay + ry_[2] * out.az;
    const float azb = rz_[0] * out.ax + rz_[1] * out.ay + rz_[2] * out.az;
    const float gxb = rx_[0] * out.gx + rx_[1] * out.gy + rx_[2] * out.gz;  // roll rate
    const float gyb = ry_[0] * out.gx + ry_[1] * out.gy + ry_[2] * out.gz;  // pitch rate

    const float roll_accel = atan2f(ayb, azb) * kRad2Deg;
    const float pitch_accel = atan2f(-axb, sqrtf(ayb * ayb + azb * azb)) * kRad2Deg;

    // Complementary filter: integrate the gyro (roll rate = gxb, pitch rate = gyb)
    // and nudge it back toward the accel angle. When |accel| strays from 1 g
    // (braking, acceleration, bumps) the accel angle is untrustworthy, so we lean
    // fully on the gyro for that sample — that's what kills the fake pitch swings.
    const int64_t now = esp_timer_get_time();
    float dt = fused_init_ ? (now - last_us_) / 1e6f : 0.0f;
    last_us_ = now;
    if (dt < 0.0f || dt > 0.5f) dt = 0.0f;  // first sample / long gap

    if (!fused_init_) {
        fused_roll_ = roll_accel;
        fused_pitch_ = pitch_accel;
        fused_init_ = true;
    } else {
        const bool accel_ok = fabsf(amag - 1.0f) < 0.25f;  // ~static gravity only
        // Pure gyro when accel is noisy; trust the accel harder at rest so any
        // residual drift dies in ~1 s instead of lingering.
        const float a = at_rest ? 0.90f : (accel_ok ? 0.97f : 1.0f);
        fused_roll_ = a * (fused_roll_ + gxb * dt) + (1.0f - a) * roll_accel;
        fused_pitch_ = a * (fused_pitch_ + gyb * dt) + (1.0f - a) * pitch_accel;
    }

    // Safety clamp: lean/pitch past ±180° are physically meaningless — never let
    // a transient before ZUPT converges wind the display up to absurd values.
    fused_roll_ = fmaxf(-180.0f, fminf(180.0f, fused_roll_));
    fused_pitch_ = fmaxf(-180.0f, fminf(180.0f, fused_pitch_));

    out.roll_deg = fused_roll_;
    out.pitch_deg = fused_pitch_;
    return ESP_OK;
}

esp_err_t Mpu6050::calibrate(int samples) {
    if (samples < 1) samples = 1;
    calibrated_ = false;  // read() returns raw values while we average

    double sgx = 0, sgy = 0, sgz = 0, sax = 0, say = 0, saz = 0;
    int got = 0;
    for (int i = 0; i < samples; ++i) {
        ImuSample s;
        if (read(s) == ESP_OK) {
            sgx += s.gx;
            sgy += s.gy;
            sgz += s.gz;
            sax += s.ax;
            say += s.ay;
            saz += s.az;
            ++got;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (got == 0) return ESP_FAIL;

    gx0_ = static_cast<float>(sgx / got);
    gy0_ = static_cast<float>(sgy / got);
    gz0_ = static_cast<float>(sgz / got);

    // Capture the gravity direction in the body frame (normalized). At rest the
    // accelerometer reads the reaction to gravity, i.e. a vector pointing "up",
    // so this is the full mounting orientation — good for ANY angle, not just a
    // small flat tilt. recomputeFrame() turns it into the bike axes.
    const float ax = static_cast<float>(sax / got);
    const float ay = static_cast<float>(say / got);
    const float az = static_cast<float>(saz / got);
    float n = sqrtf(ax * ax + ay * ay + az * az);
    if (n < 1e-3f) n = 1.0f;
    up_[0] = ax / n;
    up_[1] = ay / n;
    up_[2] = az / n;

    calibrated_ = true;
    recomputeFrame();
    fused_init_ = false;  // re-seed the complementary filter to the new rest pose
    return ESP_OK;
}

// Build the body→bike axes from the captured up-vector and the forward pick.
// rz_ = up; rx_ = forward (an in-plane reference rotated by mount_rot·90°);
// ry_ = up × forward (left). Handles any orientation; default = flat identity.
void Mpu6050::recomputeFrame() {
    float ux = up_[0], uy = up_[1], uz = up_[2];
    float n = sqrtf(ux * ux + uy * uy + uz * uz);
    if (n < 1e-6f) {
        ux = 0; uy = 0; uz = 1; n = 1;
    }
    ux /= n; uy /= n; uz /= n;
    rz_[0] = ux; rz_[1] = uy; rz_[2] = uz;

    // In-plane forward reference: the body axis least aligned with up, projected
    // onto the plane orthogonal to up. Stable for any orientation.
    float ex = 0, ey = 0, ez = 0;
    const float axu = fabsf(ux), ayu = fabsf(uy), azu = fabsf(uz);
    if (axu <= ayu && axu <= azu) {
        ex = 1.0f;
    } else if (ayu <= azu) {
        ey = 1.0f;
    } else {
        ez = 1.0f;
    }
    const float d = ex * ux + ey * uy + ez * uz;
    float x0x = ex - d * ux, x0y = ey - d * uy, x0z = ez - d * uz;
    float xn = sqrtf(x0x * x0x + x0y * x0y + x0z * x0z);
    if (xn < 1e-6f) {
        x0x = 1; x0y = 0; x0z = 0; xn = 1;
    }
    x0x /= xn; x0y /= xn; x0z /= xn;
    // Left reference = up × X0.
    const float y0x = uy * x0z - uz * x0y;
    const float y0y = uz * x0x - ux * x0z;
    const float y0z = ux * x0y - uy * x0x;

    // Forward = X0 rotated by mount_rot·90° about up (exact quarter turns).
    float c = 1.0f, s = 0.0f;
    switch (mount_rot_ & 3) {
        case 1: c = 0.0f;  s = 1.0f;  break;   // 90°
        case 2: c = -1.0f; s = 0.0f;  break;   // 180°
        case 3: c = 0.0f;  s = -1.0f; break;   // 270°
        default: break;                        // 0°
    }
    rx_[0] = c * x0x + s * y0x;
    rx_[1] = c * x0y + s * y0y;
    rx_[2] = c * x0z + s * y0z;
    // Left = up × forward.
    ry_[0] = uy * rx_[2] - uz * rx_[1];
    ry_[1] = uz * rx_[0] - ux * rx_[2];
    ry_[2] = ux * rx_[1] - uy * rx_[0];
}

}  // namespace motonav::imu
