// MotoNav tracker — ESP32-C3 (XIAO).
//
// IMU (lean/pitch, autocalibrated) + GPS (position/speed/heading) + baro
// (altitude) → BLE telemetry the phone records, plus an offline CSV ride log on
// the SD card. No display. Mounts on the chassis (under the seat) where the IMU
// rides firm.
//
// Device name, BLE UUIDs, NVS namespace and firmware version all come from
// config.h — change them there, not here.

#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"

#include "board_pins.h"
#include "config.h"
#include "imu/mpu6050.hpp"
#include "imu/bmp180.hpp"
#include "imu/hmc5883l.hpp"
#include "gps/nmea_gps.hpp"
#include "ble_telemetry.hpp"
#include "sdlog.hpp"
#include "rtc/sw_i2c.hpp"
#include "rtc/ds3231.hpp"
#include "rtc/time_bcd.hpp"
#include "nvs.h"
#include "esp_ota_ops.h"
#include "esp_timer.h"

#include <ctime>
#include <sys/time.h>

namespace {
constexpr char TAG[] = "motonav";

// Identity + version live in config.h (the one place to re-badge the firmware).
constexpr const char* kFwVersion = motonav::config::kFwVersion;  // bump to verify an OTA took
constexpr uint8_t kFwCode = motonav::config::kFwCode;  // minor version (v0.<code>), in telemetry
constexpr const char* kNvsNs = motonav::config::kNvsNamespace;  // NVS namespace for all state

// Telemetry packet (little-endian, 50 bytes — fits one 247-MTU notification):
//   i32 lat_e7, i32 lon_e7, i16 speed_x10 (km/h), i16 heading_deg,
//   i16 lean_x10 (deg), i16 pitch_x10 (deg), i16 alt_m,
//   u8 fix_sats (bit0 = fix, >>1 = sat count), u8 fw_code,
//   raw IMU (accel/gyro/temp/mag), u8 sd_state, u32 sd_bytes,
//   u32 rtc_epoch (DS3231 wall-clock, Unix seconds), u8 mount_rot (0..3),
//   i32 pressure_pa (BMP180 barometric pressure). alt_m now carries barometric
//   altitude. The app decodes each trailing block by length, so shorter frames
//   from older fw still parse.
struct __attribute__((packed)) Telemetry {
    int32_t lat_e7;
    int32_t lon_e7;
    int16_t speed_x10;
    int16_t heading;
    int16_t lean_x10;
    int16_t pitch_x10;
    int16_t alt_m;
    uint8_t fix_sats;
    uint8_t fw_code;  // firmware minor version (v0.<code>), so the app shows it
    // Raw channels (for building on top + debugging):
    int16_t ax_mg, ay_mg, az_mg;  // accel, milli-g
    int16_t gx, gy, gz;           // gyro, deg/s
    int16_t temp_x10;             // °C * 10
    int16_t mag_hdg;              // compass heading, deg
    uint8_t sd_state;             // 0=fail, 1=mounted, 2=mounted+write-verified
    uint32_t sd_bytes;            // bytes logged to the current ride file
    uint32_t rtc_epoch;           // DS3231 wall-clock, Unix epoch (s); 0 = unset
    uint8_t mount_rot;            // active mount rotation 0/1/2/3 = 0/90/180/270°
    int32_t pressure_pa;          // BMP180 barometric pressure, Pa; 0 = no baro
};
static_assert(sizeof(Telemetry) == 50, "telemetry must be 50 bytes");

void i2c_scan(i2c_master_bus_handle_t bus) {
    ESP_LOGI(TAG, "I2C scan (SDA=D4/GPIO%d  SCL=D5/GPIO%d):", motonav::board::kI2cSda,
             motonav::board::kI2cScl);
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; ++addr) {
        if (i2c_master_probe(bus, addr, 50) == ESP_OK) {
            const char* note = "";
            if (addr == 0x68 || addr == 0x69) note = " <- MPU6050 (GY-87)";
            else if (addr == 0x1E) note = " <- HMC5883L";
            else if (addr == 0x77) note = " <- BMP180";
            ESP_LOGI(TAG, "  found 0x%02X%s", addr, note);
            ++found;
        }
    }
    if (found == 0)
        ESP_LOGW(TAG, "  NOTHING on the bus -> check SDA/SCL (D4/D5), VCC(3V3), GND");
}

// Mount rotation persists in NVS so it survives power-cycles (calibration does
// not — that's re-done fresh at every boot, which is what we want).
uint8_t load_mount_rot() {
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "mount_rot", &v);
        nvs_close(h);
    }
    return v & 3;
}

void save_mount_rot(uint8_t v) {
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "mount_rot", v & 3);
        nvs_commit(h);
        nvs_close(h);
    }
}

// QNH (barometer sea-level reference, Pa) persists so calibrated altitude
// survives reboots. Stored as a u32 of pascals; 0 = unset (use standard).
uint32_t load_qnh() {
    nvs_handle_t h;
    uint32_t v = 0;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u32(h, "qnh_pa", &v);
        nvs_close(h);
    }
    return v;
}

void save_qnh(float pa) {
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u32(h, "qnh_pa", static_cast<uint32_t>(pa));
        nvs_commit(h);
        nvs_close(h);
    }
}

bool load_cal(motonav::imu::Mpu6050::Calibration& c) {
    nvs_handle_t h;
    bool ok = false;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) == ESP_OK) {
        size_t sz = sizeof(c);
        ok = (nvs_get_blob(h, "cal", &c, &sz) == ESP_OK && sz == sizeof(c));
        nvs_close(h);
    }
    return ok;
}

void save_cal(const motonav::imu::Mpu6050::Calibration& c) {
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "cal", &c, sizeof(c));
        nvs_commit(h);
        nvs_close(h);
    }
}

// Monotonic ride counter (NVS) — names each ride file (no RTC on the C3).
uint32_t next_ride_id() {
    nvs_handle_t h;
    uint32_t v = 0;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) == ESP_OK) {
        nvs_get_u32(h, "ridecnt", &v);
        ++v;
        nvs_set_u32(h, "ridecnt", v);
        nvs_commit(h);
        nvs_close(h);
    }
    return v;
}
}  // namespace

extern "C" void app_main(void) {
    using namespace motonav;
    const esp_partition_t* running = esp_ota_get_running_partition();
    ESP_LOGI(TAG, "MotoNav tracker (C3) fw v%s — bring-up (running '%s')", kFwVersion,
             running ? running->label : "?");

    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = static_cast<i2c_port_num_t>(board::kI2cPort);
    bus_cfg.sda_io_num = static_cast<gpio_num_t>(board::kI2cSda);
    bus_cfg.scl_io_num = static_cast<gpio_num_t>(board::kI2cScl);
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = true;
    i2c_master_bus_handle_t bus = nullptr;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed");
    }
    i2c_scan(bus);

    static imu::Mpu6050 mpu;
    const bool imu_ok = mpu.begin(bus, board::kImuAddr) == ESP_OK;
    ESP_LOGI(TAG, "MPU6050: %s (WHO_AM_I=0x%02X)", imu_ok ? "ok" : "FAIL", mpu.whoAmI());

    static imu::Bmp180 baro;
    const bool baro_ok = baro.begin(bus) == ESP_OK;
    ESP_LOGI(TAG, "BMP180: %s", baro_ok ? "ok" : "FAIL");

    static imu::Hmc5883l compass;
    const bool mag_ok = compass.begin(bus) == ESP_OK;
    ESP_LOGI(TAG, "HMC5883L: %s", mag_ok ? "ok" : "FAIL");

    static gps::NmeaGps gps;
    const bool gps_ok =
        gps.begin(board::kGpsUart, board::kGpsRxGpio, board::kGpsTxGpio) == ESP_OK;
    ESP_LOGI(TAG, "GPS on GPIO%d: %s", board::kGpsRxGpio, gps_ok ? "ok" : "FAIL");

    ble::start();
    ESP_LOGI(TAG, "BLE advertising as '%s'", config::kDeviceName);

    // NVS is initialised by ble::start() above, so all persisted state is
    // restored here (loading before that silently no-ops on an uninitialised NVS).
    if (baro_ok) {
        if (const uint32_t qnh = load_qnh(); qnh > 0) {  // restore calibrated QNH
            baro.setSeaLevelPa(static_cast<float>(qnh));
            ESP_LOGI(TAG, "QNH restored: sea-level %lu Pa",
                     static_cast<unsigned long>(qnh));
        }
    }

    // Manual calibration only — load the saved calibration; do NOT auto-recalibrate
    // at boot (the rider triggers Recalibrate once when the sensor is installed).
    if (imu_ok) {
        const uint8_t rot = load_mount_rot();
        mpu.setMountRotation(rot);
        imu::Mpu6050::Calibration cal{};
        if (load_cal(cal)) {
            mpu.setCalibration(cal);
            ESP_LOGI(TAG, "loaded saved calibration (mount rot %d)", rot);
        } else {
            ESP_LOGW(TAG, "NOT calibrated — tap Recalibrate after mounting (rot %d)", rot);
        }
    }

    // Real-time clock (DS3231 on its own software I2C bus, D1/D2). Gives every
    // SD log a real wall-clock even before a GPS fix. If backup power was lost
    // (OSF flag), the held time is meaningless — seed it from the build time so
    // logs are at least dated, then the exact UTC comes from the phone
    // (BLE cmd 0x03) or GPS later.
    static rtc::SwI2c rtc_bus;
    rtc_bus.begin(board::kRtcSda, board::kRtcScl);
    static rtc::Ds3231 rtc_clock;
    const bool rtc_ok = rtc_clock.begin(&rtc_bus);
    if (rtc_ok) {
        if (rtc_clock.lostPower()) {
            rtc_clock.setEpoch(rtc::build_epoch(__DATE__, __TIME__));
            ESP_LOGW(TAG, "RTC lost power -> seeded from build time; set exact time via phone/GPS");
        }
        int64_t ep = 0;
        if (rtc_clock.readEpoch(ep)) {
            struct timeval tv = {};
            tv.tv_sec = static_cast<time_t>(ep);
            settimeofday(&tv, nullptr);
            time_t tt = static_cast<time_t>(ep);
            struct tm ti;
            gmtime_r(&tt, &ti);
            ESP_LOGI(TAG, "RTC: %04d-%02d-%02d %02d:%02d:%02d UTC (epoch %lld)", ti.tm_year + 1900,
                     ti.tm_mon + 1, ti.tm_mday, ti.tm_hour, ti.tm_min, ti.tm_sec,
                     static_cast<long long>(ep));
        }
    } else {
        ESP_LOGW(TAG, "DS3231 not found on SW-I2C (D1/D2) — check wiring; epoch_ms will be ~0");
    }

    // SD card — log rides offline (no phone needed).
    const bool sd_ok = sd::begin();
    if (sd_ok) {
        sd::dumpRides();  // list existing files + print the newest (so we can read past rides)
        sd::startRide(next_ride_id());
    }

    for (;;) {
        // Phone control commands (recalibrate / set mount rotation). Both persist
        // the new calibration to NVS so it survives reboots.
        if (imu_ok && ble::takeRecalibrate()) {
            ESP_LOGI(TAG, "recalibrating IMU (BLE request) — keep still");
            mpu.calibrate(200);
            save_cal(mpu.getCalibration());
        }
        // Phone sets the wall-clock (BLE cmd 0x03) — no GPS needed.
        const int64_t new_epoch = ble::takeSetTime();
        if (rtc_ok && new_epoch > 0) {
            rtc_clock.setEpoch(new_epoch);
            struct timeval tv = {};
            tv.tv_sec = static_cast<time_t>(new_epoch);
            settimeofday(&tv, nullptr);
            ESP_LOGI(TAG, "RTC set from phone: epoch %lld", static_cast<long long>(new_epoch));
        }

        const int rot = ble::takeMountRotation();
        if (imu_ok && rot >= 0) {
            mpu.setMountRotation(static_cast<uint8_t>(rot));
            save_mount_rot(static_cast<uint8_t>(rot));
            ESP_LOGI(TAG, "mount rotation -> %d (saved), recalibrating", rot);
            mpu.calibrate(200);
            save_cal(mpu.getCalibration());
        }

        imu::ImuSample s{};
        imu::BaroSample bs{};
        imu::MagSample m{};
        gps::GpsData g{};
        if (imu_ok) mpu.read(s);
        if (baro_ok) baro.read(bs);
        if (mag_ok) compass.read(m);
        gps.latest(g);

        // Barometer sea-level reference (QNH) is anchored once per ride: a manual
        // set wins; otherwise the first steady GPS fix auto-calibrates it. After
        // that the reference stays put so lean/altitude ride on smooth baro data
        // (relative climb is exact) with a true absolute anchor.
        static bool qnh_locked = false;

        // Phone QNH calibration (BLE cmd 0x04): back-solve the sea-level pressure
        // from the just-read pressure + the rider's known elevation. Persists.
        const int known_alt = ble::takeSetAltitude();
        if (baro_ok && known_alt > -100000 && bs.pressure_pa > 0.0f) {
            const float p0 =
                imu::Bmp180::seaLevelFor(bs.pressure_pa, static_cast<float>(known_alt));
            baro.setSeaLevelPa(p0);
            save_qnh(p0);
            qnh_locked = true;  // an explicit set is not overridden by GPS
            ESP_LOGI(TAG, "QNH: %d m @ %.0f Pa -> sea-level %.0f Pa", known_alt,
                     bs.pressure_pa, p0);
        }

        // Auto-QNH from GPS: GPS altitude is absolute (weather-independent), so
        // once a fix is steady, snap the reference to it — no manual step. GPS
        // altitude is noisy, so we require a contiguous run of good fixes and
        // average them before trusting it, then lock for the rest of the ride.
        static float gps_alt_ema = 0.0f;
        static int gps_good = 0;
        const bool gps_conf = g.valid && g.num_sats >= 6 && g.alt_m > -500.0f &&
                              g.alt_m < 9000.0f && bs.pressure_pa > 0.0f;
        if (baro_ok && !qnh_locked && gps_conf) {
            gps_alt_ema = (gps_good == 0) ? g.alt_m
                                          : gps_alt_ema + 0.1f * (g.alt_m - gps_alt_ema);
            if (++gps_good >= 50) {  // ~5 s of steady fixes → GPS altitude settled
                const float p0 = imu::Bmp180::seaLevelFor(bs.pressure_pa, gps_alt_ema);
                baro.setSeaLevelPa(p0);
                save_qnh(p0);
                qnh_locked = true;
                ESP_LOGI(TAG, "auto-QNH: GPS %.0f m -> sea-level %.0f Pa", gps_alt_ema, p0);
            }
        } else if (!gps_conf) {
            gps_good = 0;  // need a contiguous good run before trusting the average
        }

        Telemetry t{};
        t.lat_e7 = static_cast<int32_t>(g.lat_deg * 1e7);
        t.lon_e7 = static_cast<int32_t>(g.lon_deg * 1e7);
        t.speed_x10 = static_cast<int16_t>(g.speed_kmh * 10.0f);
        t.heading = static_cast<int16_t>(g.course_deg);
        t.lean_x10 = static_cast<int16_t>(s.roll_deg * 10.0f);
        t.pitch_x10 = static_cast<int16_t>(s.pitch_deg * 10.0f);
        // Barometric altitude (relative elevation is reliable; absolute drifts
        // with weather without a sea-level reference — the app labels it as baro).
        t.alt_m = baro_ok ? static_cast<int16_t>(bs.altitude_m) : 0;
        t.fix_sats = static_cast<uint8_t>((g.num_sats << 1) | (g.valid ? 1 : 0));
        t.fw_code = kFwCode;
        t.ax_mg = static_cast<int16_t>(s.ax * 1000.0f);
        t.ay_mg = static_cast<int16_t>(s.ay * 1000.0f);
        t.az_mg = static_cast<int16_t>(s.az * 1000.0f);
        t.gx = static_cast<int16_t>(s.gx);
        t.gy = static_cast<int16_t>(s.gy);
        t.gz = static_cast<int16_t>(s.gz);
        t.temp_x10 = static_cast<int16_t>(bs.temp_c * 10.0f);
        t.mag_hdg = static_cast<int16_t>(m.heading_deg);
        t.sd_state = sd_ok ? (sd::writeOk() ? 2 : 1) : 0;
        t.sd_bytes = sd::bytesWritten();
        t.mount_rot = mpu.mountRotation();
        t.pressure_pa = baro_ok ? static_cast<int32_t>(bs.pressure_pa) : 0;

        struct timeval now = {};
        gettimeofday(&now, nullptr);  // real wall-clock (from the RTC via settimeofday)
        t.rtc_epoch = static_cast<uint32_t>(now.tv_sec);

        ble::notify(reinterpret_cast<const uint8_t*>(&t), sizeof(t));

        static int vc = 0;
        if (++vc % 50 == 1)  // ~every 5s — version + SD status always trackable
            ESP_LOGI(TAG, "== fw v%s, '%s', SD %s (%lluMB) ==", kFwVersion,
                     running ? running->label : "?", sd_ok ? "ok" : "FAIL", sd::sizeMB());

        // OTA rollback: after ~10 s running healthy, confirm this image so the
        // bootloader keeps it. Had we crashed before here (like the v0.7 boot loop),
        // the bootloader would auto-revert to the previous good image instead.
        static int valid_cnt = 0;
        if (valid_cnt >= 0 && ++valid_cnt == 100) {
            valid_cnt = -1;
            ESP_LOGI(TAG, "OTA image marked valid: %s",
                     esp_err_to_name(esp_ota_mark_app_valid_cancel_rollback()));
        }

        if (sd_ok) {  // offline ride log to the SD card
            const int64_t epoch_ms =
                static_cast<int64_t>(now.tv_sec) * 1000 + now.tv_usec / 1000;
            char csv[320];
            std::snprintf(csv, sizeof(csv),
                          "%lld,%.6f,%.6f,%.1f,%.0f,%.1f,%.1f,%d,%d,"
                          "%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.0f,%lld,"
                          "%.1f,%.1f,%.0f\n",
                          esp_timer_get_time() / 1000, g.lat_deg, g.lon_deg, g.speed_kmh,
                          g.course_deg, s.roll_deg, s.pitch_deg, g.num_sats, g.valid ? 1 : 0,
                          s.ax, s.ay, s.az, s.gx, s.gy, s.gz, bs.temp_c, m.heading_deg,
                          static_cast<long long>(epoch_ms),
                          g.alt_m, bs.altitude_m, bs.pressure_pa);
            sd::logLine(csv);
            static int sf = 0;
            if (++sf % 50 == 0) sd::flush();  // ~every 5s
        }

        ESP_LOGI(TAG,
                 "lean%+.0f pitch%+.0f | GPS %dbd rx%u sent%u %s sats%d %.5f,%.5f %.0fkm/h | sub%d",
                 s.roll_deg, s.pitch_deg, g.baud, static_cast<unsigned>(g.rx_bytes),
                 static_cast<unsigned>(g.sentences), g.valid ? "FIX" : "---", g.num_sats,
                 g.lat_deg, g.lon_deg, g.speed_kmh, ble::isSubscribed());

        vTaskDelay(pdMS_TO_TICKS(100));  // ~10 Hz
    }
}
