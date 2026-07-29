# MotoNav — firmware

MotoNav is a small, self-contained telemetry tracker for motorbikes and bicycles, built on a Seeed
XIAO ESP32-C3. It fuses a GY-87 IMU (gyro + accelerometer, with the magnetometer and barometer on
the same board) with an NMEA GPS to produce lean angle, pitch, position, speed, heading, altitude
and barometric pressure at roughly 10 Hz. Every sample goes two places at once: out over BLE as a
50-byte notification for a phone app to record live, and down to a microSD card as a CSV row so a
ride is captured whether or not a phone is anywhere near the bike. A DS3231 real-time clock stamps
those logs with real wall-clock time even before the GPS has a fix. Firmware updates arrive over
BLE and are protected by bootloader rollback, so a bad image reverts instead of bricking the unit.

The firmware is ESP-IDF v5.4 / C++17 and has no external component dependencies — everything it
uses ships with IDF. The device drivers (MPU6050, BMP180, HMC5883L, DS3231, NMEA parser,
bit-banged I2C) are all in-tree and readable.

License: PolyForm Noncommercial 1.0.0 — noncommercial use only; commercial use reserved (see [`../LICENSE`](../LICENSE)).

---

## Bill of materials

| Part | Notes |
| --- | --- |
| Seeed Studio XIAO ESP32-C3 | The MCU. Native USB Serial/JTAG console — no UART bridge needed. 4 MB flash. |
| GY-87 10-DOF IMU breakout | Carries MPU6050 (accel + gyro), HMC5883L (magnetometer), BMP180 (barometer). |
| NMEA GPS module | Any u-blox-style module that emits NMEA on a UART. The baud rate is auto-detected. |
| microSD breakout (SPI) | For offline ride logs. Use a **genuine** card — see the gotcha below. |
| DS3231 RTC module | Battery-backed wall clock, so logs are dated before a GPS fix. |

Everything runs at 3V3.

## Wiring

Pin assignments live in [`main/board_pins.h`](main/board_pins.h) (I2C, RTC, GPS) and at the top of
[`main/sdlog.cpp`](main/sdlog.cpp) (SD card). `Dn` is the XIAO silkscreen label; `GPIOn` is what the
firmware actually configures.

### GY-87 — hardware I2C (`I2C_NUM_0`)

| Signal | XIAO pin | GPIO |
| --- | --- | --- |
| SDA | D4 | 6 |
| SCL | D5 | 7 |

Three chips sit on this bus. The MPU6050 answers at `0x68`; `begin()` enables its I2C bypass, which
exposes the two chips on its auxiliary bus to the host:

| Chip | Address |
| --- | --- |
| MPU6050 (accel + gyro) | `0x68` (`0x69` if AD0 is pulled high) |
| HMC5883L (magnetometer) | `0x1E` |
| BMP180 (barometer) | `0x77` |

A boot-time I2C scan prints everything it finds, annotated — the fastest way to catch a wiring
mistake.

### DS3231 RTC — software I2C

| Signal | XIAO pin | GPIO |
| --- | --- | --- |
| SDA | D1 | 3 |
| SCL | D2 | 4 |

The DS3231's address is fixed at `0x68`, which collides with the MPU6050, and the ESP32-C3 has only
one hardware I2C controller. So the RTC gets its own bit-banged bus
([`main/rtc/sw_i2c.cpp`](main/rtc/sw_i2c.cpp)) on two spare pins — roughly 100 kHz, open-drain, no
clock stretching.

### GPS — `UART_NUM_1`

| Signal | XIAO pin | GPIO | Direction |
| --- | --- | --- | --- |
| RX | D7 | 20 | ← GPS TX |
| TX | D6 | 21 | → GPS RX (**not driven**) |

Reception only. D6/GPIO21 is wired through for a future warm-start (UBX/PAIR aiding) but is left as
`UART_PIN_NO_CHANGE`, so the firmware never drives it. The parser tries common baud rates until
sentences start decoding.

### microSD — SPI (`SPI2_HOST`)

| Signal | XIAO pin | GPIO |
| --- | --- | --- |
| MISO | D8 | 8 |
| SCK | D9 | 9 |
| MOSI | D10 | 10 |
| CS | D3 | 5 |

Clocked at 4 MHz rather than the 20 MHz default — 20 MHz is unreliable over dupont jumpers. The
card mounts as FATFS at `/sdcard` and is formatted automatically if the mount fails.

> **Gotcha:** a card that mounts and reads fine but silently drops writes is a **faulty or
> counterfeit card**, not a wiring or firmware fault. The boot-time write self-test (write → fsync →
> read back) exists specifically to catch this; if it reports `FAIL` while the mount succeeded, swap
> in a genuine FAT32 card.

---

## Build and flash

Requires ESP-IDF v5.4 with the C3 toolchain installed and `. $IDF_PATH/export.sh` sourced.

```bash
idf.py -C oss/motonav/firmware set-target esp32c3
idf.py -C oss/motonav/firmware -p <port> flash monitor
```

On macOS `<port>` is usually `/dev/cu.usbmodem*`; on Linux, `/dev/ttyACM*`. The XIAO C3 enumerates
over native USB Serial/JTAG, so no UART bridge is involved.

What is and isn't committed:

- **Committed:** `CMakeLists.txt`, `partitions.csv`, `sdkconfig.defaults`, `main/`, `test/`.
- **Generated, gitignored:** `build/`, `sdkconfig` (derived from `sdkconfig.defaults` on first
  build — delete it to pick up changed defaults), `.cache/`, and `managed_components/` if the IDF
  component manager ever pulls dependencies in. This project currently needs none: every component
  it requires (`driver`, `bt`, `nvs_flash`, `app_update`, `fatfs`, `sdmmc`, `esp_driver_sdspi`)
  ships with IDF.

Key settings from `sdkconfig.defaults`: 4 MB flash, custom two-slot OTA partition table, bootloader
app rollback enabled, USB Serial/JTAG console, NimBLE.

### Partition layout

`partitions.csv`, sized for a 4 MB C3. The app is around 550 KB, so the 1.5 MB slots leave plenty of
headroom.

| Name | Type | SubType | Offset | Size |
| --- | --- | --- | --- | --- |
| `nvs` | data | nvs | `0x9000` | `0x5000` |
| `otadata` | data | ota | `0xe000` | `0x2000` |
| `phy_init` | data | phy | `0x10000` | `0x1000` |
| `ota_0` | app | ota_0 | `0x20000` | `0x180000` |
| `ota_1` | app | ota_1 | `0x1a0000` | `0x180000` |

### Host tests

The DS3231 time/BCD core has host-side unit tests that need no hardware:

```bash
cd oss/motonav/firmware/test
g++ -std=c++17 -I ../main test_time.cpp -o test_time && ./test_time
```

---

## BLE protocol

The device advertises as **`MotoNav`** (connectable, general discoverable) and exposes two primary
services. All UUIDs share the base `b1adXXXX-c0de-4a17-9a3e-1234567890ab`.

| UUID | Role | Properties |
| --- | --- | --- |
| `b1ad0010-c0de-4a17-9a3e-1234567890ab` | Telemetry service | — |
| `b1ad0011-c0de-4a17-9a3e-1234567890ab` | Telemetry characteristic | Notify |
| `b1ad0012-c0de-4a17-9a3e-1234567890ab` | Control characteristic | Write, Write-no-response |
| `b1ad0020-c0de-4a17-9a3e-1234567890ab` | OTA service | — |
| `b1ad0021-c0de-4a17-9a3e-1234567890ab` | OTA control | Write, Write-no-response |
| `b1ad0022-c0de-4a17-9a3e-1234567890ab` | OTA data | Write-no-response |

These are private vendor UUIDs, not Bluetooth SIG-assigned. If you ship your own product alongside
stock MotoNav units, change the base in [`main/config.h`](main/config.h) so clients can't connect to
the wrong device.

### Telemetry packet

Subscribe to `b1ad0011` and the device notifies a **50-byte** packed, **little-endian** struct at
about 10 Hz. It fits comfortably in one notification at a 247-byte MTU.

| Offset | Size | Type | Field | Units / encoding |
| ---: | ---: | --- | --- | --- |
| 0 | 4 | `i32` | `lat_e7` | Latitude, degrees × 1e7 (WGS84). `0` until first fix |
| 4 | 4 | `i32` | `lon_e7` | Longitude, degrees × 1e7 |
| 8 | 2 | `i16` | `speed_x10` | GPS ground speed, km/h × 10 |
| 10 | 2 | `i16` | `heading` | GPS course over ground, degrees (0–359) |
| 12 | 2 | `i16` | `lean_x10` | Roll / lean in the bike frame, degrees × 10 |
| 14 | 2 | `i16` | `pitch_x10` | Pitch in the bike frame, degrees × 10 |
| 16 | 2 | `i16` | `alt_m` | Barometric altitude, metres. `0` if no barometer |
| 18 | 1 | `u8` | `fix_sats` | Bit 0 = GPS fix valid; bits 1–7 = satellite count (`v >> 1`) |
| 19 | 1 | `u8` | `fw_code` | Firmware minor version — displays as `v0.<fw_code>` |
| 20 | 2 | `i16` | `ax_mg` | Accel X, milli-g. **Sensor body frame**, not rotated |
| 22 | 2 | `i16` | `ay_mg` | Accel Y, milli-g |
| 24 | 2 | `i16` | `az_mg` | Accel Z, milli-g |
| 26 | 2 | `i16` | `gx` | Gyro X, deg/s. Body frame, bias-corrected |
| 28 | 2 | `i16` | `gy` | Gyro Y, deg/s |
| 30 | 2 | `i16` | `gz` | Gyro Z, deg/s |
| 32 | 2 | `i16` | `temp_x10` | BMP180 temperature, °C × 10 |
| 34 | 2 | `i16` | `mag_hdg` | Compass heading, degrees. Raw `atan2` — no tilt compensation or declination |
| 36 | 1 | `u8` | `sd_state` | `0` = failed, `1` = mounted, `2` = mounted and write-verified |
| 37 | 4 | `u32` | `sd_bytes` | Bytes written to the current ride file |
| 41 | 4 | `u32` | `rtc_epoch` | DS3231 wall clock, Unix epoch seconds. `0` = unset |
| 45 | 1 | `u8` | `mount_rot` | Active mount rotation: `0`/`1`/`2`/`3` = 0°/90°/180°/270° |
| 46 | 4 | `i32` | `pressure_pa` | BMP180 station pressure, Pa. `0` = no barometer |

**Decode by length, not by assuming 50.** The packet has only ever grown, by appending, so a client
should read as many trailing blocks as the notification actually contains. Historical lengths:
41 bytes (through `sd_bytes`), 45 (`+ rtc_epoch`), 46 (`+ mount_rot`), 50 (`+ pressure_pa`, current).
Older firmware still parses correctly against a client written this way.

Note that `lean_x10` and `pitch_x10` are fused, bike-frame angles — the firmware projects raw accel
and gyro onto calibrated bike axes and runs a complementary filter, so the unit can be mounted at
any angle. The raw `ax`/`gy`/etc. channels stay in the sensor's own body frame for debugging and for
building your own fusion on top.

### Control commands

Write to `b1ad0012`. First byte is the command; arguments are little-endian. Writes shorter than a
command's stated length are ignored.

| Bytes | Length | Command |
| --- | ---: | --- |
| `01` | ≥ 1 | Recalibrate the IMU. Keep the unit **still** in its mounted pose for about a second. Captures gyro bias and the gravity vector, then persists to NVS |
| `02 <rot:u8>` | ≥ 2 | Set mount rotation, `0`–`3` = 0°/90°/180°/270° (masked to 2 bits). Picks which horizontal direction is "forward". Persists, then triggers a recalibration |
| `03 <epoch:u32 LE>` | ≥ 5 | Set the DS3231 wall clock from Unix epoch seconds (UTC). No GPS required |
| `04 <alt_m:i16 LE>` | ≥ 3 | QNH calibration: back-solve the barometer's sea-level reference so current pressure reads as this known altitude in metres (signed). Persists |

If no manual QNH is set, the firmware auto-calibrates it from the first steady GPS fix — roughly 5 s
of contiguous fixes with 6 or more satellites — then locks the reference for the rest of the ride.

### OTA over BLE

Write to `b1ad0021` to drive the update, and stream the raw image to `b1ad0022`:

| Bytes | Meaning |
| --- | --- |
| `01 <size:u32 LE>` | Begin. Opens the inactive OTA partition for a `size`-byte image |
| `02` | Finish. Validates the image, sets the boot partition, and reboots after ~500 ms |
| `03` | Cancel and abort the in-progress write |

Chunks written to the OTA data characteristic are appended in order; each write carries up to 512
bytes. Progress is logged over serial every 50 KB. A failed `esp_ota_write` aborts the session
immediately, leaving the running image untouched.

**Rollback protection.** `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` means a freshly flashed image
boots in a pending state. The app calls `esp_ota_mark_app_valid_cancel_rollback()` only after
running healthy for about 10 seconds (100 loop iterations at 10 Hz). If the new firmware crashes or
boot-loops before that point, the bootloader automatically reverts to the last known-good image
instead of bricking the device. Keep the USB-C port physically reachable anyway, as the last resort.

---

## SD ride logs

Each boot opens a new file `/sdcard/ride_<N>.csv`, where `N` is a monotonic counter kept in NVS and
incremented at every startup. Rows are appended at ~10 Hz and flushed with `fflush` + `fsync` every
50 rows (about every 5 seconds), so an abrupt power cut loses at most a few seconds. On boot the
firmware also lists existing ride files over serial and dumps the head and tail of the newest one.

Header row, 21 columns:

```
t_ms,lat,lon,speed_kmh,heading,lean,pitch,sats,fix,ax,ay,az,gx,gy,gz,temp,mag,epoch_ms,gps_alt,baro_alt,pressure_pa
```

| # | Column | Format | Units | Meaning |
| ---: | --- | --- | --- | --- |
| 1 | `t_ms` | integer | ms | **Milliseconds since boot**, not wall clock. Monotonic; use this for sample spacing |
| 2 | `lat` | `%.6f` | degrees | Latitude, WGS84 |
| 3 | `lon` | `%.6f` | degrees | Longitude, WGS84 |
| 4 | `speed_kmh` | `%.1f` | km/h | GPS ground speed |
| 5 | `heading` | `%.0f` | degrees | GPS course over ground |
| 6 | `lean` | `%.1f` | degrees | Fused roll in the bike frame, relative to the calibrated rest pose |
| 7 | `pitch` | `%.1f` | degrees | Fused pitch in the bike frame |
| 8 | `sats` | integer | count | Satellites reported by the GPS |
| 9 | `fix` | `0`/`1` | — | `1` when the NMEA RMC status is `A` (valid fix) |
| 10 | `ax` | `%.3f` | g | Accel X, sensor body frame |
| 11 | `ay` | `%.3f` | g | Accel Y, sensor body frame |
| 12 | `az` | `%.3f` | g | Accel Z, sensor body frame |
| 13 | `gx` | `%.1f` | deg/s | Gyro X, body frame, bias-corrected |
| 14 | `gy` | `%.1f` | deg/s | Gyro Y |
| 15 | `gz` | `%.1f` | deg/s | Gyro Z |
| 16 | `temp` | `%.1f` | °C | BMP180 temperature |
| 17 | `mag` | `%.0f` | degrees | Raw compass heading, no tilt compensation or declination |
| 18 | `epoch_ms` | integer | ms | Unix epoch in milliseconds, from the DS3231-seeded system clock. Near `0` if no RTC is fitted |
| 19 | `gps_alt` | `%.1f` | m | Altitude reported by the GPS |
| 20 | `baro_alt` | `%.1f` | m | Barometric altitude against the QNH reference |
| 21 | `pressure_pa` | `%.0f` | Pa | BMP180 station pressure |

**Reading the data correctly:** rows are written continuously from boot, including before the GPS
has locked on. A row's position is only meaningful when `fix == 1` **and** `lat`/`lon` are non-zero
— filter on both before mapping or computing distance. IMU, barometer and compass columns are valid
from the first sample regardless of GPS state.

The companion [`../toolkit/`](../toolkit/) parses these CSVs into ride reports.

---

## Configuration

[`main/config.h`](main/config.h) is the single place to re-badge the firmware:

| Constant | Default | What it controls |
| --- | --- | --- |
| `kDeviceName` | `"MotoNav"` | BLE advertised name. Keep it short — it goes in the 31-byte advertising payload |
| `MOTONAV_UUID_BASE` | `b1adXXXX-c0de-4a17-9a3e-1234567890ab` | Vendor UUID prefix for every service and characteristic |
| `kNvsNamespace` | `"motonav"` | NVS namespace for all persisted state. Max 15 chars |
| `kFwVersion` / `kFwCode` | `"0.19"` / `19` | Version string logged over serial, and the version byte streamed in telemetry |
| `kSdWriteMagic` | `"motonav"` | Magic string for the SD write self-test |

Changing `kNvsNamespace` orphans previously saved settings; the device falls back to "not
calibrated" and the rider re-zeros once. Bump `kFwVersion` and `kFwCode` together — after an OTA,
the code arriving over BLE is how you confirm the update actually landed.

Persisted state lives under the NVS namespace as:

| Key | Type | Contents |
| --- | --- | --- |
| `cal` | blob | IMU calibration: gyro bias `(gx0, gy0, gz0)` plus the body-frame gravity vector `(upx, upy, upz)`, six floats. The blob size doubles as a version tag, so an incompatible older calibration is ignored |
| `mount_rot` | `u8` | Mount rotation, 0–3 |
| `qnh_pa` | `u32` | Sea-level pressure reference in Pa. `0` = unset, use standard atmosphere |
| `ridecnt` | `u32` | Monotonic ride counter used to name log files |

Pin assignments are deliberately **not** in `config.h` — they live in
[`main/board_pins.h`](main/board_pins.h) and the top of [`main/sdlog.cpp`](main/sdlog.cpp), next to
the code that uses them.

## Layout

```
firmware/
├── CMakeLists.txt          # project(motonav)
├── partitions.csv          # two-slot OTA table, 4 MB
├── sdkconfig.defaults      # committed config; sdkconfig is generated
└── main/
    ├── config.h            # device name, UUID base, NVS namespace, version
    ├── board_pins.h        # I2C / RTC / GPS pin map
    ├── main.cpp            # bring-up + the 10 Hz sample loop
    ├── ble_telemetry.*     # NimBLE peripheral: telemetry, control, OTA chars
    ├── ota.*               # OTA image receiver
    ├── sdlog.*             # FATFS mount, ride CSV writer, write self-test
    ├── geo.hpp             # shared geo types
    ├── imu/                # MPU6050, BMP180, HMC5883L drivers + fusion
    ├── gps/                # NMEA parser with baud auto-detect
    └── rtc/                # DS3231 + bit-banged I2C + BCD/epoch helpers
```
