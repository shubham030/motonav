# MotoNav

A source-available **motorbike/bicycle ride logger** — a coin-sized tracker
you zip-tie to the bike, plus the tool that turns its SD card into an honest
ride report.

The device logs lean angle, GPS, speed, heading, and raw IMU at ~10 Hz — to a
microSD card offline **and** over Bluetooth to a phone. No subscription, no
cloud, no app required. Pull the card after a ride, run one command, and get a
self-contained dashboard: your route, your lean angle through every corner, top
speed, stops.

```
   ┌─────────────────┐        BLE 50-byte pkt @10Hz         ┌────────────┐
   │  MotoNav tracker │ ───────────────────────────────────▶│  phone app │
   │  ESP32-C3 + IMU  │                                      └────────────┘
   │  + GPS + microSD │ ──┐  CSV row @10Hz (offline)
   └─────────────────┘   │
                         ▼
                    ┌─────────┐   python -m motonav   ┌──────────────────────┐
                    │ SD card │ ─────────────────────▶│ REPORT.md + dashboard │
                    └─────────┘                       └──────────────────────┘
```

### See what it produces

A real **Goa → Chorla waterfall motorcycle ride**, rendered by the toolkit —
switchable map (speed / lean / surface / GPS fix), pan + zoom, detected rough &
off-road sections, and hard-jolt markers. Try it on the
[bundled sample data](toolkit/examples/goa-chorla) (no hardware needed):

```bash
cd toolkit && python -m motonav examples/goa-chorla --out out/ && open out/report.html
```

[![MotoNav sample report — Goa to Chorla waterfall](toolkit/examples/goa-chorla-report/report.png)](toolkit/examples/goa-chorla-report/report.html)

**It works for bicycles too.** Point it at any Garmin/Strava GPS log — here's a
real [**400 km audax brevet**](toolkit/examples/brevet-400): 404 km, 2276 m
climbed, cornering and an elevation profile. It's a GPS-only computer, so lean is
derived from the route and the accelerometer-only panels (surface, jolts) simply
don't appear.
[interactive report](toolkit/examples/brevet-400-report/report.html) ·
[screenshot](toolkit/examples/brevet-400-report/report.png)

## Two parts

| | |
|---|---|
| **[`firmware/`](firmware/)** | ESP32-C3 (Seeed XIAO) firmware — GY-87 IMU + GPS + microSD + DS3231 RTC. Streams a 50-byte BLE telemetry packet, logs CSV to SD, OTA-updatable with bootloader rollback. ESP-IDF v5.4 / C++17, no external component deps. |
| **[`toolkit/`](toolkit/)** | Python 3.11 parser + report generator. Auto-discovers rides from a folder of logs, computes accurate stats (glitch-filtered distance, hysteresis stop detection, mount-bias-corrected lean, corner detection), and renders a portable HTML dashboard. Standard library only. |

The two are independent: the firmware works with any BLE client; the toolkit
reads any CSV with a compatible header (see its
[input format](toolkit/README.md#input-format)), not just MotoNav's.

## Hardware

<!-- Edit this list with your exact parts, models, and buy links. -->

| Part | Notes |
|---|---|
| Seeed Studio XIAO ESP32-C3 | the MCU — native USB, 4 MB flash |
| GY-87 10-DOF IMU | MPU6050 (accel + gyro) + HMC5883L (magnetometer) + BMP180 (barometer) |
| NMEA GPS module | any u-blox-style module on a UART |
| microSD breakout (SPI) | offline ride logs — use a **genuine** card |
| DS3231 RTC | battery-backed wall clock |

Full wiring, pin map, and build/flash steps: **[firmware/README.md](firmware/README.md)**.

**Build video:** _coming soon_

## Quick start

**Flash the tracker** (needs [ESP-IDF v5.4](https://docs.espressif.com/projects/esp-idf/en/v5.4/)):
```bash
idf.py -C firmware -p /dev/ttyACM0 flash monitor
```
Wire it per the [firmware BOM + pin map](firmware/README.md). Re-badging for your
own product is a one-file change: [`firmware/main/config.h`](firmware/main/config.h)
holds the device name, BLE UUID base, and NVS namespace.

**Report on a ride** (Python 3.11, no dependencies):
```bash
python -m motonav /Volumes/SD --out ride-report   # from toolkit/
open ride-report/report.html
```

**Test it on the bench** — see live telemetry over BLE without a phone app, and
follow the compile → flash → stream bring-up ladder in [`tools/`](tools/):
```bash
pip install bleak && python tools/ble_monitor.py     # decoded telemetry @10 Hz
```

## Why it exists

Commercial bike trackers lock the data behind an app and a subscription. MotoNav
keeps the raw telemetry yours: an open, hackable logger and an offline tool that
reports on it. The parser is deliberately careful about accuracy — it corrects
for the mount tilt, ignores GPS teleport glitches, and never silently invents
distance across the spans the receiver missed (it reports them as gaps).

## License

**PolyForm Noncommercial 1.0.0 + Share-Alike** — free to use, modify, and share
for any noncommercial purpose. If you build on it, your version must stay open
and noncommercial too (share-alike). Commercial use is reserved by the copyright
holder; get in touch for a commercial license. See [`LICENSE`](LICENSE).
