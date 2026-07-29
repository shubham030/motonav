# MotoNav tools — bench testing

Utilities for bringing up and testing the tracker without a phone app.

## `ble_monitor.py` — live telemetry over BLE

Connects to the tracker and prints decoded telemetry at ~10 Hz — lean, pitch,
speed, position, fix/sats, SD state, firmware version. The fastest way to see
that the firmware works and the sensors read sanely.

```bash
pip install bleak
python ble_monitor.py                 # scan for "MotoNav" and stream
python ble_monitor.py --raw           # also show raw packet hex
python ble_monitor.py --list          # list nearby BLE devices (find the name/address)
python ble_monitor.py --address <UUID>
```

Sample output:
```
lean +23.4°  pitch  -1.2°    48 km/h  fix✓  9sat  45.46420,9.18950  alt   21m  T31.0  sd=verified  fw0.19
```

> macOS grants Bluetooth to apps individually — the first run prompts for
> permission for your terminal. Approve it in **System Settings → Privacy &
> Security → Bluetooth** and re-run.

It decodes the 50-byte packet from `firmware/main/main.cpp` (`struct Telemetry`)
and tolerates shorter frames from older firmware.

## Recommended bring-up order

Work up the ladder — each step rules out a layer before the next.

1. **Compile** (no hardware) — proves the rebrand/refactor is sound:
   ```bash
   idf.py -C ../firmware build
   ```
2. **Flash + serial monitor** — proves it boots. Watch for the I2C scan finding
   the IMU/RTC, the SD write-verify passing, GPS lines, and
   `advertising as 'MotoNav'`:
   ```bash
   idf.py -C ../firmware -p /dev/tty.usbmodem* flash monitor
   ```
3. **See the data** — two options:
   - **This script** (`ble_monitor.py`) — decoded telemetry on your laptop. Best.
   - **nRF Connect** (free iOS/Android app) — scan → connect to `MotoNav` →
     subscribe to characteristic `b1ad0011` → watch raw hex. Zero setup, good
     for a first "is it notifying?" check, but you read raw bytes.
4. **Log check** — ride (or wave it around near a window for a fix), then run
   the [toolkit](../toolkit/) on the SD card:
   ```bash
   python -m motonav /Volumes/<SD> --out ride-report && open ride-report/report.html
   ```

## What "working" looks like

| Symptom | Meaning |
| --- | --- |
| Serial: I2C scan lists `0x68`, `0x1E`, `0x77` | IMU + magnetometer + baro wired OK |
| Serial: `SD write self-test: PASS` | genuine card, logging will work (a FAIL = counterfeit card dropping writes) |
| `ble_monitor.py`: `sd=verified` | same, over the air |
| `fix✓` with `sat ≥ 4` and a real lat/lon | GPS has locked (needs sky view; cold start can take minutes) |
| `lean` near 0° when upright, swings ± when you tilt it | IMU + complementary filter working |
