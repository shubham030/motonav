#pragma once
#include <cstdint>

// MotoNav — single place to change the device's identity.
//
// Everything brand-specific lives here so the firmware can be re-badged for
// another product without touching the sensor, logging or OTA code. Nothing in
// this header affects behaviour: change a name, the device answers to a new
// name; change the UUID prefix, the app scans for a new service.
namespace motonav::config {

// ---------------------------------------------------------------------------
// Identity
// ---------------------------------------------------------------------------

// BLE GAP device name — what the unit advertises as and what the phone shows
// in its scan list. Keep it short: it goes in the advertising payload (31 bytes
// total), so anything over ~20 characters risks crowding out the flags.
constexpr char kDeviceName[] = "MotoNav";

// NVS namespace for all persisted state (IMU calibration blob, mount rotation,
// QNH reference, ride counter). Max 15 characters — an NVS hard limit.
// Changing this orphans previously saved settings; the device simply falls back
// to "not calibrated" and the rider re-zeros once.
constexpr char kNvsNamespace[] = "motonav";

// Firmware version. kFwVersion is what gets logged over serial; kFwCode is the
// minor number streamed in every telemetry packet so the app can display the
// running version and gate features. Bump BOTH together — after an OTA, the
// code arriving over BLE is how you confirm the update actually took.
constexpr char kFwVersion[] = "0.19";  // v0.<kFwCode>
constexpr uint8_t kFwCode = 19;

// ---------------------------------------------------------------------------
// BLE UUIDs
// ---------------------------------------------------------------------------
//
// All services and characteristics share one 128-bit base:
//
//     b1adXXXX-c0de-4a17-9a3e-1234567890ab
//              ^^^^ the 16-bit selector below
//
//   0x0010  telemetry service
//   0x0011    telemetry characteristic  (notify, 50-byte packet @ ~10 Hz)
//   0x0012    control characteristic    (write, [cmd][arg...])
//   0x0020  OTA service
//   0x0021    OTA control characteristic (write, begin/finish/cancel)
//   0x0022    OTA data characteristic    (write-no-response, raw image chunks)
//
// INTEGRATORS: these are private/vendor UUIDs, not Bluetooth SIG-assigned, so
// they carry no registration cost — but if you ship your own product alongside
// stock MotoNav units you should pick your own random base to avoid a client
// connecting to the wrong device. Change kUuidBase below and keep the selectors
// as they are; the byte array is little-endian (reverse of how the UUID reads),
// so byte 12 is the low half of the selector and byte 13 the high half.
#define MOTONAV_UUID_BASE(sel_lo, sel_hi)                       \
    0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x3e, 0x9a,             \
    0x17, 0x4a, 0xde, 0xc0, (sel_lo), (sel_hi), 0xad, 0xb1

// 16-bit selectors (the XXXX above).
constexpr uint8_t kSvcSel[2]      = {0x10, 0x00};  // telemetry service
constexpr uint8_t kTelSel[2]      = {0x11, 0x00};  // telemetry characteristic
constexpr uint8_t kCtrlSel[2]     = {0x12, 0x00};  // control characteristic
constexpr uint8_t kOtaSvcSel[2]   = {0x20, 0x00};  // OTA service
constexpr uint8_t kOtaCtrlSel[2]  = {0x21, 0x00};  // OTA control
constexpr uint8_t kOtaDataSel[2]  = {0x22, 0x00};  // OTA data

// ---------------------------------------------------------------------------
// SD card
// ---------------------------------------------------------------------------

// Magic string for the SD write self-test: written to /sdcard/wtest.txt, fsynced,
// then read back. A card that mounts and reads but silently drops the write-back
// is counterfeit — the self-test is how the device tells you that instead of
// producing empty ride files. Must fit the 8-byte read buffer in sdlog.cpp.
constexpr char kSdWriteMagic[] = "motonav";

}  // namespace motonav::config
