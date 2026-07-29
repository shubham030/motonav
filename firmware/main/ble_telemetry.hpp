#pragma once
#include <cstdint>

namespace motonav::ble {

// Start the BLE peripheral: advertise under config::kDeviceName (default
// "MotoNav") and expose a telemetry Notify characteristic the phone subscribes
// to, plus a control characteristic and the OTA service. UUIDs come from
// config.h.
void start();

// Push a telemetry packet to the subscribed phone (no-op if none).
void notify(const uint8_t* data, int len);

// True once the phone has subscribed to notifications.
bool isSubscribed();

// Control commands from the phone (control characteristic). Poll from the loop.
bool takeRecalibrate();   // true once if a recalibration was requested
int  takeMountRotation(); // 0..3 if the phone set a new mount rotation, else -1
int64_t takeSetTime();    // Unix epoch (UTC seconds) if the phone set the clock, else -1
int  takeSetAltitude();   // known altitude (m) if the phone sent a QNH calibration, else -100000

}  // namespace motonav::ble
