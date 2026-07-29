#pragma once
#include <cstdint>

// BLE OTA receiver — writes a firmware image streamed from the phone into the
// inactive OTA partition, then reboots into it. Driven by the OTA characteristics
// in ble_telemetry.cpp.
namespace motonav::ota {

void begin(uint32_t total_size);          // start an update (size in bytes)
void data(const uint8_t* d, int len);     // append a firmware chunk
void finish();                            // validate, set boot partition, reboot
void cancel();                            // abort the in-progress update

uint32_t received();                      // bytes written so far
bool active();

}  // namespace motonav::ota
