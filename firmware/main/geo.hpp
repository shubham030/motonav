#pragma once
#include <cstdint>

namespace motonav {

// A geographic point in 1e-7 degrees (the integer encoding used over BLE and by
// NMEA/u-blox). 1e-7 deg ≈ 1.1 cm, plenty for navigation.
struct GeoPoint {
    int32_t lat_e7;
    int32_t lon_e7;
};

// A turn/junction along the route. `dir` is a coarse direction code shared with
// the phone app:
//   0 straight  1 left  2 right  3 slight-left  4 slight-right
//   5 sharp-left  6 sharp-right  7 u-turn  8 roundabout  9 arrive  10 depart
struct Maneuver {
    int32_t lat_e7;
    int32_t lon_e7;
    uint8_t dir;
};

}  // namespace motonav
