#pragma once
#include <cstdint>
#include "driver/uart.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace motonav::gps {

struct GpsData {
    double   lat_deg = 0, lon_deg = 0;
    float    alt_m = 0;
    float    speed_kmh = 0;
    float    course_deg = 0;     // course over ground (heading of motion)
    int      fix_quality = 0;    // GGA quality: 0 = no fix
    int      num_sats = 0;
    bool     valid = false;      // RMC status == 'A'
    uint8_t  hour = 0, minute = 0, second = 0;  // UTC
    uint32_t sentences = 0;      // total parsed (liveness counter)
    uint32_t rx_bytes  = 0;      // total raw bytes seen on the UART
    int      baud = 0;           // detected baud, 0 until locked
    uint8_t  sample[24] = {};    // latest raw bytes (NMEA vs garbage diagnosis)
    uint8_t  sample_len = 0;
    int      cur_baud = 0;       // baud being tried right now
};

// Reads NMEA from a u-blox GPS over UART. RX-only is fine (no config sent).
// Auto-detects the baud rate by trying common rates until sentences parse.
class NmeaGps {
public:
    esp_err_t begin(uart_port_t port, int rx_gpio, int tx_gpio = UART_PIN_NO_CHANGE);
    bool latest(GpsData& out);

private:
    static void taskTramp(void* arg);
    void run();
    void parseLine(char* line);

    uart_port_t       port_    = UART_NUM_1;
    int               rx_gpio_ = -1;
    int               tx_gpio_ = UART_PIN_NO_CHANGE;
    GpsData           data_{};
    SemaphoreHandle_t mtx_ = nullptr;
};

}  // namespace motonav::gps
