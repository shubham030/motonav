#include "nmea_gps.hpp"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <cstdlib>
#include <cstring>

namespace motonav::gps {

namespace {
constexpr char TAG[] = "gps";

// Convert NMEA ddmm.mmmm + hemisphere to signed decimal degrees.
double nmeaToDeg(const char* s, const char* hemi) {
    if (s == nullptr || *s == '\0') return 0.0;
    double v = atof(s);
    int deg = static_cast<int>(v / 100.0);
    double minutes = v - deg * 100.0;
    double d = deg + minutes / 60.0;
    if (hemi != nullptr && (*hemi == 'S' || *hemi == 'W')) d = -d;
    return d;
}

// Split a NMEA line in place on ',' and '*'. Returns field count.
int split(char* s, char** f, int maxf) {
    int n = 0;
    f[n++] = s;
    for (char* p = s; *p != '\0' && n < maxf; ++p) {
        if (*p == ',' || *p == '*') {
            *p = '\0';
            f[n++] = p + 1;
        }
    }
    return n;
}
}  // namespace

esp_err_t NmeaGps::begin(uart_port_t port, int rx_gpio, int tx_gpio) {
    port_ = port;
    rx_gpio_ = rx_gpio;
    tx_gpio_ = tx_gpio;
    mtx_ = xSemaphoreCreateMutex();
    if (mtx_ == nullptr) return ESP_ERR_NO_MEM;

    uart_config_t cfg = {};
    cfg.baud_rate  = 9600;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    esp_err_t e = uart_driver_install(port_, 2048, 0, 0, nullptr, 0);
    if (e != ESP_OK) return e;
    uart_param_config(port_, &cfg);
    uart_set_pin(port_, tx_gpio_, rx_gpio_, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    // tskNO_AFFINITY so this works on the single-core C3 (the S3 build pinned to
    // core 1, which doesn't exist here and panics).
    BaseType_t ok =
        xTaskCreatePinnedToCore(&NmeaGps::taskTramp, "gps", 4096, this, 5, nullptr, tskNO_AFFINITY);
    return ok == pdPASS ? ESP_OK : ESP_FAIL;
}

void NmeaGps::taskTramp(void* arg) { static_cast<NmeaGps*>(arg)->run(); }

void NmeaGps::run() {
    static const int kBauds[] = {9600, 4800, 115200, 38400, 57600};
    constexpr int kNumBauds = 5;
    int bi = 0;
    bool locked = false;
    char line[128];
    int li = 0;
    uint8_t buf[256];

    uint32_t base = 0;  // parsed-sentence count at the start of this scan window
    int64_t scan_end = esp_timer_get_time() + 1500000;  // 1.5 s per baud

    for (;;) {
        int r = uart_read_bytes(port_, buf, sizeof(buf), pdMS_TO_TICKS(50));
        if (r > 0) {
            int cp = r < 24 ? r : 24;
            xSemaphoreTake(mtx_, portMAX_DELAY);
            data_.rx_bytes += r;
            memcpy(data_.sample, buf, cp);
            data_.sample_len = static_cast<uint8_t>(cp);
            data_.cur_baud = kBauds[bi];
            xSemaphoreGive(mtx_);
        }
        for (int i = 0; i < r; ++i) {
            uint8_t b = buf[i];
            if (b == '\n' || b == '\r') {
                if (li > 5) {
                    line[li] = '\0';
                    parseLine(line);
                }
                li = 0;
            } else if (li < static_cast<int>(sizeof(line)) - 1) {
                line[li++] = static_cast<char>(b);
            }
        }

        if (!locked && esp_timer_get_time() > scan_end) {
            uint32_t now;
            xSemaphoreTake(mtx_, portMAX_DELAY);
            now = data_.sentences;
            xSemaphoreGive(mtx_);
            if (now > base) {                       // real NMEA parsed at this baud
                locked = true;
                xSemaphoreTake(mtx_, portMAX_DELAY);
                data_.baud = kBauds[bi];
                xSemaphoreGive(mtx_);
                ESP_LOGI(TAG, "NMEA locked @ %d baud", kBauds[bi]);
            } else {                                 // try the next baud
                bi = (bi + 1) % kNumBauds;
                uart_set_baudrate(port_, kBauds[bi]);
                uart_flush_input(port_);
                li = 0;
                xSemaphoreTake(mtx_, portMAX_DELAY);
                base = data_.sentences;
                xSemaphoreGive(mtx_);
                scan_end = esp_timer_get_time() + 1500000;
            }
        }
    }
}

void NmeaGps::parseLine(char* line) {
    if (line[0] != '$') return;
    char* f[20];
    int n = split(line, f, 20);
    if (n < 1 || strlen(f[0]) < 6) return;

    const char* type = f[0] + 3;  // skip "$Gx" talker prefix
    if (strncmp(type, "RMC", 3) == 0 && n >= 10) {
        xSemaphoreTake(mtx_, portMAX_DELAY);
        data_.valid   = (f[2][0] == 'A');
        data_.lat_deg = nmeaToDeg(f[3], f[4]);
        data_.lon_deg = nmeaToDeg(f[5], f[6]);
        if (f[7][0] != '\0') data_.speed_kmh  = atof(f[7]) * 1.852f;  // knots -> km/h
        if (f[8][0] != '\0') data_.course_deg = atof(f[8]);
        if (strlen(f[1]) >= 6) {
            data_.hour   = (f[1][0] - '0') * 10 + (f[1][1] - '0');
            data_.minute = (f[1][2] - '0') * 10 + (f[1][3] - '0');
            data_.second = (f[1][4] - '0') * 10 + (f[1][5] - '0');
        }
        data_.sentences++;
        xSemaphoreGive(mtx_);
    } else if (strncmp(type, "GGA", 3) == 0 && n >= 10) {
        xSemaphoreTake(mtx_, portMAX_DELAY);
        data_.fix_quality = atoi(f[6]);
        data_.num_sats    = atoi(f[7]);
        if (f[9][0] != '\0') data_.alt_m = atof(f[9]);
        data_.sentences++;
        xSemaphoreGive(mtx_);
    }
}

bool NmeaGps::latest(GpsData& out) {
    if (mtx_ == nullptr) return false;
    xSemaphoreTake(mtx_, portMAX_DELAY);
    out = data_;
    xSemaphoreGive(mtx_);
    return true;
}

}  // namespace motonav::gps
