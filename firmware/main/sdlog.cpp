#include "sdlog.hpp"

#include "config.h"

#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

#include "esp_log.h"
#include "driver/spi_common.h"
#include "driver/sdspi_host.h"
#include "sdmmc_cmd.h"
#include "esp_vfs_fat.h"

namespace motonav::sd {

namespace {
constexpr char TAG[] = "sd";
// XIAO C3 (matches wiring): MISO=D8/GPIO8, CLK=D9/GPIO9, MOSI=D10/GPIO10, CS=D3/GPIO5
constexpr int kSck = 9, kMiso = 8, kMosi = 10, kCs = 5;
constexpr char kMount[] = "/sdcard";

sdmmc_card_t* g_card = nullptr;
bool g_mounted = false;
FILE* g_file = nullptr;
uint32_t g_bytes = 0;  // bytes written to the current ride file
bool g_write_ok = false;  // write→fsync→read-back self-test passed
}  // namespace

bool begin() {
    spi_bus_config_t bus = {};
    bus.mosi_io_num = kMosi;
    bus.miso_io_num = kMiso;
    bus.sclk_io_num = kSck;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 4096;
    if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed");
        return false;
    }

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SPI2_HOST;
    host.max_freq_khz = 4000;  // 4 MHz: 20 MHz default is unreliable over dupont jumpers
    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = static_cast<gpio_num_t>(kCs);
    slot.host_id = SPI2_HOST;

    esp_vfs_fat_sdmmc_mount_config_t mcfg = {};
    mcfg.format_if_mount_failed = true;  // a blank/odd card still works
    mcfg.max_files = 3;
    mcfg.allocation_unit_size = 16 * 1024;

    esp_err_t e = esp_vfs_fat_sdspi_mount(kMount, &host, &slot, &mcfg, &g_card);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "mount failed: %s (check wiring D8/9/10 + CS=D3, power, card)",
                 esp_err_to_name(e));
        return false;
    }
    g_mounted = true;
    ESP_LOGI(TAG, "SD mounted: %llu MB", sizeMB());
    sdmmc_card_print_info(stdout, g_card);

    // Write self-test: write + fsync + read-back, logging each step so we can see
    // exactly where a write fails (card vs wire vs filesystem). Normal filename
    // (no leading dot) to rule out FATFS dot-name quirks.
    {
        const char* tp = "/sdcard/wtest.txt";
        FILE* tf = std::fopen(tp, "w");
        int wn = -99, sr = -99;
        long sz = -1;
        // Sized from the magic so config::kSdWriteMagic can be changed freely:
        // fgets() needs room for the string plus its terminator.
        char buf[sizeof(config::kSdWriteMagic) + 1] = {};
        if (tf) {
            wn = std::fputs(config::kSdWriteMagic, tf);
            std::fflush(tf);
            sr = fsync(fileno(tf));
            std::fclose(tf);
            struct stat st;
            if (stat(tp, &st) == 0) sz = static_cast<long>(st.st_size);
            FILE* rf = std::fopen(tp, "r");
            if (rf) {
                (void)std::fgets(buf, sizeof(buf), rf);
                std::fclose(rf);
            }
        }
        g_write_ok = (std::strcmp(buf, config::kSdWriteMagic) == 0);
        ESP_LOGI(TAG, "SD write self-test: %s (fopen=%s fputs=%d fsync=%d size=%ld read='%s')",
                 g_write_ok ? "PASS" : "FAIL", tf ? "ok" : "NULL", wn, sr, sz, buf);
    }
    return true;
}

bool writeOk() { return g_write_ok; }

bool mounted() { return g_mounted; }

uint64_t sizeMB() {
    if (g_card == nullptr) return 0;
    return (static_cast<uint64_t>(g_card->csd.capacity) * g_card->csd.sector_size) / (1024 * 1024);
}

void startRide(uint32_t id) {
    if (!g_mounted) return;
    if (g_file) {
        fclose(g_file);
        g_file = nullptr;
    }
    g_bytes = 0;
    char path[48];
    std::snprintf(path, sizeof(path), "%s/ride_%lu.csv", kMount, static_cast<unsigned long>(id));
    g_file = std::fopen(path, "w");
    if (g_file) {
        const char* hdr =
            "t_ms,lat,lon,speed_kmh,heading,lean,pitch,sats,fix,ax,ay,az,gx,gy,gz,temp,mag,"
            "epoch_ms,gps_alt,baro_alt,pressure_pa\n";
        std::fputs(hdr, g_file);
        g_bytes += std::strlen(hdr);
        flush();  // fsync immediately so the file is non-zero on the card right away
        ESP_LOGI(TAG, "logging to %s", path);
    } else {
        ESP_LOGE(TAG, "could not open %s", path);
    }
}

void logLine(const char* s) {
    if (g_file == nullptr) return;
    std::fputs(s, g_file);
    g_bytes += std::strlen(s);
}

uint32_t bytesWritten() { return g_bytes; }

void flush() {
    if (g_file) {
        std::fflush(g_file);          // C buffer -> FATFS
        fsync(fileno(g_file));        // FATFS -> card + commit the directory entry (size)
    }
}

void dumpRides() {
    if (!g_mounted) return;
    // Static buffers: keep ~2 KB off the small main-task stack (it was overflowing
    // here on boot → "Stack protection fault"). dumpRides runs once, so static is fine.
    static char newest[300];
    static char path[300];
    static char line[256];
    static char tail[5][256];
    newest[0] = '\0';
    DIR* dir = opendir(kMount);
    if (dir == nullptr) {
        ESP_LOGW(TAG, "opendir failed");
        return;
    }
    long newestSz = -1;
    ESP_LOGI(TAG, "---- SD ride files ----");
    for (dirent* e = readdir(dir); e != nullptr; e = readdir(dir)) {
        if (std::strncmp(e->d_name, "ride_", 5) != 0) continue;
        std::snprintf(path, sizeof(path), "%s/%s", kMount, e->d_name);
        struct stat st;
        if (stat(path, &st) == 0) {
            ESP_LOGI(TAG, "  %-18s %ld bytes", e->d_name, static_cast<long>(st.st_size));
            if (st.st_size > newestSz) {
                newestSz = st.st_size;
                std::snprintf(newest, sizeof(newest), "%s", path);
            }
        }
    }
    closedir(dir);
    if (newestSz <= 0) {
        ESP_LOGW(TAG, "no ride data on card");
        return;
    }
    ESP_LOGI(TAG, "---- newest: %s (%ld bytes) ----", newest, static_cast<long>(newestSz));
    FILE* f = std::fopen(newest, "r");
    if (f == nullptr) return;
    int total = 0;
    while (std::fgets(line, sizeof(line), f) != nullptr) {
        if (total < 20) std::printf("%s", line);  // header + first rows
        std::snprintf(tail[total % 5], sizeof(tail[0]), "%s", line);
        ++total;
    }
    std::fclose(f);
    ESP_LOGI(TAG, "---- %d lines total; last 5: ----", total);
    for (int i = (total > 5 ? total - 5 : 0); i < total; ++i) std::printf("%s", tail[i % 5]);
    ESP_LOGI(TAG, "---- end dump ----");
}

}  // namespace motonav::sd
