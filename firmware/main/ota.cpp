#include "ota.hpp"

#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace motonav::ota {

namespace {
constexpr char TAG[] = "ota";
esp_ota_handle_t g_handle = 0;
const esp_partition_t* g_part = nullptr;
uint32_t g_total = 0;
uint32_t g_recv = 0;
bool g_active = false;
}  // namespace

void begin(uint32_t total_size) {
    if (g_active) esp_ota_abort(g_handle);
    g_part = esp_ota_get_next_update_partition(nullptr);
    if (g_part == nullptr) {
        ESP_LOGE(TAG, "no OTA partition available");
        return;
    }
    esp_err_t e = esp_ota_begin(g_part, OTA_WITH_SEQUENTIAL_WRITES, &g_handle);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(e));
        g_active = false;
        return;
    }
    g_total = total_size;
    g_recv = 0;
    g_active = true;
    ESP_LOGI(TAG, "OTA begin: %u bytes -> partition '%s'", (unsigned)total_size, g_part->label);
}

void data(const uint8_t* d, int len) {
    if (!g_active || len <= 0) return;
    esp_err_t e = esp_ota_write(g_handle, d, len);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_write failed at %u: %s", (unsigned)g_recv, esp_err_to_name(e));
        esp_ota_abort(g_handle);
        g_active = false;
        return;
    }
    g_recv += len;
    if ((g_recv / 51200) != ((g_recv - len) / 51200))
        ESP_LOGI(TAG, "OTA %u / %u", (unsigned)g_recv, (unsigned)g_total);
}

void finish() {
    if (!g_active) return;
    g_active = false;
    esp_err_t e = esp_ota_end(g_handle);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end failed (bad image?): %s", esp_err_to_name(e));
        return;
    }
    if (esp_ota_set_boot_partition(g_part) != ESP_OK) {
        ESP_LOGE(TAG, "set_boot_partition failed");
        return;
    }
    ESP_LOGI(TAG, "OTA complete (%u bytes) — rebooting into new firmware", (unsigned)g_recv);
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
}

void cancel() {
    if (g_active) {
        esp_ota_abort(g_handle);
        g_active = false;
        ESP_LOGW(TAG, "OTA cancelled");
    }
}

uint32_t received() { return g_recv; }
bool active() { return g_active; }

}  // namespace motonav::ota
