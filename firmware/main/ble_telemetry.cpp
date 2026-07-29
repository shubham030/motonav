#include "ble_telemetry.hpp"

#include "config.h"
#include "ota.hpp"

#include <cstring>

#include "esp_log.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

namespace motonav::ble {

namespace {
constexpr char TAG[] = "ble-tel";

uint8_t  g_own_addr_type = 0;
uint16_t g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
uint16_t g_tel_val_handle = 0;
uint16_t g_ctrl_val_handle = 0;
uint16_t g_ota_ctrl_handle = 0;
uint16_t g_ota_data_handle = 0;
bool     g_subscribed = false;
volatile bool g_recalibrate = false;
volatile int  g_rotation = -1;  // 0..3 when the phone sets it, else -1
volatile int64_t g_set_time = -1;  // Unix epoch (UTC s) when the phone sets the clock, else -1
constexpr int kNoAlt = -100000;    // sentinel (outside any real altitude)
volatile int  g_set_altitude = kNoAlt;  // metres when the phone calibrates QNH, else sentinel

// All UUIDs derive from the single vendor base in config.h:
//
//   service   b1ad0010-c0de-4a17-9a3e-1234567890ab
//   telemetry b1ad0011-c0de-4a17-9a3e-1234567890ab  (notify)
//   control   b1ad0012-c0de-4a17-9a3e-1234567890ab  (write: [cmd][arg])
//   OTA svc   b1ad0020 / control b1ad0021 (write) / data b1ad0022 (write-no-rsp)
//
// To re-badge for another product, change MOTONAV_UUID_BASE in config.h — the
// 16-bit selectors below stay as they are.
const ble_uuid128_t kSvcUuid =
    BLE_UUID128_INIT(MOTONAV_UUID_BASE(config::kSvcSel[0], config::kSvcSel[1]));
const ble_uuid128_t kTelUuid =
    BLE_UUID128_INIT(MOTONAV_UUID_BASE(config::kTelSel[0], config::kTelSel[1]));
const ble_uuid128_t kCtrlUuid =
    BLE_UUID128_INIT(MOTONAV_UUID_BASE(config::kCtrlSel[0], config::kCtrlSel[1]));
const ble_uuid128_t kOtaSvcUuid =
    BLE_UUID128_INIT(MOTONAV_UUID_BASE(config::kOtaSvcSel[0], config::kOtaSvcSel[1]));
const ble_uuid128_t kOtaCtrlUuid =
    BLE_UUID128_INIT(MOTONAV_UUID_BASE(config::kOtaCtrlSel[0], config::kOtaCtrlSel[1]));
const ble_uuid128_t kOtaDataUuid =
    BLE_UUID128_INIT(MOTONAV_UUID_BASE(config::kOtaDataSel[0], config::kOtaDataSel[1]));

void start_advertising();

int tel_access_cb(uint16_t, uint16_t, struct ble_gatt_access_ctxt*, void*) {
    return 0;  // notify-only; no reads/writes
}

// Control: [cmd][arg...].
//   0x01                  = recalibrate IMU
//   0x02 [rot]            = set mount rotation (0..3)
//   0x03 [u32 epoch LE]   = set the RTC clock (Unix epoch, UTC seconds)
//   0x04 [i16 alt_m LE]   = QNH calibrate: set the barometer's sea-level
//                           reference so the current pressure reads as this
//                           known altitude in metres (signed)
int ctrl_access_cb(uint16_t, uint16_t, struct ble_gatt_access_ctxt* ctxt, void*) {
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    uint8_t b[8] = {0};
    uint16_t len = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, b, sizeof(b), &len) != 0 || len < 1)
        return BLE_ATT_ERR_UNLIKELY;
    if (b[0] == 0x01) {
        g_recalibrate = true;
        ESP_LOGI(TAG, "recalibrate requested");
    } else if (b[0] == 0x02 && len >= 2) {
        g_rotation = b[1] & 3;
        ESP_LOGI(TAG, "mount rotation -> %d", g_rotation);
    } else if (b[0] == 0x03 && len >= 5) {
        g_set_time = static_cast<int64_t>(static_cast<uint32_t>(b[1]) |
                     (static_cast<uint32_t>(b[2]) << 8) | (static_cast<uint32_t>(b[3]) << 16) |
                     (static_cast<uint32_t>(b[4]) << 24));
        ESP_LOGI(TAG, "set-time -> epoch %lld", g_set_time);
    } else if (b[0] == 0x04 && len >= 3) {
        g_set_altitude = static_cast<int16_t>(b[1] | (b[2] << 8));  // sign-extend
        ESP_LOGI(TAG, "QNH calibrate -> %d m", g_set_altitude);
    }
    return 0;
}

const struct ble_gatt_chr_def kChars[] = {
    {
        .uuid = &kTelUuid.u,
        .access_cb = tel_access_cb,
        .flags = BLE_GATT_CHR_F_NOTIFY,
        .val_handle = &g_tel_val_handle,
    },
    {
        .uuid = &kCtrlUuid.u,
        .access_cb = ctrl_access_cb,
        .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
        .val_handle = &g_ctrl_val_handle,
    },
    {0},
};

// OTA control: [0x01][u32 size]=begin, [0x02]=finish, [0x03]=cancel.
int ota_ctrl_cb(uint16_t, uint16_t, struct ble_gatt_access_ctxt* ctxt, void*) {
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    uint8_t b[8] = {0};
    uint16_t len = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, b, sizeof(b), &len) != 0 || len < 1)
        return BLE_ATT_ERR_UNLIKELY;
    if (b[0] == 0x01 && len >= 5) {
        const uint32_t size = static_cast<uint32_t>(b[1]) | (static_cast<uint32_t>(b[2]) << 8) |
                              (static_cast<uint32_t>(b[3]) << 16) |
                              (static_cast<uint32_t>(b[4]) << 24);
        ota::begin(size);
    } else if (b[0] == 0x02) {
        ota::finish();
    } else if (b[0] == 0x03) {
        ota::cancel();
    }
    return 0;
}

// OTA data: a raw firmware chunk.
int ota_data_cb(uint16_t, uint16_t, struct ble_gatt_access_ctxt* ctxt, void*) {
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    uint8_t b[512];
    uint16_t len = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, b, sizeof(b), &len) != 0) return BLE_ATT_ERR_UNLIKELY;
    ota::data(b, len);
    return 0;
}

const struct ble_gatt_chr_def kOtaChars[] = {
    {
        .uuid = &kOtaCtrlUuid.u,
        .access_cb = ota_ctrl_cb,
        .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
        .val_handle = &g_ota_ctrl_handle,
    },
    {
        .uuid = &kOtaDataUuid.u,
        .access_cb = ota_data_cb,
        .flags = BLE_GATT_CHR_F_WRITE_NO_RSP,
        .val_handle = &g_ota_data_handle,
    },
    {0},
};

const struct ble_gatt_svc_def kServices[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &kSvcUuid.u,
        .characteristics = kChars,
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &kOtaSvcUuid.u,
        .characteristics = kOtaChars,
    },
    {0},
};

int gap_event(struct ble_gap_event* event, void*) {
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            g_conn_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "connected");
        } else {
            start_advertising();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        g_subscribed = false;
        ESP_LOGI(TAG, "disconnected; re-advertising");
        start_advertising();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == g_tel_val_handle) {
            g_subscribed = event->subscribe.cur_notify;
            ESP_LOGI(TAG, "subscribe=%d", g_subscribed);
        }
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        start_advertising();
        break;
    default:
        break;
    }
    return 0;
}

void start_advertising() {
    struct ble_hs_adv_fields fields = {};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    const char* name = ble_svc_gap_device_name();
    fields.name = reinterpret_cast<uint8_t*>(const_cast<char*>(name));
    fields.name_len = std::strlen(name);
    fields.name_is_complete = 1;
    ble_gap_adv_set_fields(&fields);

    struct ble_gap_adv_params adv_params = {};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    ble_gap_adv_start(g_own_addr_type, nullptr, BLE_HS_FOREVER, &adv_params, gap_event, nullptr);
}

void on_sync() {
    ble_hs_id_infer_auto(0, &g_own_addr_type);
    start_advertising();
}

void host_task(void*) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}
}  // namespace

void start() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    if (nimble_port_init() != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed");
        return;
    }
    ble_hs_cfg.sync_cb = on_sync;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_gatts_count_cfg(kServices);
    ble_gatts_add_svcs(kServices);
    ble_svc_gap_device_name_set(config::kDeviceName);
    nimble_port_freertos_init(host_task);
}

void notify(const uint8_t* data, int len) {
    if (g_conn_handle == BLE_HS_CONN_HANDLE_NONE || !g_subscribed) return;
    struct os_mbuf* om = ble_hs_mbuf_from_flat(data, len);
    if (om) ble_gatts_notify_custom(g_conn_handle, g_tel_val_handle, om);
}

bool isSubscribed() { return g_subscribed; }

bool takeRecalibrate() {
    if (g_recalibrate) {
        g_recalibrate = false;
        return true;
    }
    return false;
}

int takeMountRotation() {
    const int r = g_rotation;
    g_rotation = -1;
    return r;
}

int64_t takeSetTime() {
    const int64_t v = g_set_time;
    g_set_time = -1;
    return v;
}

int takeSetAltitude() {
    const int v = g_set_altitude;
    g_set_altitude = kNoAlt;
    return v;  // kNoAlt (-100000) when the phone hasn't sent a QNH calibration
}

}  // namespace motonav::ble
