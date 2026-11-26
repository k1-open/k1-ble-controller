/**
 * K1 BLE GATT Server — NimBLE implementation for K1 controller.
 *
 * Service layout (6 characteristics, 1 primary service):
 *   CMD_NOTIFY   (Notify)   : FW -> APP  voice cmd / device status / ACK / heartbeat
 *   DATA_WRITE   (Write)    : APP -> FW  nav data / message / control cmd
 *   DEVICE_INFO  (Read)     : FW -> APP  device name, FW version, serial
 *   OTA_CONTROL  (Write)    : APP -> FW  OTA session management
 *   OTA_DATA     (Write NR) : APP -> FW  firmware chunks (throughput)
 *   AUDIO_DATA   (Notify)   : FW -> APP  mic audio stream (8kHz 8bit PCM)
 */

#include "ble_gatt.h"

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_store.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include <string.h>

#define TAG "K1_BLE"

// Forward declarations
static void start_advertising(void);
static int gap_event_cb(struct ble_gap_event *event, void *arg);

// ESP-IDF NimBLE port store config (no public header, declared locally)
void ble_store_config_init(void);

// ============================================================================
// UUIDs — BLE_UUID128_INIT produces the complete initializer (no extra braces)
// ============================================================================

static const ble_uuid128_t svc_uuid =
    BLE_UUID128_INIT(K1_UUID_SVC_LE);

static const ble_uuid128_t chr_cmd_notify_uuid =
    BLE_UUID128_INIT(K1_UUID_CHR_CMD_NOTIFY_LE);

static const ble_uuid128_t chr_data_write_uuid =
    BLE_UUID128_INIT(K1_UUID_CHR_DATA_WRITE_LE);

static const ble_uuid128_t chr_device_info_uuid =
    BLE_UUID128_INIT(K1_UUID_CHR_DEVICE_INFO_LE);

static const ble_uuid128_t chr_ota_control_uuid =
    BLE_UUID128_INIT(K1_UUID_CHR_OTA_CONTROL_LE);

static const ble_uuid128_t chr_ota_data_uuid =
    BLE_UUID128_INIT(K1_UUID_CHR_OTA_DATA_LE);

static const ble_uuid128_t chr_audio_uuid =
    BLE_UUID128_INIT(K1_UUID_CHR_AUDIO_DATA_LE);

// ============================================================================
// Attribute handles (populated by NimBLE during registration)
// ============================================================================

static uint16_t h_cmd_notify;
static uint16_t h_data_write;
static uint16_t h_device_info;
static uint16_t h_ota_control;
static uint16_t h_ota_data;
static uint16_t h_audio;

// ============================================================================
// Runtime state
// ============================================================================

static uint16_t s_conn_handle   = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_mtu           = 23;
static bool     s_cccd_enabled  = false;
static bool     s_audio_cccd_enabled = false;
static uint8_t  s_own_addr_type = 0;

static K1_BleCallbacks s_cb;

// ============================================================================
// Helpers
// ============================================================================

static uint8_t calc_checksum(const uint8_t *data, size_t len)
{
    uint8_t cs = 0;
    for (size_t i = 0; i < len; i++) {
        cs ^= data[i];
    }
    return cs;
}

static size_t build_frame(uint8_t *buf, size_t buf_size,
                          K1_FrameType type, const void *payload, size_t payload_len)
{
    size_t total = K1_FRAME_OVERHEAD + payload_len;
    if (total > buf_size) return 0;

    buf[0] = K1_FRAME_STX;
    buf[1] = (uint8_t)type;
    buf[2] = (uint8_t)(payload_len & 0xFF);
    buf[3] = (uint8_t)((payload_len >> 8) & 0xFF);
    if (payload_len > 0) {
        memcpy(&buf[4], payload, payload_len);
    }
    buf[4 + payload_len] = calc_checksum(buf, 4 + payload_len);
    return total;
}

static int notify_frame(K1_FrameType type, const void *payload, size_t payload_len)
{
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_cccd_enabled) {
        return BLE_HS_ENOTCONN;
    }

    uint8_t buf[K1_FRAME_OVERHEAD + K1_PAYLOAD_MAX];
    size_t len = build_frame(buf, sizeof(buf), type, payload, payload_len);
    if (len == 0) return BLE_HS_EMSGSIZE;

    struct os_mbuf *om = ble_hs_mbuf_from_flat(buf, len);
    if (!om) return BLE_HS_ENOMEM;

    return ble_gatts_notify_custom(s_conn_handle, h_cmd_notify, om);
}

// ============================================================================
// DEVICE_INFO characteristic value builder
// ============================================================================

#define K1_DEV_INFO_FW_VERSION  "0.1.0"

static int build_device_info(char *buf, size_t buf_size)
{
    uint8_t mac[6];
    esp_efuse_mac_get_default(mac);

    return snprintf(buf, buf_size,
        "{\"name\":\"%s\",\"fw\":\"%s\",\"sn\":\"%02X%02X%02X%02X%02X%02X\"}",
        K1_BLE_DEVICE_NAME,
        K1_DEV_INFO_FW_VERSION,
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// ============================================================================
// GATT access callback — dispatches reads & writes per characteristic
// ============================================================================

static int gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)arg;

    // --- DEVICE_INFO Read ---
    if (attr_handle == h_device_info &&
        ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {

        char info[128];
        int len = build_device_info(info, sizeof(info));
        int rc = os_mbuf_append(ctxt->om, info, len);
        return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    // --- DATA_WRITE Write (nav / message / control cmd / heartbeat) ---
    if (attr_handle == h_data_write &&
        ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {

        uint8_t buf[K1_FRAME_OVERHEAD + K1_PAYLOAD_MAX];
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len < K1_FRAME_OVERHEAD || len > sizeof(buf)) {
            ESP_LOGW(TAG, "DATA_WRITE: invalid frame len %u", len);
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, len, NULL);
        if (rc != 0) return BLE_ATT_ERR_UNLIKELY;

        if (buf[0] != K1_FRAME_STX) {
            ESP_LOGW(TAG, "DATA_WRITE: missing STX");
            return BLE_ATT_ERR_UNLIKELY;
        }
        uint16_t payload_len = (uint16_t)buf[2] | ((uint16_t)buf[3] << 8);
        if (K1_FRAME_OVERHEAD + payload_len != len) {
            ESP_LOGW(TAG, "DATA_WRITE: payload len mismatch");
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        uint8_t cs = calc_checksum(buf, 4 + payload_len);
        if (cs != buf[4 + payload_len]) {
            ESP_LOGW(TAG, "DATA_WRITE: checksum mismatch");
            return BLE_ATT_ERR_UNLIKELY;
        }

        K1_FrameType type = (K1_FrameType)buf[1];
        const uint8_t *payload = &buf[4];

        switch (type) {
        case K1_FRAME_NAV_DATA:
            if (payload_len == sizeof(K1_NavDataPayload) && s_cb.on_nav_data) {
                s_cb.on_nav_data((const K1_NavDataPayload *)payload);
            }
            break;
        case K1_FRAME_MESSAGE:
            if (payload_len == sizeof(K1_MessagePayload) && s_cb.on_message) {
                s_cb.on_message((const K1_MessagePayload *)payload);
            }
            break;
        case K1_FRAME_CONTROL_CMD:
            if (payload_len == sizeof(K1_CtrlCmdPayload) && s_cb.on_ctrl_cmd) {
                s_cb.on_ctrl_cmd((const K1_CtrlCmdPayload *)payload);
            }
            break;
        case K1_FRAME_HEALTH_DATA:
            if (payload_len == sizeof(K1_HealthPayload) && s_cb.on_health_data) {
                s_cb.on_health_data((const K1_HealthPayload *)payload);
            }
            break;
        case K1_FRAME_TIME_SYNC:
            if (payload_len == sizeof(K1_TimeSyncPayload) && s_cb.on_time_sync) {
                s_cb.on_time_sync((const K1_TimeSyncPayload *)payload);
            }
            break;
        case K1_FRAME_TRANSLATE_TEXT:
            if (payload_len > 0 && s_cb.on_translate) {
                s_cb.on_translate(payload, payload_len);
            }
            break;
        case K1_FRAME_TRANSCRIBE_TEXT:
            if (payload_len > 0 && s_cb.on_transcribe) {
                s_cb.on_transcribe(payload, payload_len);
            }
            break;
        case K1_FRAME_TELEPROMPT_TEXT:
            if (payload_len > 0 && s_cb.on_teleprompt) {
                s_cb.on_teleprompt(payload, payload_len);
            }
            break;
        case K1_FRAME_AI_HUMAN_TEXT:
            if (payload_len > 0 && s_cb.on_ai_human) {
                s_cb.on_ai_human(payload, payload_len);
            }
            break;
        case K1_FRAME_AI_REPLY_TEXT:
            if (payload_len > 0 && s_cb.on_ai_reply) {
                s_cb.on_ai_reply(payload, payload_len);
            }
            break;
        case K1_FRAME_DELIVERY_ORDER:
            if (payload_len == sizeof(K1_DeliveryOrderPayload) && s_cb.on_delivery_order) {
                s_cb.on_delivery_order((const K1_DeliveryOrderPayload *)payload);
            }
            break;
        case K1_FRAME_HEARTBEAT: {
            const K1_HeartbeatPayload *hb = (const K1_HeartbeatPayload *)payload;
            if (payload_len == sizeof(K1_HeartbeatPayload) && !hb->is_pong) {
                k1_ble_send_heartbeat_pong(hb->seq);
                if (s_cb.on_heartbeat) s_cb.on_heartbeat(hb);
            }
            break;
        }
        default:
            ESP_LOGW(TAG, "DATA_WRITE: unknown frame type 0x%02X", type);
            break;
        }
        return 0;
    }

    // --- OTA_CONTROL Write ---
    if (attr_handle == h_ota_control &&
        ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {

        uint8_t buf[128];
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len < 2 || len > sizeof(buf)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, len, NULL);
        if (rc != 0) return BLE_ATT_ERR_UNLIKELY;

        K1_FrameType type = (K1_FrameType)buf[0];

        switch (type) {
        case K1_FRAME_OTA_START:
            if (s_cb.on_ota_start) {
                s_cb.on_ota_start((const K1_OtaStartPayload *)&buf[1]);
            }
            break;
        case K1_FRAME_OTA_VERIFY:
            if (s_cb.on_ota_verify) {
                s_cb.on_ota_verify((const K1_OtaVerifyPayload *)&buf[1]);
            }
            break;
        case K1_FRAME_OTA_ACTIVATE:
            if (s_cb.on_ota_activate) {
                s_cb.on_ota_activate((const K1_OtaActivatePayload *)&buf[1]);
            }
            break;
        case K1_FRAME_OTA_ABORT:
            if (s_cb.on_ota_abort) s_cb.on_ota_abort();
            break;
        default:
            ESP_LOGW(TAG, "OTA_CONTROL: unknown cmd 0x%02X", type);
            break;
        }
        return 0;
    }

    // --- OTA_DATA Write No Response ---
    if (attr_handle == h_ota_data &&
        ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {

        if (!s_cb.on_ota_chunk) return 0;

        uint8_t buf[sizeof(K1_OtaChunkPayload) + 4];
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len < 6 || len > sizeof(buf)) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, len, NULL);
        if (rc != 0) return BLE_ATT_ERR_UNLIKELY;

        K1_OtaChunkPayload chunk;
        chunk.chunk_seq  = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
        chunk.chunk_size = (uint16_t)buf[2] | ((uint16_t)buf[3] << 8);

        if (chunk.chunk_size > K1_OTA_CHUNK_SIZE) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        memcpy(chunk.data, &buf[4], chunk.chunk_size);
        s_cb.on_ota_chunk(&chunk);
        return 0;
    }

    ESP_LOGW(TAG, "unhandled access: attr=%u op=%u", attr_handle, ctxt->op);
    return BLE_ATT_ERR_UNLIKELY;
}

// ============================================================================
// GATT service definition — inline compound literals (ESP-IDF NimBLE pattern)
// ============================================================================

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid       = &chr_cmd_notify_uuid.u,
                .access_cb  = gatt_access_cb,
                .flags      = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &h_cmd_notify,
            },
            {
                .uuid       = &chr_data_write_uuid.u,
                .access_cb  = gatt_access_cb,
                .flags      = BLE_GATT_CHR_F_WRITE,
                .val_handle = &h_data_write,
            },
            {
                .uuid       = &chr_device_info_uuid.u,
                .access_cb  = gatt_access_cb,
                .flags      = BLE_GATT_CHR_F_READ,
                .val_handle = &h_device_info,
            },
            {
                .uuid       = &chr_ota_control_uuid.u,
                .access_cb  = gatt_access_cb,
                .flags      = BLE_GATT_CHR_F_WRITE,
                .val_handle = &h_ota_control,
            },
            {
                .uuid       = &chr_ota_data_uuid.u,
                .access_cb  = gatt_access_cb,
                .flags      = BLE_GATT_CHR_F_WRITE_NO_RSP,
                .val_handle = &h_ota_data,
            },
            {
                .uuid       = &chr_audio_uuid.u,
                .access_cb  = gatt_access_cb,
                .flags      = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &h_audio,
            },
            { 0 },
        },
    },
    { 0 },
};

// ============================================================================
// GATT register callback — logging only
// ============================================================================

static void gatt_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg)
{
    (void)arg;
    switch (ctxt->op) {
    case BLE_GATT_REGISTER_OP_SVC:
        ESP_LOGD(TAG, "registered service handle=%d", ctxt->svc.handle);
        break;
    case BLE_GATT_REGISTER_OP_CHR:
        ESP_LOGD(TAG, "registered characteristic def_handle=%d val_handle=%d",
                 ctxt->chr.def_handle, ctxt->chr.val_handle);
        break;
    default:
        break;
    }
}

// ============================================================================
// Advertising setup
// ============================================================================

static void start_advertising(void)
{
    struct ble_gap_adv_params adv_params = {0};
    struct ble_hs_adv_fields adv_fields = {0};
    struct ble_hs_adv_fields rsp_fields = {0};
    int rc;

    // --- Advertising data (max 31 bytes) ---
    // Flags: general discoverable, BR/EDR not supported
    adv_fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    // Complete device name (short enough to fit in 31-byte AD with flags)
    adv_fields.name = (uint8_t *)K1_BLE_DEVICE_NAME;
    adv_fields.name_len = strlen(K1_BLE_DEVICE_NAME);
    adv_fields.name_is_complete = 1;

    rc = ble_gap_adv_set_fields(&adv_fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_set_fields: %d", rc);
    }

    // --- Scan response data (max 31 bytes) ---
    // Include 128-bit service UUID so iOS can discover by service
    rsp_fields.uuids128 = (ble_uuid128_t *)&svc_uuid;
    rsp_fields.num_uuids128 = 1;
    rsp_fields.uuids128_is_complete = 1;

    rc = ble_gap_adv_rsp_set_fields(&rsp_fields);
    if (rc != 0) {
        ESP_LOGW(TAG, "adv_rsp_set_fields: %d", rc);
    }

    // --- Start advertising ---
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    /*广播间隔200~300ms：每次广播TX后还要开RX窗口听扫描请求，
     *间隔太密射频睡不下去（30~60ms实测广播态~28mA）。
     *200ms间隔下连接建立最多慢一个间隔，手动连接/重连无感*/
    adv_params.itvl_min  = BLE_GAP_ADV_ITVL_MS(200);
    adv_params.itvl_max  = BLE_GAP_ADV_ITVL_MS(300);

    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, gap_event_cb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_start: %d", rc);
    } else {
        ESP_LOGI(TAG, "Advertising started as \"%s\"", K1_BLE_DEVICE_NAME);
    }
}

// ============================================================================
// GAP event callback — handles connect, disconnect, subscribe, MTU
// ============================================================================

static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {

    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn_handle  = event->connect.conn_handle;
            s_cccd_enabled = false;
            ESP_LOGI(TAG, "Connected, handle=%u", s_conn_handle);

            // Request connection parameters (central decides, this is a hint)
            // 平时用15~30ms省电；APP播放音频时会请求HIGH(15ms)覆盖此范围
            struct ble_gap_upd_params params = {
                .itvl_min = 12,       // 15ms
                .itvl_max = 24,       // 30ms
                .latency  = 0,
                .supervision_timeout = 600,  // 6s — enough for Windows service discovery
            };
            ble_gap_update_params(s_conn_handle, &params);

            if (s_cb.on_connection) s_cb.on_connection(true);
        } else {
            ESP_LOGW(TAG, "Connect failed: status=%d", event->connect.status);
            start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Disconnected, reason=%d", event->disconnect.reason);
        s_conn_handle  = BLE_HS_CONN_HANDLE_NONE;
        s_cccd_enabled = false;
        s_mtu          = 23;

        if (s_cb.on_connection) s_cb.on_connection(false);
        start_advertising();
        return 0;

    case BLE_GAP_EVENT_MTU:
        s_mtu = event->mtu.value;
        ESP_LOGI(TAG, "MTU negotiated: %u", s_mtu);
        return 0;

    case BLE_GAP_EVENT_CONN_UPDATE: {
        /*连接参数更新结果：间隔等参数要从连接描述符读。
         *itvl必须≈15ms才能扛住50通知/秒的音频流*/
        struct ble_gap_conn_desc desc;
        int rc = ble_gap_conn_find(event->conn_update.conn_handle, &desc);
        if (rc == 0) {
            ESP_LOGI(TAG, "CONN_UPDATE: itvl=%.2fms lat=%u timeout=%u status=%d",
                     desc.conn_itvl * 1.25f,
                     desc.conn_latency,
                     desc.supervision_timeout,
                     event->conn_update.status);
        } else {
            ESP_LOGI(TAG, "CONN_UPDATE: status=%d", event->conn_update.status);
        }
        return 0;
    }

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "SUBSCRIBE: attr=%u (cmd=%u/%u, audio=%u/%u) notify=%u",
                 event->subscribe.attr_handle,
                 h_cmd_notify, h_cmd_notify + 1,
                 h_audio, h_audio + 1,
                 event->subscribe.cur_notify);
        if (event->subscribe.attr_handle == h_cmd_notify ||
            event->subscribe.attr_handle == (h_cmd_notify + 1)) {
            s_cccd_enabled = (event->subscribe.cur_notify != 0);
            ESP_LOGI(TAG, "CMD_NOTIFY CCCD: %s", s_cccd_enabled ? "ON" : "OFF");
        }
        if (event->subscribe.attr_handle == h_audio ||
            event->subscribe.attr_handle == (h_audio + 1)) {
            s_audio_cccd_enabled = (event->subscribe.cur_notify != 0);
            ESP_LOGI(TAG, "AUDIO_DATA CCCD: %s", s_audio_cccd_enabled ? "ON" : "OFF");
            /*通知main：V851S按需发流（0x22帧带订阅状态）*/
            if (s_cb.on_audio_subscribe)
                s_cb.on_audio_subscribe(s_audio_cccd_enabled);
        }
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ESP_LOGI(TAG, "Advertising complete, restarting");
        start_advertising();
        return 0;

    default:
        return 0;
    }
}

// ============================================================================
// NimBLE host task
// ============================================================================

static void ble_host_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "NimBLE host task started");
    nimble_port_run();
    ESP_LOGW(TAG, "NimBLE host task exited");
    nimble_port_freertos_deinit();
    vTaskDelete(NULL);
}

// ============================================================================
// Sync and reset callbacks
// ============================================================================

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ensure_addr: %d", rc);
    }

    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "id_infer_auto: %d", rc);
        s_own_addr_type = BLE_OWN_ADDR_PUBLIC;
    }

    start_advertising();
}

static void on_reset(int reason)
{
    ESP_LOGE(TAG, "NimBLE reset; reason=%d", reason);
}

// ============================================================================
// Internal GATT init — register services before host task starts
// ============================================================================

static int gatt_init(void)
{
    int rc;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    rc = ble_gatts_count_cfg(gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "gatts_count_cfg: %d", rc);
        return rc;
    }

    rc = ble_gatts_add_svcs(gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "gatts_add_svcs: %d", rc);
        return rc;
    }

    ESP_LOGI(TAG, "GATT services registered (6 characteristics)");
    return 0;
}

// ============================================================================
// Public API
// ============================================================================

esp_err_t k1_ble_init(const K1_BleCallbacks *cbs)
{
    if (!cbs) return ESP_ERR_INVALID_ARG;
    memcpy(&s_cb, cbs, sizeof(K1_BleCallbacks));

    // 1) Initialize NimBLE port
    int rc = nimble_port_init();
    if (rc != 0) {
        ESP_LOGE(TAG, "nimble_port_init: %d", rc);
        return ESP_FAIL;
    }

    // 2) Configure host callbacks (only these 4 exist in this NimBLE version)
    ble_hs_cfg.reset_cb           = on_reset;
    ble_hs_cfg.sync_cb            = on_sync;
    ble_hs_cfg.gatts_register_cb  = gatt_register_cb;
    ble_hs_cfg.store_status_cb    = ble_store_util_status_rr;

    // No pairing/bonding in K1 v1 — just works (no IO caps)
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 1;   // allow pairing (Windows requires it)
    ble_hs_cfg.sm_sc = 0;        // legacy pairing, no Secure Connections

    // 3) Register GATT services
    rc = gatt_init();
    if (rc != 0) {
        return ESP_FAIL;
    }

    // 4) Device name and appearance
    rc = ble_svc_gap_device_name_set(K1_BLE_DEVICE_NAME);
    if (rc != 0) {
        ESP_LOGW(TAG, "device_name_set: %d", rc);
    }
    ble_svc_gap_device_appearance_set(0x0080); // Generic Glasses

    // 5) Persistent store for bonding/CCCD (required by NimBLE)
    ble_store_config_init();

    // 6) Start NimBLE host task
    nimble_port_freertos_init(ble_host_task);

    ESP_LOGI(TAG, "BLE init complete, waiting for sync...");
    return ESP_OK;
}

esp_err_t k1_ble_deinit(void)
{
    int rc = ble_gap_adv_stop();
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "adv_stop: %d", rc);
    }

    if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(s_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }

    s_conn_handle  = BLE_HS_CONN_HANDLE_NONE;
    s_cccd_enabled = false;
    memset(&s_cb, 0, sizeof(s_cb));

    return ESP_OK;
}

// ============================================================================
// Send functions
// ============================================================================

esp_err_t k1_ble_send_voice_cmd(K1_VoiceCmdID cmd_id, uint8_t confidence)
{
    K1_VoiceCmdPayload p = {
        .cmd_id       = (uint8_t)cmd_id,
        .confidence   = confidence,
        .timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000),
    };
    int rc = notify_frame(K1_FRAME_VOICE_CMD, &p, sizeof(p));
    if (rc != 0) {
        ESP_LOGW(TAG, "send_voice_cmd: %d", rc);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t k1_ble_send_device_status(const K1_DeviceStatusPayload *status)
{
    if (!status) return ESP_ERR_INVALID_ARG;
    int rc = notify_frame(K1_FRAME_DEVICE_STATUS, status, sizeof(*status));
    if (rc != 0) {
        ESP_LOGW(TAG, "send_device_status: %d", rc);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t k1_ble_send_ack(K1_AckCode code, uint8_t frame_type)
{
    K1_AckPayload p = {
        .ack_code       = (uint8_t)code,
        .ack_frame_type = frame_type,
    };
    int rc = notify_frame(K1_FRAME_ACK, &p, sizeof(p));
    return (rc == 0) ? ESP_OK : ESP_FAIL;
}

esp_err_t k1_ble_send_heartbeat_pong(uint16_t seq)
{
    K1_HeartbeatPayload p = { .is_pong = 1, .seq = seq };
    int rc = notify_frame(K1_FRAME_HEARTBEAT, &p, sizeof(p));
    return (rc == 0) ? ESP_OK : ESP_FAIL;
}

esp_err_t k1_ble_send_delivery_state(uint8_t state)
{
    int rc = notify_frame(K1_FRAME_DELIVERY_STATE, &state, sizeof(state));
    return (rc == 0) ? ESP_OK : ESP_FAIL;
}

/*音频流转发：payload = seq u16 LE + 160B 8bit PCM（20ms/帧，50帧/秒）。
 *APP未订阅AUDIO_DATA或MTU放不下整帧(170B)时直接丢弃，音频允许丢帧*/
esp_err_t k1_ble_send_audio_frame(const uint8_t *payload, uint16_t payload_len)
{
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_audio_cccd_enabled) {
        return BLE_HS_ENOTCONN;
    }

    if (s_mtu < K1_FRAME_OVERHEAD + payload_len + 3) {
        return BLE_HS_EMSGSIZE;
    }

    uint8_t buf[K1_FRAME_OVERHEAD + K1_PAYLOAD_MAX];
    size_t len = build_frame(buf, sizeof(buf), K1_FRAME_AUDIO_DATA,
                             payload, payload_len);
    if (len == 0) return BLE_HS_EMSGSIZE;

    struct os_mbuf *om = ble_hs_mbuf_from_flat(buf, len);
    if (!om) return BLE_HS_ENOMEM;

    return ble_gatts_notify_custom(s_conn_handle, h_audio, om);
}

// ============================================================================
// Query
// ============================================================================

bool k1_ble_is_connected(void)
{
    return s_conn_handle != BLE_HS_CONN_HANDLE_NONE && s_cccd_enabled;
}

bool k1_ble_audio_subscribed(void)
{
    return s_audio_cccd_enabled;
}

uint16_t k1_ble_get_mtu(void)
{
    return s_mtu;
}
