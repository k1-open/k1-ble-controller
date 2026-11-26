/**
 * K1 BLE GATT Server API
 *
 * Initializes the NimBLE GATT server with all K1 service characteristics,
 * manages connection state, and dispatches incoming/outgoing data.
 */

#ifndef K1_BLE_GATT_H
#define K1_BLE_GATT_H

#include "ble_protocol.h"
#include "esp_err.h"
#include <stdbool.h>

// ============================================================================
// Callback types — upper layers register these to receive APP data
// ============================================================================

typedef void (*k1_ble_voice_cmd_cb)(const K1_VoiceCmdPayload *cmd);
typedef void (*k1_ble_nav_data_cb)(const K1_NavDataPayload *nav);
typedef void (*k1_ble_message_cb)(const K1_MessagePayload *msg);
typedef void (*k1_ble_ctrl_cmd_cb)(const K1_CtrlCmdPayload *ctrl);
typedef void (*k1_ble_health_data_cb)(const K1_HealthPayload *health);
typedef void (*k1_ble_time_sync_cb)(const K1_TimeSyncPayload *time);
typedef void (*k1_ble_translate_cb)(const uint8_t *text, uint16_t len);
typedef void (*k1_ble_transcribe_cb)(const uint8_t *data, uint16_t len);
typedef void (*k1_ble_teleprompt_cb)(const uint8_t *text, uint16_t len);
typedef void (*k1_ble_ai_human_cb)(const uint8_t *text, uint16_t len);
typedef void (*k1_ble_ai_reply_cb)(const uint8_t *text, uint16_t len);
typedef void (*k1_ble_delivery_order_cb)(const K1_DeliveryOrderPayload *order);
typedef void (*k1_ble_heartbeat_cb)(const K1_HeartbeatPayload *hb);

typedef void (*k1_ble_ota_start_cb)(const K1_OtaStartPayload *start);
typedef void (*k1_ble_ota_chunk_cb)(const K1_OtaChunkPayload *chunk);
typedef void (*k1_ble_ota_verify_cb)(const K1_OtaVerifyPayload *verify);
typedef void (*k1_ble_ota_activate_cb)(const K1_OtaActivatePayload *activate);
typedef void (*k1_ble_ota_abort_cb)(void);

typedef void (*k1_ble_conn_cb)(bool connected);

// ============================================================================
// Callback registration
// ============================================================================

typedef struct {
    k1_ble_voice_cmd_cb    on_voice_cmd;
    k1_ble_nav_data_cb     on_nav_data;
    k1_ble_message_cb      on_message;
    k1_ble_ctrl_cmd_cb     on_ctrl_cmd;
    k1_ble_health_data_cb  on_health_data;
    k1_ble_time_sync_cb    on_time_sync;
    k1_ble_translate_cb    on_translate;
    k1_ble_transcribe_cb   on_transcribe;
    k1_ble_teleprompt_cb   on_teleprompt;
    k1_ble_ai_human_cb     on_ai_human;
    k1_ble_ai_reply_cb     on_ai_reply;
    k1_ble_delivery_order_cb on_delivery_order;
    k1_ble_heartbeat_cb    on_heartbeat;
    k1_ble_conn_cb         on_connection;
    /*APP订阅/取消订阅音频通知（AUDIO_DATA CCCD变化），V851S按需发流用*/
    k1_ble_conn_cb         on_audio_subscribe;

    // OTA callbacks (optional — if NULL, OTA is handled internally)
    k1_ble_ota_start_cb    on_ota_start;
    k1_ble_ota_chunk_cb    on_ota_chunk;
    k1_ble_ota_verify_cb   on_ota_verify;
    k1_ble_ota_activate_cb on_ota_activate;
    k1_ble_ota_abort_cb    on_ota_abort;
} K1_BleCallbacks;

// ============================================================================
// Lifecycle
// ============================================================================

/**
 * Initialize NimBLE host, register GATT services, and start advertising.
 * Must be called once after NVS flash is initialized.
 * Callbacks are copied internally — the struct can live on the stack.
 */
esp_err_t k1_ble_init(const K1_BleCallbacks *cbs);

/**
 * Deinitialize BLE, stop advertising, disconnect.
 */
esp_err_t k1_ble_deinit(void);

// ============================================================================
// Send functions (FW -> APP via Notify)
// ============================================================================

/**
 * Notify APP of a recognized voice command.
 * Blocks until the notification is queued or fails.
 * Target latency: ≤500ms from voice detection.
 */
esp_err_t k1_ble_send_voice_cmd(K1_VoiceCmdID cmd_id, uint8_t confidence);

/**
 * Notify APP of current device status.
 * Typically called every 2s and on status change.
 */
esp_err_t k1_ble_send_device_status(const K1_DeviceStatusPayload *status);

/**
 * Send ACK or NACK in response to an APP write.
 */
esp_err_t k1_ble_send_ack(K1_AckCode code, uint8_t frame_type);

/**
 * Send heartbeat pong response.
 */
esp_err_t k1_ble_send_heartbeat_pong(uint16_t seq);

/**
 * Notify APP of delivery order state (V851S button driven).
 * state: 0=接单确认, 1=取餐中, 2=送餐中, 3=订单完成
 */
esp_err_t k1_ble_send_delivery_state(uint8_t state);

/**
 * Forward a V851S audio frame to APP via the AUDIO_DATA characteristic.
 * payload = seq u16 LE + 160B 8bit PCM (20ms). Dropped silently when the
 * APP has not subscribed or the negotiated MTU cannot carry a full frame.
 */
esp_err_t k1_ble_send_audio_frame(const uint8_t *payload, uint16_t payload_len);

// ============================================================================
// Query
// ============================================================================

/** True when a BLE central is connected and the CMD_NOTIFY CCCD is enabled. */
bool k1_ble_is_connected(void);

/** True when the APP has subscribed the AUDIO_DATA notification (CCCD on). */
bool k1_ble_audio_subscribed(void);

/** Returns the current MTU for the active connection (0 if disconnected). */
uint16_t k1_ble_get_mtu(void);

#endif // K1_BLE_GATT_H
