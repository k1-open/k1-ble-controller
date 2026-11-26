/**
 * K1 BLE OTA Handler — firmware update over BLE.
 *
 * Stateless callbacks, driven by the BLE GATT layer. Each callback maps
 * directly to an esp_ota_* API call following the official ESP-IDF pattern:
 * examples/system/ota/native_ota_example/main/native_ota_example.c
 */

#include "ota_handler.h"

#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>

#define TAG "K1_OTA"

// ============================================================================
// OTA state
// ============================================================================

typedef enum {
    K1_OTA_IDLE,
    K1_OTA_RECEIVING,
    K1_OTA_VERIFIED,   // esp_ota_end() passed, waiting for ACTIVATE
} k1_ota_state_t;

static k1_ota_state_t      s_state          = K1_OTA_IDLE;
static esp_ota_handle_t    s_handle         = 0;
static const esp_partition_t *s_partition   = NULL;
static uint32_t            s_expected_size  = 0;
static uint32_t            s_expected_crc32 = 0;
static uint32_t            s_written        = 0;

// ============================================================================
// Helpers
// ============================================================================

static const char *state_name(k1_ota_state_t s)
{
    switch (s) {
    case K1_OTA_IDLE:     return "IDLE";
    case K1_OTA_RECEIVING: return "RECEIVING";
    case K1_OTA_VERIFIED:  return "VERIFIED";
    default:               return "?";
    }
}

// ============================================================================
// Callbacks
// ============================================================================

void k1_ota_on_start(const K1_OtaStartPayload *start)
{
    esp_err_t err;

    if (s_state != K1_OTA_IDLE) {
        ESP_LOGW(TAG, "OTA_START ignored — already in state %s", state_name(s_state));
        return;
    }

    ESP_LOGI(TAG, "OTA_START | size=%" PRIu32 " crc=0x%08" PRIX32
             " chunks=%u partition=%u version=%s",
             start->image_size, start->image_crc32,
             start->chunk_count, start->target_partition, start->fw_version);

    s_partition = esp_ota_get_next_update_partition(NULL);
    if (!s_partition) {
        ESP_LOGE(TAG, "No OTA partition available");
        return;
    }
    ESP_LOGI(TAG, "Writing to partition %s at offset 0x%" PRIx32,
             s_partition->label, s_partition->address);

    err = esp_ota_begin(s_partition, OTA_WITH_SEQUENTIAL_WRITES, &s_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        s_partition = NULL;
        return;
    }

    s_expected_size  = start->image_size;
    s_expected_crc32 = start->image_crc32;
    s_written        = 0;
    s_state          = K1_OTA_RECEIVING;
    ESP_LOGI(TAG, "OTA ready to receive %u chunks", start->chunk_count);
}

void k1_ota_on_chunk(const K1_OtaChunkPayload *chunk)
{
    if (s_state != K1_OTA_RECEIVING) {
        ESP_LOGW(TAG, "OTA_CHUNK ignored — state=%s", state_name(s_state));
        return;
    }

    /*超过声明大小=对端多发（旧APK重发/协议不一致），拒绝写入保护分区*/
    if (s_written >= s_expected_size) {
        ESP_LOGW(TAG, "chunk %u ignored — expected %" PRIu32 " bytes already received",
                 chunk->chunk_seq, s_expected_size);
        return;
    }

    esp_err_t err = esp_ota_write(s_handle, chunk->data, chunk->chunk_size);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
        esp_ota_abort(s_handle);
        s_state = K1_OTA_IDLE;
        return;
    }

    s_written += chunk->chunk_size;
    ESP_LOGD(TAG, "chunk %u: %u bytes (%" PRIu32 "/%" PRIu32 ")",
             chunk->chunk_seq, chunk->chunk_size, s_written, s_expected_size);

    // Log progress at each 10%
    static uint8_t last_pct = 255;
    uint8_t pct = (uint8_t)(s_written * 100 / s_expected_size);
    if (pct > 100) pct = 100;
    if (pct != last_pct && pct % 10 == 0) {
        ESP_LOGI(TAG, "OTA progress: %u%%", pct);
        last_pct = pct;
    }
}

void k1_ota_on_verify(const K1_OtaVerifyPayload *verify)
{
    if (s_state != K1_OTA_RECEIVING) {
        ESP_LOGW(TAG, "OTA_VERIFY ignored — state=%s", state_name(s_state));
        return;
    }

    ESP_LOGI(TAG, "OTA_VERIFY | partition=%u expected_crc=0x%08" PRIX32,
             verify->target_partition, verify->expected_crc32);

    esp_err_t err = esp_ota_end(s_handle);
    if (err != ESP_OK) {
        if (err == ESP_ERR_OTA_VALIDATE_FAILED) {
            ESP_LOGE(TAG, "Image validation failed — firmware corrupt");
        } else {
            ESP_LOGE(TAG, "esp_ota_end failed: %s", esp_err_to_name(err));
        }
        s_state = K1_OTA_IDLE;
        return;
    }

    ESP_LOGI(TAG, "OTA image written & verified (%" PRIu32 "/%" PRIu32 " bytes)",
             s_written, s_expected_size);
    s_state = K1_OTA_VERIFIED;
    ESP_LOGI(TAG, "Ready to activate — send OTA_ACTIVATE to reboot");
}

void k1_ota_on_activate(const K1_OtaActivatePayload *activate)
{
    if (s_state != K1_OTA_VERIFIED) {
        ESP_LOGW(TAG, "OTA_ACTIVATE ignored — state=%s (need VERIFIED)", state_name(s_state));
        return;
    }

    ESP_LOGI(TAG, "OTA_ACTIVATE | partition=%u delay=%us",
             activate->target_partition, activate->delay_s);

    esp_err_t err = esp_ota_set_boot_partition(s_partition);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "OTA complete! Restarting in %u seconds...", activate->delay_s);

    // Brief delay so the log and any BLE ACK can flush
    for (int i = activate->delay_s; i > 0; i--) {
        ESP_LOGI(TAG, "  restart in %d...", i);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    esp_restart();
}

void k1_ota_on_abort(void)
{
    ESP_LOGI(TAG, "OTA_ABORT | state=%s written=%" PRIu32, state_name(s_state), s_written);

    if (s_state == K1_OTA_RECEIVING) {
        esp_ota_abort(s_handle);
    }
    s_state    = K1_OTA_IDLE;
    s_handle   = 0;
    s_partition = NULL;
    s_written   = 0;
}

// ============================================================================
// Query
// ============================================================================

bool k1_ota_is_in_progress(void)
{
    return s_state == K1_OTA_RECEIVING;
}

uint8_t k1_ota_progress_pct(void)
{
    if (s_expected_size == 0) return 0;
    uint8_t pct = (uint8_t)(s_written * 100 / s_expected_size);
    return pct > 100 ? 100 : pct;
}

const char *k1_ota_status_str(void)
{
    return state_name(s_state);
}
