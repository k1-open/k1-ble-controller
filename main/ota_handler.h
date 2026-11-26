/**
 * K1 BLE OTA Handler
 *
 * Receives firmware chunks via BLE GATT OTA callbacks and writes them to
 * the inactive OTA partition using the standard esp_ota_* API.
 *
 * Flow:
 *   1. APP sends OTA_START  → esp_ota_get_next_update_partition() + esp_ota_begin()
 *   2. APP sends OTA_CHUNK  → esp_ota_write()
 *   3. APP sends OTA_VERIFY → esp_ota_end()
 *   4. APP sends OTA_ACTIVATE → esp_ota_set_boot_partition() + esp_restart()
 *   5. APP sends OTA_ABORT  → esp_ota_abort() (any time)
 *
 * Based on: esp-idf/examples/system/ota/native_ota_example
 */

#ifndef K1_OTA_HANDLER_H
#define K1_OTA_HANDLER_H

#include "ble_protocol.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

// ============================================================================
// Callbacks — to be registered in K1_BleCallbacks
// ============================================================================

void k1_ota_on_start(const K1_OtaStartPayload *start);
void k1_ota_on_chunk(const K1_OtaChunkPayload *chunk);
void k1_ota_on_verify(const K1_OtaVerifyPayload *verify);
void k1_ota_on_activate(const K1_OtaActivatePayload *activate);
void k1_ota_on_abort(void);

// ============================================================================
// Query
// ============================================================================

/** True while OTA is in-progress (blocks normal operations like nav). */
bool k1_ota_is_in_progress(void);

/** Progress 0-100, valid only when in progress. */
uint8_t k1_ota_progress_pct(void);

/** Human-readable status for logging. */
const char *k1_ota_status_str(void);

#endif // K1_OTA_HANDLER_H
