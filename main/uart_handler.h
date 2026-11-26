/**
 * K1 UART Handler
 *
 * Bidirectional UART bridge for external peripherals (voice module, etc.).
 * Received data is dispatched via callback; outgoing data is queued for TX.
 */

#ifndef K1_UART_HANDLER_H
#define K1_UART_HANDLER_H

#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>

// ============================================================================
// Callback
// ============================================================================

typedef void (*k1_uart_rx_cb)(const uint8_t *data, size_t len);

// ============================================================================
// Lifecycle
// ============================================================================

/**
 * Initialize UART with the given pins and baud rate.
 * Starts a FreeRTOS task for async RX.
 *
 * @param tx_pin   UART TX GPIO (set -1 to disable)
 * @param rx_pin   UART RX GPIO (set -1 to disable)
 * @param rts_pin  UART RTS GPIO (-1 to disable flow control)
 * @param cts_pin  UART CTS GPIO (-1 to disable flow control)
 * @param baud     Baud rate (e.g., 115200)
 * @param rx_cb    Callback for received data (NULL = discard)
 */
esp_err_t k1_uart_init(int tx_pin, int rx_pin, int rts_pin, int cts_pin,
                       int baud, k1_uart_rx_cb rx_cb);

// ============================================================================
// Send
// ============================================================================

/** Send data over UART. Non-blocking, copies data to TX ring buffer. */
esp_err_t k1_uart_send(const uint8_t *data, size_t len);

/** Send a protocol frame over UART: STX + FrameType + PayloadLen(LE16) + Payload + XOR checksum.
 *  Same format as the BLE link, so the receiver (V851S) parses both identically. */
esp_err_t k1_uart_send_frame(uint8_t frame_type, const void *payload, size_t payload_len);

#endif // K1_UART_HANDLER_H
