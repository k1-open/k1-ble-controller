/**
 * K1 UART Handler — K1 controller UART driver wrapper.
 */

#include "uart_handler.h"
#include "ble_protocol.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <string.h>

#define TAG              "K1_UART"
#define UART_PORT        UART_NUM_1
#define RX_BUF_SIZE      1024    /*单次读取缓冲：音频流20ms一帧167B，取1KB有余量*/
#define TX_BUF_SIZE      1024
#define RX_TASK_STACK    4096
#define RX_TASK_PRIO     8       /*音频流持续到达，提高优先级防止被BLE任务饿死*/

static k1_uart_rx_cb s_rx_cb = NULL;
static QueueHandle_t s_rx_queue = NULL;
static bool s_initialized = false;

// ============================================================================
// RX Task
// ============================================================================

static void rx_task(void *arg)
{
    uint8_t buf[RX_BUF_SIZE];

    while (1) {
        /*20ms读周期：音频流20ms一帧，及时搬走数据防止环形缓冲溢出*/
        int len = uart_read_bytes(UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(20));
        if (len > 0 && s_rx_cb) {
            s_rx_cb(buf, (size_t)len);
        }
    }
}

// ============================================================================
// Public API
// ============================================================================

esp_err_t k1_uart_init(int tx_pin, int rx_pin, int rts_pin, int cts_pin,
                       int baud, k1_uart_rx_cb rx_cb)
{
    if (s_initialized) return ESP_OK;

    int flow_ctrl = (rts_pin >= 0 && cts_pin >= 0);

    uart_config_t uart_config = {
        .baud_rate  = baud,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = flow_ctrl ? UART_HW_FLOWCTRL_CTS_RTS : UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_param_config(UART_PORT, &uart_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "param_config: %s", esp_err_to_name(err));
        return err;
    }

    err = uart_set_pin(UART_PORT, tx_pin, rx_pin,
                       flow_ctrl ? rts_pin : UART_PIN_NO_CHANGE,
                       flow_ctrl ? cts_pin : UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_pin: %s", esp_err_to_name(err));
        return err;
    }

    /*显式使能硬件流控：仅靠param_config有时RTS不会真正输出*/
    if (flow_ctrl) {
        uart_set_hw_flow_ctrl(UART_PORT, UART_HW_FLOWCTRL_CTS_RTS, 96);
    }

    /*TX驱动能力提到40mA（默认20mA），对抗高阻焊点导致的摆幅衰减*/
    if (tx_pin >= 0) {
        gpio_set_drive_capability(tx_pin, GPIO_DRIVE_CAP_3);
    }

    err = uart_driver_install(UART_PORT, RX_BUF_SIZE * 2, TX_BUF_SIZE * 2,
                               0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "driver_install: %s", esp_err_to_name(err));
        return err;
    }

    if (flow_ctrl) {
        /*RX FIFO水位超过阈值时自动拉低RTS，通知对端暂停发送*/
        uart_set_rx_full_threshold(UART_PORT, 96);
    }

    s_rx_cb = rx_cb;

    if (rx_cb && rx_pin >= 0) {
        xTaskCreate(rx_task, "k1_uart_rx", RX_TASK_STACK, NULL,
                    RX_TASK_PRIO, NULL);
    }

    s_initialized = true;
    ESP_LOGI(TAG, "UART init OK  TX=%d RX=%d RTS=%d CTS=%d flow=%s baud=%d",
             tx_pin, rx_pin, rts_pin, cts_pin,
             flow_ctrl ? "CTS_RTS" : "off", baud);
    return ESP_OK;
}

esp_err_t k1_uart_send(const uint8_t *data, size_t len)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    int sent = uart_write_bytes(UART_PORT, data, len);
    if (sent < 0) return ESP_FAIL;
    uart_wait_tx_done(UART_PORT, pdMS_TO_TICKS(100));
    return ESP_OK;
}

esp_err_t k1_uart_send_frame(uint8_t frame_type, const void *payload, size_t payload_len)
{
    if (payload_len > K1_PAYLOAD_MAX) return ESP_ERR_INVALID_ARG;

    uint8_t buf[K1_FRAME_OVERHEAD + K1_PAYLOAD_MAX];
    size_t total = K1_FRAME_OVERHEAD + payload_len;

    buf[0] = K1_FRAME_STX;
    buf[1] = frame_type;
    buf[2] = (uint8_t)(payload_len & 0xFF);
    buf[3] = (uint8_t)((payload_len >> 8) & 0xFF);
    if (payload_len > 0) {
        memcpy(&buf[4], payload, payload_len);
    }

    uint8_t cs = 0;
    for (size_t i = 0; i < 4 + payload_len; i++) {
        cs ^= buf[i];
    }
    buf[4 + payload_len] = cs;

    ESP_LOGI(TAG, "UART TX frame type=0x%02X total=%u", frame_type, (unsigned)total);
    return k1_uart_send(buf, total);
}
