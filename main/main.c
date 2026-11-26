/**
 * K1 BLE GATT + UART — 完整收发 Demo
 *
 * UART:
 *   - 接收外部设备数据，日志输出（可转发到 BLE）
 *   - APP 下发的控制指令同步通过 UART 发出
 *
 * BLE 发送 (FW → APP, Notify):
 *   - 每 2s 上报设备状态
 *   - 每 10s 模拟语音指令（实际接入 SU-03T 后删除此定时器）
 *
 * BLE 接收 (APP → FW, Write):
 *   - 导航/消息/控制/心跳/OTA
 */

#include <stdio.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_pm.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "ble_gatt.h"
#include "ota_handler.h"
#include "uart_handler.h"

#define TAG "MAIN"


// UART pin config (UART1)
// 与原理图 LP_UART 标注对齐：GPIO5=TXD, GPIO4=RXD, GPIO2=RTSN, GPIO3=CTSN
// 流控暂时关闭（-1），先验证 TX/RX 基本功能
#define UART_TX_PIN  5
#define UART_RX_PIN  4
#define UART_RTS_PIN 2
#define UART_CTS_PIN 3
#define UART_BAUD     115200

// ============================================================================
// UART RX callback — received data from external peripheral
// ============================================================================

/*UART RX 帧解析：与 BLE DATA_WRITE 同格式 (STX+type+len LE+XOR)，
 *来自 V851S 的语音指令帧 -> 原始ID透传给手机，语义映射由APP决定*/
/*HL7095充电状态缓存（V851S每2秒经UART帧0x23上报）*/
static K1_PowerStatusPayload g_power;

static void handle_uart_frame(uint8_t type, const uint8_t *payload, uint16_t len)
{
    if (type == K1_FRAME_UART_VOICE_CMD && len >= 2) {
        ESP_LOGI(TAG, "AT6802 voice via V851S | id=%u conf=%u%%", payload[0], payload[1]);
        k1_ble_send_voice_cmd((K1_VoiceCmdID)payload[0], payload[1]);
    } else if (type == K1_FRAME_POWER_STATUS && len >= sizeof(g_power)) {
        /*电源状态（电量/充电/VBUS/故障）：更新全局，随2秒周期DEVICE_STATUS上报APP*/
        memcpy(&g_power, payload, sizeof(g_power));
    } else if (type == K1_FRAME_DELIVERY_STATE && len >= 1) {
        /*外卖状态上报：眼镜按钮驱动 → 转发BLE通知APP*/
        ESP_LOGI(TAG, "← DELIVERY_STATE | state=%u (0接单 1取餐中 2送餐中 3完成)", payload[0]);
        k1_ble_send_delivery_state(payload[0]);
    } else if (type == K1_FRAME_AUDIO_DATA && len >= 2) {
        /*音频流帧：seq(2) + 160B 8bit PCM。APP订阅AUDIO_DATA后直接转发BLE*/
        static uint16_t last_seq = 0xFFFF;
        static uint32_t frame_cnt = 0;
        static uint32_t fwd_cnt = 0;
        uint16_t seq = payload[0] | (payload[1] << 8);
        frame_cnt++;
        if (seq != (uint16_t)(last_seq + 1)) {
            ESP_LOGW(TAG, "audio frame seq jump %u -> %u (cnt=%lu)",
                     last_seq, seq, (unsigned long)frame_cnt);
        }
        last_seq = seq;

        if (k1_ble_send_audio_frame(payload, len) == ESP_OK)
            fwd_cnt++;

        if (frame_cnt % 50 == 0) {   /*每50帧(1秒)打一条*/
            ESP_LOGI(TAG, "audio | rx=%lu fwd=%lu seq=%u",
                     (unsigned long)frame_cnt, (unsigned long)fwd_cnt, seq);
        }
    } else {
        ESP_LOGI(TAG, "UART frame type=0x%02X len=%u", type, len);
    }
}

static void on_uart_rx(const uint8_t *data, size_t len)
{
    enum { S_STX, S_TYPE, S_LEN_LO, S_LEN_HI, S_PAYLOAD, S_CSUM };
    static int state = S_STX;
    static uint8_t ftype, fcs;
    static uint16_t flen, fidx;
    static uint8_t fbuf[K1_PAYLOAD_MAX];

    for (size_t i = 0; i < len; i++) {
        uint8_t b = data[i];
        switch (state) {
        case S_STX:
            if (b == K1_FRAME_STX) { fcs = b; state = S_TYPE; }
            break;
        case S_TYPE:
            ftype = b; fcs ^= b; state = S_LEN_LO;
            break;
        case S_LEN_LO:
            flen = b; fcs ^= b; state = S_LEN_HI;
            break;
        case S_LEN_HI:
            flen |= (uint16_t)b << 8; fcs ^= b;
            if (flen == 0 || flen > K1_PAYLOAD_MAX) state = S_STX;
            else { fidx = 0; state = S_PAYLOAD; }
            break;
        case S_PAYLOAD:
            fbuf[fidx++] = b; fcs ^= b;
            if (fidx >= flen) state = S_CSUM;
            break;
        case S_CSUM:
            if (b == fcs) handle_uart_frame(ftype, fbuf, flen);
            state = S_STX;
            break;
        }
    }
}

// ============================================================================
// APP → FW 接收回调
// ============================================================================

static void on_nav_data(const K1_NavDataPayload *nav)
{
    const char *action_str = "UNKNOWN";
    switch (nav->nav_action) {
    case K1_NAV_STRAIGHT:      action_str = "直行";     break;
    case K1_NAV_TURN_LEFT:     action_str = "左转";     break;
    case K1_NAV_TURN_RIGHT:    action_str = "右转";     break;
    case K1_NAV_U_TURN_LEFT:   action_str = "左掉头";   break;
    case K1_NAV_U_TURN_RIGHT:  action_str = "右掉头";   break;
    case K1_NAV_SLIGHT_LEFT:   action_str = "稍向左转"; break;
    case K1_NAV_SLIGHT_RIGHT:  action_str = "稍向右转"; break;
    case K1_NAV_ARRIVE:        action_str = "到达";     break;
    case K1_NAV_ROUNDABOUT:    action_str = "环岛";     break;
    case K1_NAV_RECALCULATING: action_str = "重新规划"; break;
    case K1_NAV_IDLE:          action_str = "空闲";     break;
    }

    ESP_LOGI(TAG, "← NAV | %s | 速度%ukm/h | 剩余%lum %us | 路名: %s",
             action_str,
             nav->speed_kmh,
             nav->remain_distance_m, nav->remain_time_s,
             nav->road_name);

    // Forward to V851S via UART (protocol frame, same format as BLE)
    k1_uart_send_frame(K1_FRAME_NAV_DATA, nav, sizeof(*nav));
}

static void on_message(const K1_MessagePayload *msg)
{
    const char *type_str = "";
    switch (msg->msg_type) {
    case K1_MSG_TYPE_CALL:   type_str = "来电";   break;
    case K1_MSG_TYPE_SMS:    type_str = "短信";   break;
    case K1_MSG_TYPE_WECHAT: type_str = "微信";   break;
    case K1_MSG_TYPE_OTHER:  type_str = "其他";   break;
    }

    if (msg->msg_type == K1_MSG_TYPE_CALL) {
        const char *state_str = "";
        switch (msg->call_state) {
        case K1_CALL_STATE_RINGING:  state_str = "响铃中"; break;
        case K1_CALL_STATE_ONGOING:  state_str = "通话中"; break;
        case K1_CALL_STATE_ENDED:    state_str = "已挂断"; break;
        case K1_CALL_STATE_MISSED:   state_str = "未接";   break;
        case K1_CALL_STATE_ANSWERED: state_str = "已接听"; break;
        }
        ESP_LOGI(TAG, "← MSG | %s %s | 来自: %s",
                 type_str, state_str, msg->sender);
    } else {
        ESP_LOGI(TAG, "← MSG | %s | 来自: %s | 摘要: %s",
                 type_str, msg->sender, msg->summary);
    }

    // Forward to V851S via UART
    k1_uart_send_frame(K1_FRAME_MESSAGE, msg, sizeof(*msg));
}

static void on_ctrl_cmd(const K1_CtrlCmdPayload *ctrl)
{
    switch (ctrl->cmd) {
    case K1_CTRL_BRIGHTNESS:
        ESP_LOGI(TAG, "← CTRL | 亮度 → %d%%", ctrl->value);
        break;
    case K1_CTRL_SCREEN_OFF:
        ESP_LOGI(TAG, "← CTRL | 息屏");
        break;
    case K1_CTRL_SCREEN_ON:
        ESP_LOGI(TAG, "← CTRL | 亮屏");
        break;
    case K1_CTRL_DND_ON:
        ESP_LOGI(TAG, "← CTRL | 免打扰 → 开");
        break;
    case K1_CTRL_DND_OFF:
        ESP_LOGI(TAG, "← CTRL | 免打扰 → 关");
        break;
    case K1_CTRL_VOLUME:
        ESP_LOGI(TAG, "← CTRL | 音量 → %d%%", ctrl->value);
        break;
    case K1_CTRL_REBOOT:
        ESP_LOGI(TAG, "← CTRL | 重启设备");
        break;
    case K1_CTRL_FACTORY_RESET:
        ESP_LOGI(TAG, "← CTRL | 恢复出厂设置");
        break;
    case 0xFF:   /*切屏内部测试命令*/
        ESP_LOGI(TAG, "← CTRL | 切屏 ID=%d", ctrl->value);
        break;
    default:
        ESP_LOGW(TAG, "← CTRL | 未知指令 0x%02X = %d", ctrl->cmd, ctrl->value);
        break;
    }

    // Forward control command to UART-connected peripheral
    k1_uart_send_frame(K1_FRAME_CONTROL_CMD, ctrl, sizeof(*ctrl));
}

static void on_health_data(const K1_HealthPayload *h)
{
    ESP_LOGI(TAG, "← HEALTH | 心率=%u 步数=%lu 卡路里=%u 血氧=%u%%",
             h->heart_rate, (unsigned long)h->steps, h->calories, h->spo2);

    /*转发给V851S显示*/
    k1_uart_send_frame(K1_FRAME_HEALTH_DATA, h, sizeof(*h));
}

static void on_delivery_order(const K1_DeliveryOrderPayload *o)
{
    ESP_LOGI(TAG, "← DELIVERY_ORDER | 号=%u 费=%u分 取%.1fkm 送%.1fkm 店=%s",
             o->pickup_no, o->fee_fen, o->take_km_x10 / 10.0, o->give_km_x10 / 10.0,
             o->shop_name);

    /*转发给V851S外卖屏显示*/
    k1_uart_send_frame(K1_FRAME_DELIVERY_ORDER, o, sizeof(*o));
}

static void on_time_sync(const K1_TimeSyncPayload *t)
{
    ESP_LOGI(TAG, "← TIME_SYNC | epoch=%lu", (unsigned long)t->epoch_s);

    /*转发给V851S校时*/
    k1_uart_send_frame(K1_FRAME_TIME_SYNC, t, sizeof(*t));
}

static void on_translate(const uint8_t *text, uint16_t len)
{
    /*payload: 中文 + '\0' + 英文*/
    int cn_len = 0;
    while (cn_len < len && text[cn_len] != 0)
        cn_len++;
    if (cn_len + 1 < len) {
        ESP_LOGI(TAG, "← TRANSLATE | 中: %.*s | EN: %.*s",
                 cn_len, (const char *)text,
                 (int)(len - cn_len - 1), (const char *)&text[cn_len + 1]);
    } else {
        ESP_LOGI(TAG, "← TRANSLATE | %.*s", (int)len, (const char *)text);
    }

    /*转发给V851S翻译屏显示*/
    k1_uart_send_frame(K1_FRAME_TRANSLATE_TEXT, text, len);
}

static void on_transcribe(const uint8_t *text, uint16_t len)
{
    /*payload: 说话人 + '\0' + 说话内容*/
    int spk_len = 0;
    while (spk_len < len && text[spk_len] != 0)
        spk_len++;
    if (spk_len + 1 < len) {
        ESP_LOGI(TAG, "← TRANSCRIBE | 说话人: %.*s | 内容: %.*s",
                 spk_len, (const char *)text,
                 (int)(len - spk_len - 1), (const char *)&text[spk_len + 1]);
    } else {
        ESP_LOGI(TAG, "← TRANSCRIBE | %.*s", (int)len, (const char *)text);
    }

    /*转发给V851S转录屏显示*/
    k1_uart_send_frame(K1_FRAME_TRANSCRIBE_TEXT, text, len);
}

static void on_teleprompt(const uint8_t *text, uint16_t len)
{
    ESP_LOGI(TAG, "← TELEPROMPT | %.*s", (int)len, (const char *)text);

    /*转发给V851S提词屏显示*/
    k1_uart_send_frame(K1_FRAME_TELEPROMPT_TEXT, text, len);
}

static void on_ai_human(const uint8_t *text, uint16_t len)
{
    ESP_LOGI(TAG, "← AI_HUMAN | %.*s", (int)len, (const char *)text);

    /*转发给V851S AI屏人声区显示*/
    k1_uart_send_frame(K1_FRAME_AI_HUMAN_TEXT, text, len);
}

static void on_ai_reply(const uint8_t *text, uint16_t len)
{
    ESP_LOGI(TAG, "← AI_REPLY | %.*s", (int)len, (const char *)text);

    /*转发给V851S AI屏回复区显示*/
    k1_uart_send_frame(K1_FRAME_AI_REPLY_TEXT, text, len);
}

static void on_heartbeat(const K1_HeartbeatPayload *hb)
{
    ESP_LOGD(TAG, "← HB ping seq=%u (pong 已自动回复)", hb->seq);
}

static void on_connection(bool connected)
{
    if (connected) {
        ESP_LOGI(TAG, "═══════════════════════════════════");
        ESP_LOGI(TAG, "  APP 已连接！开始数据通信");
        ESP_LOGI(TAG, "═══════════════════════════════════");
    } else {
        /*断连时若OTA还在接收，自动abort复位：否则重连后OTA_START会被
         *"already in state RECEIVING"忽略，整次OTA失败*/
        if (k1_ota_is_in_progress()) {
            ESP_LOGW(TAG, "BLE断开时OTA未完成，自动abort");
            k1_ota_on_abort();
        }
        ESP_LOGI(TAG, "--- APP 已断开，等待重连 ---");
    }

    /*BLE连接状态同步给V851S：byte0=连接(蓝牙界面显示用)，
     *byte1=音频订阅状态（V851S按需发音频流省功耗）*/
    uint8_t st[2] = {
        connected ? 1 : 0,
        k1_ble_audio_subscribed() ? 1 : 0,
    };
    k1_uart_send_frame(K1_FRAME_BLE_CONN_STATUS, st, sizeof(st));
}

/*APP订阅/取消订阅音频通知：立即同步给V851S（停发/恢复音频流）*/
static void on_audio_subscribe(bool subscribed)
{
    ESP_LOGI(TAG, "AUDIO subscribe: %s", subscribed ? "ON" : "OFF");
    uint8_t st[2] = {
        k1_ble_is_connected() ? 1 : 0,
        subscribed ? 1 : 0,
    };
    k1_uart_send_frame(K1_FRAME_BLE_CONN_STATUS, st, sizeof(st));
}

// ============================================================================


// ============================================================================
// FW → APP 发送 Demo
// ============================================================================

// --- 2s 定时器：上报设备状态 ---
static void status_timer_cb(void *arg)
{
    /*BLE连接+订阅状态周期同步给V851S（V851S晚启动/重启也能拿到当前状态）*/
    uint8_t conn_st[2] = {
        k1_ble_is_connected() ? 1 : 0,
        k1_ble_audio_subscribed() ? 1 : 0,
    };
    k1_uart_send_frame(K1_FRAME_BLE_CONN_STATUS, conn_st, sizeof(conn_st));


    if (!k1_ble_is_connected()) return;

    // Suspend normal status during OTA
    if (k1_ota_is_in_progress()) {
        ESP_LOGD(TAG, "status suppressed — OTA in progress (%u%%)",
                 k1_ota_progress_pct());
        return;
    }

    /*battery_pct用CW2215真实电量（0xFF=读不到时未知）；
     *charging用HL7095真实状态（V851S帧0x23上报）*/
    K1_DeviceStatusPayload status = {
        .battery_pct   = g_power.battery_pct,
        .charging      = g_power.charging,
        .mode          = k1_ota_is_in_progress() ? K1_MODE_OTA : K1_MODE_IDLE,
        .conn_state    = K1_CONN_CONNECTED,
        .uptime_s      = (uint32_t)(esp_timer_get_time() / 1000000),
    };
    k1_ble_send_device_status(&status);
    ESP_LOGI(TAG, "→ STATUS | 电量=%d%% 充电=%d 状态=%d VBUS=%d 故障=%d 运行=%us",
             status.battery_pct, status.charging, g_power.charge_state,
             g_power.vbus, g_power.fault, status.uptime_s);
}

// ============================================================================
// App main
// ============================================================================

void app_main(void)
{
    ESP_LOGI(TAG, "===== K1 BLE GATT 完整收发 Demo =====");

    // Init NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    // 注册回调
    K1_BleCallbacks cbs = {
        .on_nav_data   = on_nav_data,
        .on_message    = on_message,
        .on_ctrl_cmd   = on_ctrl_cmd,
        .on_health_data = on_health_data,
        .on_time_sync  = on_time_sync,
        .on_translate  = on_translate,
        .on_transcribe = on_transcribe,
        .on_teleprompt = on_teleprompt,
        .on_ai_human   = on_ai_human,
        .on_ai_reply   = on_ai_reply,
        .on_delivery_order = on_delivery_order,
        .on_heartbeat  = on_heartbeat,
        .on_connection = on_connection,
        .on_audio_subscribe = on_audio_subscribe,

        .on_ota_start    = k1_ota_on_start,
        .on_ota_chunk    = k1_ota_on_chunk,
        .on_ota_verify   = k1_ota_on_verify,
        .on_ota_activate = k1_ota_on_activate,
        .on_ota_abort    = k1_ota_on_abort,
    };

    // Init UART (external peripheral: voice module, etc.)
    k1_uart_init(UART_TX_PIN, UART_RX_PIN, UART_RTS_PIN, UART_CTS_PIN,
                 UART_BAUD, on_uart_rx);

    ret = k1_ble_init(&cbs);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BLE init failed: %d", ret);
        return;
    }

    /*自动light sleep：CPU空闲时进入深度休眠（BLE定时器精确唤醒）。
     *没有这个调用CONFIG_PM_ENABLE只做到tickless WFI，
     *CPU无法真正休眠（广播态实测~25mA的主因）。
     *音频流期间UART/BLE活动会自然阻止休眠，不影响吞吐*/
    esp_pm_config_t pm_cfg = {
        .max_freq_mhz = 80,     /*与CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_80一致*/
        .min_freq_mhz = 40,     /*空闲降频，C6支持40MHz*/
        .light_sleep_enable = true,
    };
    if (esp_pm_configure(&pm_cfg) != ESP_OK)
        ESP_LOGW(TAG, "PM configure failed");


    // 设备状态上报：每 2s
    const esp_timer_create_args_t status_timer_args = {
        .callback = status_timer_cb,
        .name     = "k1_status",
    };
    esp_timer_handle_t status_timer;
    esp_timer_create(&status_timer_args, &status_timer);
    esp_timer_start_periodic(status_timer, K1_STATUS_INTERVAL_S * 1000000);

    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "  Demo 运行中:");
    ESP_LOGI(TAG, "  ─ UART: TX=GPIO%d RX=GPIO%d baud=%d", UART_TX_PIN, UART_RX_PIN, UART_BAUD);
    ESP_LOGI(TAG, "  ─ 等待 APP 连接 \"%s\" ...", K1_BLE_DEVICE_NAME);
    ESP_LOGI(TAG, "  ─ 连接后:");
    ESP_LOGI(TAG, "      每 2s  → 上报设备状态");
    ESP_LOGI(TAG, "      真实语音 → AT6802 via V851S 转发");
    ESP_LOGI(TAG, "      ← 接收 APP 的导航/消息/控制/OTA指令");
    ESP_LOGI(TAG, "      ← UART RX → 日志输出");
    ESP_LOGI(TAG, "      → UART TX ← 控制指令转发");
    ESP_LOGI(TAG, "  ─ BLE OTA: 通过 OTA_CONTROL + OTA_DATA 通道升级");
    ESP_LOGI(TAG, "");
}
