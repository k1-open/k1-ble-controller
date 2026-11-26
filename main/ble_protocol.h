/**
 * K1 BLE Communication Protocol Definition
 *
 * Target: K1 BLE controller build configuration
 * Scope: Firmware <-> APP (Android 10+ / iOS 13+)
 */

#ifndef K1_BLE_PROTOCOL_H
#define K1_BLE_PROTOCOL_H

#include <stdint.h>

// ============================================================================
// 1. BLE Service & Characteristic UUIDs (128-bit custom)
//    Base: 0000xxxx-0000-1000-8000-00805F9B34FB
//    Note: NimBLE uses little-endian byte order.
// ============================================================================

// Raw LE bytes for NimBLE ble_uuid128_t init
#define K1_UUID_SVC_LE \
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, \
    0x00, 0x10, 0x00, 0x00, 0x01, 0x00, 0x53, 0x4D

#define K1_UUID_CHR_CMD_NOTIFY_LE \
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, \
    0x00, 0x10, 0x00, 0x00, 0x02, 0x00, 0x53, 0x4D

#define K1_UUID_CHR_DATA_WRITE_LE \
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, \
    0x00, 0x10, 0x00, 0x00, 0x03, 0x00, 0x53, 0x4D

#define K1_UUID_CHR_DEVICE_INFO_LE \
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, \
    0x00, 0x10, 0x00, 0x00, 0x04, 0x00, 0x53, 0x4D

#define K1_UUID_CHR_OTA_CONTROL_LE \
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, \
    0x00, 0x10, 0x00, 0x00, 0x05, 0x00, 0x53, 0x4D

#define K1_UUID_CHR_OTA_DATA_LE \
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, \
    0x00, 0x10, 0x00, 0x00, 0x06, 0x00, 0x53, 0x4D

#define K1_UUID_CHR_AUDIO_DATA_LE \
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, \
    0x00, 0x10, 0x00, 0x00, 0x07, 0x00, 0x53, 0x4D

// Human-readable UUID strings for documentation
#define K1_SERVICE_UUID           "4D530001-0000-1000-8000-00805F9B34FB"
#define K1_CHAR_CMD_NOTIFY_UUID   "4D530002-0000-1000-8000-00805F9B34FB"
#define K1_CHAR_DATA_WRITE_UUID   "4D530003-0000-1000-8000-00805F9B34FB"
#define K1_CHAR_DEVICE_INFO_UUID  "4D530004-0000-1000-8000-00805F9B34FB"
#define K1_CHAR_OTA_CONTROL_UUID  "4D530005-0000-1000-8000-00805F9B34FB"
#define K1_CHAR_OTA_DATA_UUID     "4D530006-0000-1000-8000-00805F9B34FB"
#define K1_CHAR_AUDIO_DATA_UUID   "4D530007-0000-1000-8000-00805F9B34FB"

// ============================================================================
// 2. General Frame Structure
// ============================================================================

/*
 *  | Byte 0   | Byte 1   | Byte 2-3  | Byte 4..N-1 | Byte N    |
 *  |----------|----------|-----------|-------------|-----------|
 *  | STX 0xAA | FrameType| PayloadLen| Payload     | Checksum  |
 *  |          |          | (LE u16)  | (variable)  | (XOR)     |
 *
 *  Max payload per framed BLE notification/write: 239 bytes
 *  Frame overhead is 5 bytes, so total GATT payload is 244 bytes.
 */

#define K1_FRAME_STX            0xAA
#define K1_FRAME_HEADER_SIZE    4    // STX(1) + FrameType(1) + PayloadLen(2)
#define K1_FRAME_FOOTER_SIZE    1    // Checksum(1)
#define K1_FRAME_OVERHEAD       (K1_FRAME_HEADER_SIZE + K1_FRAME_FOOTER_SIZE)
#define K1_PAYLOAD_MAX          239

// ============================================================================
// 3. Frame Types
// ============================================================================

typedef enum {
    // FW -> APP via CMD_NOTIFY characteristic
    K1_FRAME_VOICE_CMD     = 0x01,
    K1_FRAME_DEVICE_STATUS = 0x02,
    K1_FRAME_ACK           = 0x03,

    // APP -> FW via DATA_WRITE characteristic
    K1_FRAME_NAV_DATA      = 0x10,
    K1_FRAME_MESSAGE       = 0x11,
    K1_FRAME_CONTROL_CMD   = 0x12,
    K1_FRAME_HEALTH_DATA   = 0x13,
    K1_FRAME_TIME_SYNC     = 0x14,
    K1_FRAME_TRANSLATE_TEXT = 0x15,
    K1_FRAME_AI_HUMAN_TEXT  = 0x16,   // 人声识别文字 (UTF-8)
    K1_FRAME_AI_REPLY_TEXT  = 0x17,   // AI回复文字 (UTF-8)
    K1_FRAME_DELIVERY_ORDER = 0x18,   // 外卖订单 (234B 固定结构)
    K1_FRAME_DELIVERY_STATE = 0x19,   // 外卖状态上报 (1B: 0接单 1取餐中 2送餐中 3订单完成)
    K1_FRAME_TRANSCRIBE_TEXT = 0x1A,  // 转录结果 (说话人 + '\0' + 说话内容, UTF-8)
    K1_FRAME_TELEPROMPT_TEXT = 0x1B,  // 提词器文字 (UTF-8)

    // Bidirectional heartbeat
    K1_FRAME_HEARTBEAT     = 0x20,

    // V851S -> FW via UART: 语音指令 (payload: keyword_id u8 + confidence u8)
    K1_FRAME_UART_VOICE_CMD = 0x21,

    // FW -> V851S via UART: BLE连接状态 (payload: connected u8, 1=已连接)
    K1_FRAME_BLE_CONN_STATUS = 0x22,

    // V851S -> FW via UART: 电源状态
    // (battery_pct电量百分比 / charging充电状态 / vbus / fault)
    K1_FRAME_POWER_STATUS   = 0x23,

    // V851S -> FW via UART: 音频流 (payload: seq u16 LE + 160B u-law, 20ms/帧)
    K1_FRAME_AUDIO_DATA    = 0x40,

    // OTA via OTA_CONTROL / OTA_DATA characteristics
    K1_FRAME_OTA_START     = 0x30,
    K1_FRAME_OTA_CHUNK     = 0x31,
    K1_FRAME_OTA_VERIFY    = 0x32,
    K1_FRAME_OTA_ACTIVATE  = 0x33,
    K1_FRAME_OTA_ABORT     = 0x34,
} K1_FrameType;

// ============================================================================
// 4. Voice Command IDs (FW -> APP)
// ============================================================================

typedef enum {
    K1_VOICE_ANSWER_CALL     = 0x01,   // 接听电话
    K1_VOICE_HANGUP_CALL     = 0x02,   // 挂断电话
    K1_VOICE_OPEN_NAVI       = 0x03,   // 打开导航
    K1_VOICE_CLOSE_NAVI      = 0x04,   // 关闭导航
    K1_VOICE_PAUSE_PLAY      = 0x05,   // 暂停播放
    K1_VOICE_RESUME_PLAY     = 0x06,   // 继续播放
    K1_VOICE_OPEN_TRANS      = 0x07,   // 打开转录
    K1_VOICE_CLOSE_TRANS     = 0x08,   // 关闭转录
    K1_VOICE_OPEN_TRANSLATE  = 0x09,   // 打开翻译
    K1_VOICE_CLOSE_TRANSLATE = 0x0A,   // 关闭翻译
    K1_VOICE_HI_DIRI         = 0x0B,   // Hi,Diri 唤醒词
    K1_VOICE_OPEN_NOTIFY     = 0x0C,   // 打开通知
    K1_VOICE_CLEAR_NOTIFY    = 0x0D,   // 清除通知
    K1_VOICE_OPEN_DELIVERY   = 0x0E,   // 打开配送
    K1_VOICE_END_DELIVERY    = 0x0F,   // 结束配送
} K1_VoiceCmdID;

typedef struct __attribute__((packed)) {
    uint8_t  cmd_id;
    uint8_t  confidence;
    uint32_t timestamp_ms;
} K1_VoiceCmdPayload;

// ============================================================================
// 5. Device Status (FW -> APP)
// ============================================================================

typedef enum {
    K1_MODE_IDLE = 0x00,
    K1_MODE_NAV  = 0x01,
    K1_MODE_CALL = 0x02,
    K1_MODE_DND  = 0x03,
    K1_MODE_OTA  = 0x04,
} K1_DeviceMode;

typedef enum {
    K1_CONN_CONNECTED    = 0x00,
    K1_CONN_DISCONNECTED = 0x01,
    K1_CONN_RECONNECTING = 0x02,
} K1_ConnState;

typedef struct __attribute__((packed)) {
    uint8_t  battery_pct;     // offset 0
    uint8_t  charging;        // offset 1, 0=discharging 1=charging
    uint8_t  mode;            // offset 2, K1_DeviceMode
    uint8_t  conn_state;      // offset 3, K1_ConnState
    uint32_t uptime_s;        // offset 4, LE u32
} K1_DeviceStatusPayload;

// ============================================================================
// 6. ACK / NACK (FW -> APP)
// ============================================================================

typedef enum {
    K1_ACK_OK       = 0x00,
    K1_NACK_CRC     = 0x01,
    K1_NACK_BUSY    = 0x02,
    K1_NACK_INVALID = 0x03,
    K1_NACK_FULL    = 0x04,
} K1_AckCode;

typedef struct __attribute__((packed)) {
    uint8_t  ack_code;
    uint8_t  ack_frame_type;
} K1_AckPayload;

// 电源状态（V851S -> FW -> 填充DEVICE_STATUS）
typedef struct __attribute__((packed)) {
    uint8_t battery_pct;    // 电量百分比（CW2215电量计），0xFF=未知
    uint8_t charging;       // 0=未充电 1=充电中
    uint8_t charge_state;   // 0=无 1=预充 2=快充 3=充满
    uint8_t vbus;           // 0=无输入 1=VBUS插入
    uint8_t fault;          // 0=正常 1=故障
} K1_PowerStatusPayload;

// ============================================================================
// 6.1 外卖订单 (APP -> FW)
// ============================================================================

typedef struct __attribute__((packed)) {
    uint16_t pickup_no;         // 取餐号
    uint16_t fee_fen;           // 配送费，单位分
    uint16_t take_km_x10;       // 取餐距离，0.1km 单位
    uint16_t give_km_x10;       // 送餐距离，0.1km 单位
    char     shop_name[32];     // 店铺名，UTF-8，\0 补齐
    char     pickup_addr[64];   // 取餐地址，UTF-8，\0 补齐
    char     deliver_addr[64];  // 送餐地址，UTF-8，\0 补齐
    char     phone[16];         // 商家电话（取餐中显示），UTF-8，\0 补齐
    char     customer_phone[16];// 客户电话（送餐中显示），UTF-8，\0 补齐
    char     customer_name[32]; // 客户名字（送餐中显示），UTF-8，\0 补齐
    uint16_t remain_time_min;   // 剩余送达时间（送餐中显示），分钟
} K1_DeliveryOrderPayload;      // 234 字节

// ============================================================================
// 7. Navigation Data (APP -> FW)
// ============================================================================

typedef enum {
    K1_NAV_STRAIGHT      = 0x00,
    K1_NAV_TURN_LEFT     = 0x01,
    K1_NAV_TURN_RIGHT    = 0x02,
    K1_NAV_U_TURN_LEFT   = 0x03,
    K1_NAV_U_TURN_RIGHT  = 0x04,
    K1_NAV_SLIGHT_LEFT   = 0x05,
    K1_NAV_SLIGHT_RIGHT  = 0x06,
    K1_NAV_ARRIVE        = 0x07,
    K1_NAV_ROUNDABOUT    = 0x08,
    K1_NAV_RECALCULATING = 0xFE,
    K1_NAV_IDLE          = 0xFF,
} K1_NavAction;

typedef struct __attribute__((packed)) {
    uint8_t  nav_action;
    uint8_t  speed_kmh;          // 当前速度 km/h
    uint32_t remain_distance_m;  // 剩余距离 米
    uint16_t remain_time_s;      // 剩余时间 秒（ETA由眼镜本地时间+此值计算）
    uint16_t next_dist_m;        // 下个转弯距离 米
    char     road_name[64];      // 当前道路
} K1_NavDataPayload;

// ============================================================================
// 8. Message Notification (APP -> FW)
// ============================================================================

typedef enum {
    K1_MSG_TYPE_CALL   = 0x00,
    K1_MSG_TYPE_SMS    = 0x01,
    K1_MSG_TYPE_WECHAT = 0x02,
    K1_MSG_TYPE_OTHER  = 0xFF,
} K1_MsgType;

typedef enum {
    K1_CALL_STATE_RINGING  = 0x00,
    K1_CALL_STATE_ONGOING  = 0x01,
    K1_CALL_STATE_ENDED    = 0x02,
    K1_CALL_STATE_MISSED   = 0x03,
    K1_CALL_STATE_ANSWERED = 0x04,
} K1_CallState;

typedef struct __attribute__((packed)) {
    uint8_t  msg_type;
    uint8_t  call_state;
    char     sender[32];
    char     summary[128];
} K1_MessagePayload;

// ============================================================================
// 9. Control Command (APP -> FW)
// ============================================================================

typedef enum {
    K1_CTRL_BRIGHTNESS    = 0x01,
    K1_CTRL_SCREEN_OFF    = 0x02,
    K1_CTRL_SCREEN_ON     = 0x03,
    K1_CTRL_DND_ON        = 0x04,
    K1_CTRL_DND_OFF       = 0x05,
    K1_CTRL_VOLUME        = 0x06,
    K1_CTRL_REBOOT        = 0x07,
    K1_CTRL_FACTORY_RESET = 0x08,
} K1_CtrlCmd;

typedef struct __attribute__((packed)) {
    uint8_t  cmd;
    uint8_t  value;
    uint8_t  reserved[2];
} K1_CtrlCmdPayload;

// ============================================================================
// 9.5 健康数据 (APP -> FW -> V851S 显示)
// ============================================================================

typedef struct __attribute__((packed)) {
    uint8_t  heart_rate;   // 心率 bpm
    uint32_t steps;        // 步数 (LE)
    uint16_t calories;     // 卡路里 kcal (LE)
    uint8_t  spo2;         // 血氧 %
} K1_HealthPayload;

/*时间同步 (APP -> FW -> V851S 校时)：epoch秒 (LE u32)*/
typedef struct __attribute__((packed)) {
    uint32_t epoch_s;
} K1_TimeSyncPayload;

// ============================================================================
// 10. Heartbeat (Bidirectional)
// ============================================================================

typedef struct __attribute__((packed)) {
    uint8_t  is_pong;  // 0=ping, 1=pong
    uint16_t seq;
} K1_HeartbeatPayload;

// ============================================================================
// 11. OTA Protocol (APP -> FW)
// ============================================================================

#define K1_OTA_CHUNK_SIZE   244
#define K1_OTA_PARTITION_A  0x00
#define K1_OTA_PARTITION_B  0x01

typedef struct __attribute__((packed)) {
    uint32_t image_size;
    uint32_t image_crc32;
    uint16_t chunk_count;
    uint8_t  target_partition;
    char     fw_version[16];
} K1_OtaStartPayload;

typedef struct __attribute__((packed)) {
    uint16_t chunk_seq;
    uint16_t chunk_size;
    uint8_t  data[K1_OTA_CHUNK_SIZE];
} K1_OtaChunkPayload;

typedef struct __attribute__((packed)) {
    uint8_t  target_partition;
    uint32_t expected_crc32;
} K1_OtaVerifyPayload;

typedef struct __attribute__((packed)) {
    uint8_t  target_partition;
    uint8_t  delay_s;
} K1_OtaActivatePayload;

// ============================================================================
// 12. Connection Parameters
// ============================================================================

#define K1_BLE_DEVICE_NAME      "K1"
#define K1_BLE_MFG_DATA         0x01, 0x02  // placeholder

// Advertising intervals (units of 0.625ms)
#define K1_ADV_INTERVAL_FAST    48     // 30ms  — first 30s after boot
#define K1_ADV_INTERVAL_SLOW    1600   // 1000ms — after bond established

// Connection intervals (units of 1.25ms)
#define K1_CONN_INTERVAL_MIN    12     // 15ms
#define K1_CONN_INTERVAL_MAX    24     // 30ms
#define K1_CONN_LATENCY         0      // no slave latency (voice UI responsive)
#define K1_CONN_TIMEOUT         400    // 4s supervision timeout (10ms units)

// Protocol timing
#define K1_HEARTBEAT_INTERVAL_S  3
#define K1_HEARTBEAT_TIMEOUT_S   10
#define K1_APP_RETRY_COUNT       3
#define K1_APP_RETRY_TIMEOUT_MS  1000
#define K1_STATUS_INTERVAL_S     2
#define K1_VOICE_CMD_LATENCY_MS  500
#define K1_NAV_MSG_LATENCY_MS    200

#endif // K1_BLE_PROTOCOL_H
