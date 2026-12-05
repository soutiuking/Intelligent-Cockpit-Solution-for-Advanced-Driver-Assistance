/**
 * @file    vehicle_protocol.h
 * @brief   ESP8266 与 ESP32-S3 之间的车辆协议 V1 编解码定义。
 *
 * 数据来源：串口逐字节接收或 smart_drive 产生的业务载荷。
 * 数据去向：vp_parser_t 将合法字节流还原为 vp_frame_t；Vp_BuildFrame() 则把业务
 * 字段封装为带地址、序号和 CRC 的线缆字节。协议层只验证传输完整性，不决定车辆
 * 是否执行命令，安全条件仍由 smart_drive 状态机检查。
 */

#ifndef VEHICLE_PROTOCOL_H
#define VEHICLE_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VP_SOF1                    0xA5U
#define VP_SOF2                    0x5AU
#define VP_VERSION                 0x01U
#define VP_NODE_ESP8266            0x01U
#define VP_NODE_ESP32S3            0x02U
#define VP_NODE_BROADCAST          0xFFU
#define VP_MAX_PAYLOAD_LEN         32U
#define VP_FRAME_OVERHEAD          12U
#define VP_MAX_FRAME_LEN           (VP_FRAME_OVERHEAD + VP_MAX_PAYLOAD_LEN)

typedef enum {
    VP_TYPE_LINK_HELLO = 0x01,
    VP_TYPE_LINK_HELLO_ACK = 0x02,
    VP_TYPE_TAKEOVER_REQ = 0x03,
    VP_TYPE_TAKEOVER_RSP = 0x04,
    VP_TYPE_ASSIST_REQ = 0x05,
    VP_TYPE_ASSIST_RSP = 0x06,
    VP_TYPE_CONTROL = 0x07,
    VP_TYPE_CONTROL_ACK = 0x08,
    VP_TYPE_VEHICLE_STATUS = 0x09,
    VP_TYPE_RELEASE = 0x0A,
    VP_TYPE_RELEASE_ACK = 0x0B,
    VP_TYPE_HEARTBEAT = 0x0C,
    VP_TYPE_HEARTBEAT_ACK = 0x0D,
    VP_TYPE_EMERGENCY_STOP = 0x0E,
    VP_TYPE_ERROR = 0x0F,
    VP_TYPE_DRIVER_CONFIRM = 0x10,
    VP_TYPE_DRIVER_OVERRIDE = 0x11,
    VP_TYPE_CONTROL_READY = 0x12, /* S3 local confirmation completed */
    VP_TYPE_CONTROL_CANCEL = 0x13, /* Pending confirmation expired/cancelled */
    VP_TYPE_MANUAL_REQ = 0x14,     /* ESP8266 requests return to manual */
    VP_TYPE_MANUAL_ACK = 0x15,
    VP_TYPE_ORIGIN_SET_REQ = 0x16, /* ESP8266 requests stored-origin setup */
    VP_TYPE_ORIGIN_SET_RSP = 0x17, /* ESP32-S3 reports confirmation/result */
    VP_TYPE_STEERING_RANGE_REQ = 0x18, /* ESP8266 requests 1440/720 range */
    VP_TYPE_STEERING_RANGE_RSP = 0x19, /* ESP32-S3 reports active range/result */
} vp_message_type_t;

typedef enum {
    VP_ORIGIN_SET_OK = 0x00,
    VP_ORIGIN_SET_WAIT_LOCAL = 0x01,
    VP_ORIGIN_SET_REJECT_MODE = 0x02,
    VP_ORIGIN_SET_REJECT_MOVING = 0x03,
    VP_ORIGIN_SET_CONFIRM_TIMEOUT = 0x04,
    VP_ORIGIN_SET_MOTOR_NO_REPLY = 0x05,
    VP_ORIGIN_SET_MOTOR_REJECTED = 0x06,
    VP_ORIGIN_SET_MOTOR_TX_FAILED = 0x07,
    VP_ORIGIN_SET_ZERO_SYNC_FAILED = 0x08,
    VP_ORIGIN_SET_BUSY = 0x09,
    VP_ORIGIN_SET_BAD_REQUEST = 0x0A,
} vp_origin_set_result_t;

typedef enum {
    VP_STEERING_RANGE_NORMAL = 0x00,
    VP_STEERING_RANGE_DEMO = 0x01,
} vp_steering_range_mode_t;

typedef enum {
    VP_STEERING_RANGE_OK = 0x00,
    VP_STEERING_RANGE_REJECT_MODE = 0x01,
    VP_STEERING_RANGE_REJECT_MOVING = 0x02,
    VP_STEERING_RANGE_REJECT_NOT_CENTERED = 0x03,
    VP_STEERING_RANGE_BAD_REQUEST = 0x04,
    VP_STEERING_RANGE_BUSY = 0x05,
} vp_steering_range_result_t;

typedef enum {
    VP_GEAR_NEUTRAL = 0x00,
    VP_GEAR_REVERSE = 0x01,
    VP_GEAR_DRIVE = 0x02,
} vp_gear_t;

typedef enum {
    VP_MODE_MANUAL = 0x01,
    VP_MODE_ASSIST = 0x02,
    VP_MODE_AUTO_RESERVED = 0x03,
} vp_control_mode_t;

typedef enum {
    VP_OWNER_NONE = 0x00,
    VP_OWNER_ESP8266 = 0x01,
    VP_OWNER_ESP32S3 = 0x02,
} vp_control_owner_t;

typedef enum {
    VP_RUN_IDLE = 0x00,
    VP_RUN_MANUAL = 0x01,
    VP_RUN_ASSIST = 0x02,
    VP_RUN_AUTO = 0x03,
    VP_RUN_ESTOP = 0x04,
    VP_RUN_FAULT = 0x05,
} vp_run_state_t;

typedef enum {
    VP_TAKEOVER_REJECT = 0x00,
    VP_TAKEOVER_ALLOW_NOW = 0x01,
    VP_TAKEOVER_WAIT_SAFE = 0x02,
    VP_TAKEOVER_ALREADY_8266 = 0x03,
    VP_TAKEOVER_REQUIRE_RESET = 0x04,
    VP_TAKEOVER_WAIT_DRIVER = 0x05,
} vp_takeover_result_t;

/* V1 fills document tables that name values but do not assign numbers. */
typedef enum {
    VP_ASSIST_REJECT = 0x00,
    VP_ASSIST_ACCEPT = 0x01,
    VP_ASSIST_WAIT_SAFE = 0x02,
} vp_assist_result_t;

typedef enum {
    VP_ACK_RECEIVED = 0x00,
    VP_ACK_EXECUTED = 0x01,
    VP_ACK_PARTIAL = 0x02,
    VP_ACK_MODE_REJECT = 0x03,
    VP_ACK_LIMIT_REJECT = 0x04,
    VP_ACK_FAULT_REJECT = 0x05,
    VP_ACK_STALE_SEQ = 0x06,
    VP_ACK_DATA_ERROR = 0x07,
} vp_control_ack_result_t;

typedef struct {
    uint8_t type;    /**< 消息类型，决定 payload 的字段布局。 */
    uint8_t src;     /**< 帧来源节点，用于拒绝伪造或串线数据。 */
    uint8_t dst;     /**< 目标节点，可为单播节点或广播地址。 */
    uint16_t seq;    /**< 发送方递增序号，用于去重及识别旧控制命令。 */
    uint16_t len;    /**< payload 的实际字节数，解析业务字段前必须校验。 */
    uint8_t payload[VP_MAX_PAYLOAD_LEN]; /**< 已通过 CRC 校验的业务数据。 */
} vp_frame_t;

/**
 * @brief 流式接收状态。
 * buffer/index 由 Vp_ParserPush() 随 UART 字节推进；expected_len 在读到长度字段后
 * 生成，用于判断完整帧边界。解析成功后内容复制到 vp_frame_t 并重新搜寻帧头。
 */
typedef struct {
    uint8_t buffer[VP_MAX_FRAME_LEN];
    uint16_t index;
    uint16_t expected_len;
} vp_parser_t;

uint16_t Vp_Crc16CcittFalse(const uint8_t *data, size_t length);
size_t Vp_BuildFrame(uint8_t type,
                     uint8_t src,
                     uint8_t dst,
                     uint16_t seq,
                     const uint8_t *payload,
                     uint16_t payload_len,
                     uint8_t out_frame[VP_MAX_FRAME_LEN]);

void Vp_ParserInit(vp_parser_t *parser);
bool Vp_ParserPush(vp_parser_t *parser, uint8_t byte, vp_frame_t *out_frame);

uint16_t Vp_ReadU16Le(const uint8_t *data);
int16_t Vp_ReadI16Le(const uint8_t *data);
void Vp_WriteU16Le(uint8_t *data, uint16_t value);
void Vp_WriteI16Le(uint8_t *data, int16_t value);
bool Vp_SeqIsNewer(uint16_t candidate, uint16_t reference);

#ifdef __cplusplus
}
#endif

#endif /* VEHICLE_PROTOCOL_H */
