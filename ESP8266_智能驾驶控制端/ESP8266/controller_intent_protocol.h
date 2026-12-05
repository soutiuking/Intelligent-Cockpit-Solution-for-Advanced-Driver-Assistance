#ifndef CONTROLLER_INTENT_PROTOCOL_H
#define CONTROLLER_INTENT_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

/* Controller <-> ESP8266 transport. This is deliberately NOT the UART CONTROL protocol. */
#define CTRL_LINK_MAGIC       0xB67DU
#define CTRL_LINK_VERSION     0x01U
#define CTRL_LINK_TYPE_INTENT 0x21U
#define CTRL_LINK_TYPE_STATUS 0x22U

enum CtrlIntentFlags : uint8_t {
  CTRL_INTENT_REQUEST = 0x01,
  CTRL_INTENT_RELEASE = 0x02,
  CTRL_INTENT_ESTOP   = 0x04,
  CTRL_INTENT_VALID   = 0x80
};

enum CtrlSource : uint8_t {
  CTRL_SOURCE_FIXED_DEMO = 0,
  CTRL_SOURCE_EXTERNAL   = 1
};

enum CtrlRemoteState : uint8_t {
  CTRL_REMOTE_NOT_SELECTED = 0,
  CTRL_REMOTE_IDLE         = 1,
  CTRL_REMOTE_WAIT_WEB     = 2,
  CTRL_REMOTE_WAIT_LOCAL   = 3,
  CTRL_REMOTE_WAIT_READY   = 4,
  CTRL_REMOTE_STARTING     = 5,
  CTRL_REMOTE_ACTIVE       = 6,
  CTRL_REMOTE_RELEASED     = 7,
  CTRL_REMOTE_ESTOP        = 8,
  CTRL_REMOTE_REJECTED     = 9,
  CTRL_REMOTE_TIMEOUT      = 10
};

enum CtrlStatusFlags : uint8_t {
  CTRL_STATUS_BOUND        = 0x01,
  CTRL_STATUS_WHEEL_ONLINE = 0x02,
  CTRL_STATUS_ENABLED      = 0x04,
  CTRL_STATUS_ESTOP        = 0x08
};

enum CtrlStatusReason : uint8_t {
  CTRL_REASON_NONE          = 0,
  CTRL_REASON_NOT_SELECTED  = 1,
  CTRL_REASON_INPUT_TIMEOUT = 2,
  CTRL_REASON_BAD_RANGE     = 3,
  CTRL_REASON_STALE_SEQ     = 4,
  CTRL_REASON_WHEEL_OFFLINE = 5,
  CTRL_REASON_SOURCE_CHANGE = 6,
  CTRL_REASON_USER_RELEASE  = 7
};

#pragma pack(push, 1)
typedef struct {
  uint16_t magic;
  uint8_t version;
  uint8_t type;
  uint16_t sequence;
  uint16_t session;
  uint8_t flags;
  uint8_t gear;
  uint8_t speed;
  int8_t angle;
  uint16_t uptime_10ms;
  uint16_t reserved;
  uint16_t crc;
} ctrl_intent_frame_t;

typedef struct {
  uint16_t magic;
  uint8_t version;
  uint8_t type;
  uint16_t sequence;
  uint16_t echo_intent_sequence;
  uint16_t echo_session;
  uint8_t state;
  uint8_t source;
  uint8_t flags;
  uint8_t reason;
  uint8_t actual_speed;
  uint8_t actual_gear;
  int8_t actual_angle;
  uint16_t crc;
} ctrl_status_frame_t;
#pragma pack(pop)

static_assert(sizeof(ctrl_intent_frame_t) == 18, "intent frame size changed");
static_assert(sizeof(ctrl_status_frame_t) == 19, "status frame size changed");

static inline uint16_t ctrl_link_crc16(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFF;
  while (length--) {
    crc ^= (uint16_t)(*data++) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static inline bool ctrl_link_intent_valid(const ctrl_intent_frame_t *frame) {
  return frame && frame->magic == CTRL_LINK_MAGIC &&
         frame->version == CTRL_LINK_VERSION && frame->type == CTRL_LINK_TYPE_INTENT &&
         frame->crc == ctrl_link_crc16((const uint8_t *)frame, offsetof(ctrl_intent_frame_t, crc));
}

static inline bool ctrl_link_status_valid(const ctrl_status_frame_t *frame) {
  return frame && frame->magic == CTRL_LINK_MAGIC &&
         frame->version == CTRL_LINK_VERSION && frame->type == CTRL_LINK_TYPE_STATUS &&
         frame->crc == ctrl_link_crc16((const uint8_t *)frame, offsetof(ctrl_status_frame_t, crc));
}

#endif
