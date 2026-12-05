#ifndef INTENT_PROTOCOL_H
#define INTENT_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define CTRL_LINK_MAGIC       0xB67DU
#define CTRL_LINK_VERSION     0x01U
#define CTRL_LINK_TYPE_INTENT 0x21U
#define CTRL_LINK_TYPE_STATUS 0x22U

enum {
    CTRL_INTENT_REQUEST = 0x01,
    CTRL_INTENT_RELEASE = 0x02,
    CTRL_INTENT_ESTOP   = 0x04,
    CTRL_INTENT_VALID   = 0x80
};

enum {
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

enum {
    CTRL_STATUS_BOUND        = 0x01,
    CTRL_STATUS_WHEEL_ONLINE = 0x02,
    CTRL_STATUS_ENABLED      = 0x04,
    CTRL_STATUS_ESTOP        = 0x08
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

_Static_assert(sizeof(ctrl_intent_frame_t) == 18, "intent frame size changed");
_Static_assert(sizeof(ctrl_status_frame_t) == 19, "status frame size changed");

uint16_t intent_crc16(const uint8_t *data, size_t length);
void intent_build(ctrl_intent_frame_t *frame, uint16_t sequence,
                  uint16_t session, uint8_t flags, uint8_t gear,
                  uint8_t speed, int8_t angle, uint16_t uptime_10ms);
uint8_t intent_verify_status(const ctrl_status_frame_t *frame);
uint8_t intent_seq_newer(uint16_t candidate, uint16_t reference);

#endif
