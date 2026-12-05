#include "intent_protocol.h"
#include <string.h>

uint16_t intent_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFF;
    while (length--) {
        crc ^= (uint16_t)(*data++) << 8;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

void intent_build(ctrl_intent_frame_t *frame, uint16_t sequence,
                  uint16_t session, uint8_t flags, uint8_t gear,
                  uint8_t speed, int8_t angle, uint16_t uptime_10ms)
{
    memset(frame, 0, sizeof(*frame));
    frame->magic = CTRL_LINK_MAGIC;
    frame->version = CTRL_LINK_VERSION;
    frame->type = CTRL_LINK_TYPE_INTENT;
    frame->sequence = sequence;
    frame->session = session;
    frame->flags = (uint8_t)(flags | CTRL_INTENT_VALID);
    frame->gear = gear;
    frame->speed = speed;
    frame->angle = - angle;
    frame->uptime_10ms = uptime_10ms;
    frame->crc = intent_crc16((const uint8_t *)frame, offsetof(ctrl_intent_frame_t, crc));
}

uint8_t intent_verify_status(const ctrl_status_frame_t *frame)
{
    return frame && frame->magic == CTRL_LINK_MAGIC &&
           frame->version == CTRL_LINK_VERSION &&
           frame->type == CTRL_LINK_TYPE_STATUS &&
           frame->crc == intent_crc16((const uint8_t *)frame,
                                      offsetof(ctrl_status_frame_t, crc));
}

uint8_t intent_seq_newer(uint16_t candidate, uint16_t reference)
{
    return (int16_t)(candidate - reference) > 0;
}
