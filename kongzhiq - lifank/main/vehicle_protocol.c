/**
 * @file    vehicle_protocol.c
 * @brief   车辆协议 V1 的组帧、CRC 校验与流式解析实现。
 *
 * UART 可能一次返回半帧、多帧或噪声字节，Vp_ParserPush() 因而按单字节推进状态，
 * 而不是假设一次 read 就是一帧。合法帧输出给智能驾驶状态机；CRC/长度/帧头错误
 * 在本层丢弃，防止损坏载荷进入电机控制路径。
 */

#include "vehicle_protocol.h"

#include <string.h>

uint16_t Vp_Crc16CcittFalse(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;

    for (size_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }

    return crc;
}

uint16_t Vp_ReadU16Le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

int16_t Vp_ReadI16Le(const uint8_t *data)
{
    return (int16_t)Vp_ReadU16Le(data);
}

void Vp_WriteU16Le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

void Vp_WriteI16Le(uint8_t *data, int16_t value)
{
    Vp_WriteU16Le(data, (uint16_t)value);
}

bool Vp_SeqIsNewer(uint16_t candidate, uint16_t reference)
{
    return (int16_t)(candidate - reference) > 0;
}

size_t Vp_BuildFrame(uint8_t type,
                     uint8_t src,
                     uint8_t dst,
                     uint16_t seq,
                     const uint8_t *payload,
                     uint16_t payload_len,
                     uint8_t out_frame[VP_MAX_FRAME_LEN])
{
    if (out_frame == NULL || payload_len > VP_MAX_PAYLOAD_LEN ||
        (payload_len > 0U && payload == NULL)) {
        return 0U;
    }

    out_frame[0] = VP_SOF1;
    out_frame[1] = VP_SOF2;
    out_frame[2] = VP_VERSION;
    out_frame[3] = type;
    out_frame[4] = src;
    out_frame[5] = dst;
    Vp_WriteU16Le(&out_frame[6], seq);
    Vp_WriteU16Le(&out_frame[8], payload_len);

    if (payload_len > 0U) {
        memcpy(&out_frame[10], payload, payload_len);
    }

    uint16_t crc = Vp_Crc16CcittFalse(&out_frame[2], 8U + payload_len);
    Vp_WriteU16Le(&out_frame[10U + payload_len], crc);
    return (size_t)VP_FRAME_OVERHEAD + payload_len;
}

void Vp_ParserInit(vp_parser_t *parser)
{
    if (parser != NULL) {
        memset(parser, 0, sizeof(*parser));
    }
}

static void parser_restart(vp_parser_t *parser, uint8_t current_byte)
{
    parser->index = 0U;
    parser->expected_len = 0U;
    if (current_byte == VP_SOF1) {
        parser->buffer[0] = current_byte;
        parser->index = 1U;
    }
}

bool Vp_ParserPush(vp_parser_t *parser, uint8_t byte, vp_frame_t *out_frame)
{
    if (parser == NULL || out_frame == NULL) {
        return false;
    }

    if (parser->index == 0U) {
        if (byte == VP_SOF1) {
            parser->buffer[parser->index++] = byte;
        }
        return false;
    }

    if (parser->index == 1U) {
        if (byte == VP_SOF2) {
            parser->buffer[parser->index++] = byte;
        } else {
            parser_restart(parser, byte);
        }
        return false;
    }

    if (parser->index >= VP_MAX_FRAME_LEN) {
        parser_restart(parser, byte);
        return false;
    }

    parser->buffer[parser->index++] = byte;

    if (parser->index == 10U) {
        uint16_t payload_len = Vp_ReadU16Le(&parser->buffer[8]);
        if (payload_len > VP_MAX_PAYLOAD_LEN) {
            parser_restart(parser, byte);
            return false;
        }
        parser->expected_len = (uint16_t)(VP_FRAME_OVERHEAD + payload_len);
    }

    if (parser->expected_len == 0U || parser->index < parser->expected_len) {
        return false;
    }

    uint16_t payload_len = Vp_ReadU16Le(&parser->buffer[8]);
    uint16_t received_crc = Vp_ReadU16Le(&parser->buffer[10U + payload_len]);
    uint16_t calculated_crc = Vp_Crc16CcittFalse(&parser->buffer[2], 8U + payload_len);

    bool valid = parser->buffer[2] == VP_VERSION && received_crc == calculated_crc;
    if (valid) {
        out_frame->type = parser->buffer[3];
        out_frame->src = parser->buffer[4];
        out_frame->dst = parser->buffer[5];
        out_frame->seq = Vp_ReadU16Le(&parser->buffer[6]);
        out_frame->len = payload_len;
        if (payload_len > 0U) {
            memcpy(out_frame->payload, &parser->buffer[10], payload_len);
        }
    }

    parser_restart(parser, byte);
    return valid;
}
