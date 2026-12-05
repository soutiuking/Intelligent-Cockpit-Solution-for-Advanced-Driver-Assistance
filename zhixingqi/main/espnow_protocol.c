/**
 * @file    espnow_protocol.c
 * @brief   ESP-NOW 通信协议实现
 */

#include "espnow_protocol.h"

uint8_t espnow_calc_checksum(const espnow_pkt_t *pkt)
{
    const uint8_t *p = (const uint8_t *)pkt;
    uint8_t xor_val = 0;
    for (int i = 0; i < (int)(PKT_LEN - 1); i++) {
        xor_val ^= p[i];
    }
    return xor_val;
}

void espnow_build_pkt(espnow_pkt_t *pkt, uint8_t type, uint8_t seq, float d1, float d2)
{
    pkt->head1 = PKT_HEAD1;
    pkt->head2 = PKT_HEAD2;
    pkt->type  = type;
    pkt->seq   = seq;
    pkt->data1 = d1;
    pkt->data2 = d2;
    pkt->checksum = espnow_calc_checksum(pkt);
}

uint8_t espnow_verify_pkt(const espnow_pkt_t *pkt)
{
    if (pkt->head1 != PKT_HEAD1 || pkt->head2 != PKT_HEAD2) return 0;
    if (pkt->checksum != espnow_calc_checksum(pkt)) return 0;
    return 1;
}

uint8_t seq_is_newer(uint8_t new_seq, uint8_t old_seq)
{
    return (int8_t)(new_seq - old_seq) > 0;
}
