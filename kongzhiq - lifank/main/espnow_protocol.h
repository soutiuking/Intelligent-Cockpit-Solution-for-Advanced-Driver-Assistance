/**
 * @file    espnow_protocol.h
 * @brief   ESP-NOW 通信协议定义 (发送端/接收端共用)
 *
 * ======================== 数据包格式 (定长13字节) ========================
 *
 *  偏移   字节数   字段       说明
 *  ----   ------   ----       ----
 *   0      1      HEAD1      固定帧头 0xAA
 *   1      1      HEAD2      固定帧头 0x55
 *   2      1      TYPE       包类型: HB_REQ/HB_RSP/DATA
 *   3      1      SEQ        序列号 0~255 循环递增
 *   4      4      DATA1      float: 速度(DATA) / 挑战值(HB_REQ) / 响应值(HB_RSP)
 *   8      4      DATA2      float: 角度(DATA) / 0(HB)
 *  12      1      CHECK      XOR校验 (bytes[0..11] 异或)
 *
 * ======================== 握手流程 ========================
 *
 *  发送端                          接收端
 *    |                               |
 *    |-- HB_REQ(challenge) -------->|
 *    |                               |-- 计算 response = challenge ^ KEY
 *    |<-- HB_RSP(response) ---------|
 *    |                               |
 *    |  验证 response == challenge ^ KEY
 *    |  成功 → 进入正常数据传输
 *    |  失败 → 重试
 *
 * =====================================================================
 */

#ifndef __ESPNOW_PROTOCOL_H
#define __ESPNOW_PROTOCOL_H

#include <stdint.h>

/* ======================== 帧头 ======================== */
#define PKT_HEAD1         0xAA
#define PKT_HEAD2         0x55

/* ======================== 包类型 ======================== */
#define PKT_TYPE_HB_REQ    0x01    /* 心跳请求 (发送端→接收端) */
#define PKT_TYPE_HB_RSP    0x02    /* 心跳响应 (接收端→发送端) */
#define PKT_TYPE_DATA      0x03    /* 数据包   (发送端→接收端) */
#define PKT_TYPE_KEEPALIVE 0x04    /* 保活包   (接收端→发送端, 运行阶段) */

/* ======================== 握手密钥 ======================== *
 * 发送端发送 challenge, 接收端计算: response = challenge ^ HANDSHAKE_KEY
 * 发送端验证: response == challenge ^ HANDSHAKE_KEY
 * 修改此值可自定义握手算法
 * ======================================================== */
#define HANDSHAKE_KEY     0x5A

/* ======================== 数据包结构 ======================== */
#pragma pack(push, 1)
typedef struct {
    uint8_t  head1;     /* 帧头1 */
    uint8_t  head2;     /* 帧头2 */
    uint8_t  type;      /* 包类型 */
    uint8_t  seq;       /* 序列号 */
    float    data1;     /* 数据1 */
    float    data2;     /* 数据2 */
    uint8_t  checksum;  /* 校验 */
} espnow_pkt_t;
#pragma pack(pop)

#define PKT_LEN  sizeof(espnow_pkt_t)

/* ======================== 函数接口 ======================== */

/**
 * @brief 计算校验值 (对前N-1字节做XOR)
 */
uint8_t espnow_calc_checksum(const espnow_pkt_t *pkt);

/**
 * @brief 构建数据包 (自动填充帧头和校验)
 */
void espnow_build_pkt(espnow_pkt_t *pkt, uint8_t type, uint8_t seq, float d1, float d2);

/**
 * @brief 验证数据包 (帧头+校验)
 * @return 1=有效, 0=无效
 */
uint8_t espnow_verify_pkt(const espnow_pkt_t *pkt);

/**
 * @brief 判断序列号是否更新 (处理255→0溢出)
 * @return 1=新序列号更新, 0=不是
 */
uint8_t seq_is_newer(uint8_t new_seq, uint8_t old_seq);

#endif
