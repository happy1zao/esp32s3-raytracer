/*
 * rt_link.h - 板端串口链路层：帧解析 / CRC 校验 / 组帧发送
 *
 * 说明：
 *  - 运行在原生 USB CDC（ESP32-S3 内置 USB JTAG/serial，COM6）；
 *  - 解析采用状态机，逐字节喂入，避免阻塞式 readBytes；
 *  - 发送使用小缓冲 + 分块 flush，避免一帧大数据一次性堆占用 RAM。
 */
#ifndef RT_LINK_H
#define RT_LINK_H

#include <Arduino.h>
#include "rt_protocol.h"

#define RT_MAX_PAYLOAD  1024   /* 单帧负载上限（帧头/统计/小块），整幅像素走分块 */

typedef struct {
    uint8_t  state;
    uint8_t  type;
    uint16_t len;
    uint16_t idx;
    uint8_t  payload[RT_MAX_PAYLOAD];
    uint16_t crc_rx;
    uint32_t frames_ok;
    uint32_t crc_err;
} LinkParser;

typedef void (*CmdHandler)(uint8_t type, const uint8_t *payload, uint16_t len);

static void link_init(LinkParser *p) {
    p->state = 0; p->len = 0; p->idx = 0; p->type = 0; p->crc_rx = 0;
}

/* 发送一帧：type + payload + CRC（长度小端） */
static void link_send_frame(uint8_t type, const uint8_t *payload, uint16_t len) {
    uint8_t hdr[5];
    hdr[0] = RT_MAGIC0;
    hdr[1] = RT_MAGIC1;
    hdr[2] = type;
    hdr[3] = (uint8_t)(len & 0xFF);
    hdr[4] = (uint8_t)((len >> 8) & 0xFF);
    Serial.write(hdr, sizeof(hdr));
    if (len > 0) Serial.write(payload, len);
    uint16_t crc = rt_crc16(payload, len);
    Serial.write((uint8_t)(crc & 0xFF));
    Serial.write((uint8_t)((crc >> 8) & 0xFF));
    Serial.flush();
}

static void link_send_log(const char *msg) {
    uint16_t n = (uint16_t)strlen(msg);
    if (n > RT_MAX_PAYLOAD) n = RT_MAX_PAYLOAD;
    link_send_frame(MSG_LOG, (const uint8_t *)msg, n);
}

/*
 * 喂入一个字节；若解析出完整合法帧，回调 handler。
 * 返回 1 表示本帧已交付。
 */
static int link_feed(LinkParser *p, uint8_t b, CmdHandler handler) {
    uint8_t st = p->state;   /* 每次喂入先把状态拷到局部变量，避免结构体字段被寄存器缓存 */
    if (st == 0) {
        if (b == RT_MAGIC0) st = 1;
    } else if (st == 1) {
        if (b == RT_MAGIC1) st = 2; else st = 0;
    } else if (st == 2) {
        p->type = b; st = 3;
    } else if (st == 3) {
        p->len = b; st = 4;
    } else if (st == 4) {
        p->len |= (uint16_t)b << 8; p->idx = 0; st = 5;
    } else if (st == 5) {
        if (p->idx < p->len) p->payload[p->idx++] = b;
        if (p->idx >= p->len) st = 6;
    } else if (st == 6) {
        p->crc_rx = b; st = 7;
    } else if (st == 7) {
        Serial.write(0x55); Serial.flush();
        p->crc_rx |= (uint16_t)b << 8;
        uint16_t crc = rt_crc16(p->payload, p->len);
        if (crc == p->crc_rx) {
            p->frames_ok++;
            if (handler) handler(p->type, p->payload, p->len);
        } else {
            p->crc_err++;
        }
        link_init(p);
        return 1;
    } else {
        link_init(p);
        return 0;
    }
    p->state = st;   /* 状态写回结构体 */
    return 0;
}

#endif /* RT_LINK_H */
