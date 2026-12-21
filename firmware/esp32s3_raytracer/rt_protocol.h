/*
 * rt_protocol.h - 电脑主机 <-> ESP32-S3 光线追踪通信协议（板端 / 主机共用定义）
 *
 * 帧格式（小端）：
 *   [MAGIC0 0xA5][MAGIC1 0x5A][TYPE u8][LEN u16 LE][PAYLOAD LEN 字节][CRC16 u16 LE]
 *
 * 命令方向（主机 -> 板端）：
 *   CMD_PING        0x01  探测在线，payload=0
 *   CMD_RENDER     0x02  请求渲染一帧，payload=RenderCmd
 *   CMD_STOP       0x03  停止自动连续渲染
 *
 * 响应方向（板端 -> 主机）：
 *   MSG_PONG       0x81  在线应答，payload=0
 *   MSG_FRAME_HDR  0x82  帧头，payload=FrameHdr，随后紧跟一整幅像素数据
 *   MSG_PIXELS     0x83  分块像素数据（可选大帧分片），payload=PixelBlock
 *   MSG_DONE       0x84  一帧结束，payload=FrameStat（耗时 us / 射线数）
 *   MSG_LOG        0x8F  调试日志（ASCII，截断）
 */
#ifndef RT_PROTOCOL_H
#define RT_PROTOCOL_H

#include <stdint.h>

#define RT_MAGIC0        0xA5
#define RT_MAGIC1        0x5A

/* 主机 -> 板端 */
#define CMD_PING         0x01
#define CMD_RENDER       0x02
#define CMD_STOP         0x03

/* 板端 -> 主机 */
#define MSG_PONG         0x81
#define MSG_FRAME_HDR    0x82
#define MSG_PIXELS       0x83
#define MSG_DONE         0x84
#define MSG_LOG          0x8F

/* 渲染命令（主机下发，20 字节，小端） */
typedef struct __attribute__((packed)) {
    uint16_t width;      // 帧宽（像素），主机侧与板端约定一致
    uint16_t height;    // 帧高（像素）
    uint8_t  samples;   // 每像素采样数（先跑通=1）
    uint8_t  mode;      // 0=纯屏演示(不回传像素)；1=电脑窗口取流
    uint8_t  reserved[2];// reserved[0]=场景预设 preset（0=classic, 1=arena）；reserved[1] 预留
    int16_t  cam_yaw;   // 相机水平角（定点 1/1000 rad），可留 0
    int16_t  cam_pitch; // 相机俯仰角（定点 1/1000 rad）
    int32_t  cam_dist;  // 相机距离（定点 Q16.16，预留）
    float    anim_t;    // 动画时间（秒），驱动场景动态
} RenderCmd;

/* 像素格式（FrameHdr.format） */
#define RT_FMT_RGB888   0   // 每像素 3 字节
#define RT_FMT_RGB565   1   // 每像素 2 字节（R5 G6 B5，小端）

/* 帧头（板端上报） */
typedef struct __attribute__((packed)) {
    uint16_t width;
    uint16_t height;
    uint16_t pixel_count; // 像素总数 = width*height
    uint8_t  format;      // RT_FMT_RGB888 / RT_FMT_RGB565
    uint8_t  reserved;
    uint32_t frame_seq;   // 帧序号（从 0 递增），主机侧判帧同步
} FrameHdr;

/* 帧统计（板端上报，一帧结束） */
typedef struct __attribute__((packed)) {
    uint32_t render_us;  // 板端渲染耗时（微秒）
    uint32_t rays;       // 本帧发射射线数（估算）
    uint16_t width;
    uint16_t height;
} FrameStat;

/* 单像素块（分片传输用）：起点下标 + 长度 + RGB 数据 */
typedef struct __attribute__((packed)) {
    uint16_t start;
    uint16_t count;
} PixelBlock;

/* CRC16-CCITT（小端寄存器），与主机侧实现保持一致 */
static inline uint16_t rt_crc16(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1) crc = (crc >> 1) ^ 0xA001;
            else         crc >>= 1;
        }
    }
    return crc;
}

#endif /* RT_PROTOCOL_H */
