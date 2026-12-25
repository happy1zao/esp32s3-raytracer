/*
 * esp32s3_raytracer.ino - ESP32-S3 自制 GPU 光线追踪演示固件（反射 + 动态版）
 *
 * 链路层：扁平字节缓冲 + 字节下标（避免跨函数状态机被编译器寄存器缓存）；
 * 光追内核 / 渲染调度分层在 rt_scene.h / rt_renderer.h。
 *
 * 帧格式（小端）：[A5][5A][TYPE u8][LEN u16 LE][PAYLOAD][CRC16 u16 LE]
 * CRC16 MODBUS poly 0xA001 seed 0xFFFF。
 *
 * 分辨率档位（S3 单核软浮点的可跑范围，640×480 为协议上限预留）：
 *   实时演示默认 160×120；240×180 需等双核分片/定点化；640×480 需外挂阵列。
 */

#include <Arduino.h>
#include <string.h>
#include "rt_protocol.h"
#include "rt_renderer.h"
#include "rt_display.h"
#include "rt_cluster_master.h"

/* FreeRTOS 双核分片：任务/信号量用于并行渲染调度 */
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

/* heap_caps 诊断头（PSRAM 容量/可用排查用） */
#include "esp_heap_caps.h"
#include "esp_psram.h"

#define DEF_W 200
#define DEF_H 150
#define RT_MAX_PAYLOAD  1024

/* 帧缓冲按命令分辨率动态分配（RGB565，上限 320×240×2 字节，约 153KB） */
#define MAX_FRAME_BYTES (320u * 240u * 2u)
static uint8_t *g_framebuf = nullptr;
static uint32_t g_frame_cap = 0;

/* ---- 链路层：扁平缓冲 + 下标 ---- */
static uint8_t  g_rx_buf[RT_MAX_PAYLOAD + 6];
static uint16_t g_rx_idx = 0;      /* 已收到字节数 */
static uint16_t g_rx_len = 0;      /* 帧负载长度（读到第 4 字节后确定） */
static uint8_t  g_rx_type = 0;
static uint16_t g_rx_crc = 0;

static void link_reset(void) {
    g_rx_idx = 0; g_rx_len = 0; g_rx_type = 0; g_rx_crc = 0;
}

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

/* ---- 渲染资源 ---- */
static Renderer g_renderer;
static volatile bool g_pending = false;
static RenderCmd g_cmd;
static uint32_t g_frame_seq = 0;

/* ---- 集群 Master：UART1 对接 RP2350 worker（第一阶段链路/调度框架，单板渲染作兜底） ---- */
static ClusterMaster g_cluster;
static bool g_cluster_ready = false;

/* 自主连续渲染：板端不等主机逐帧推送，本地动画时间自增，逐帧上屏。
 * 像素回传：串口 921600 发整帧 565 会 flush 阻塞数百毫秒并卡死上屏，
 * 因此自主演示默认 g_stream=false（只上屏 + 回传统计）；主机下发 mode=1
 * 才开启像素回传供电脑窗口显示。 */
static float    g_anim_t = 0.0f;
static volatile bool g_auto = true;
static volatile bool g_stream = false;
static uint32_t  g_frame_cnt = 0;

/* ---- 双核分片并行渲染 ---- */
static SemaphoreHandle_t g_done_sem = nullptr;   // 从核完成信号量
static uint32_t g_rays_second = 0;     // 从核射线计数（合并用）
static TaskHandle_t g_worker_task = nullptr;

/* 每片任务参数：渲染器指针、行区间 [y0,y1)、输出缓冲、射线计数回填 */
struct SliceTask {
    Renderer *r;
    uint16_t y0, y1;
    uint8_t *buf;
    uint32_t *rays;
};
static SliceTask g_work_slice;   // 从核任务参数（每帧刷新）

/* 交错奇偶行渲染：core1 跑偶数行，core0 跑奇数行，平衡动态场景上下半帧负载 */
static void render_rows_stride(Renderer *r, uint8_t *buf,
                               uint16_t y0, uint16_t y1, uint16_t stride, uint16_t parity) {
    uint16_t *buf16 = (uint16_t *)buf;   /* 帧缓冲对齐，按 16bit 直写（小端） */
    ColIter col = renderer_col_begin(r);  /* 列方向线性递推（每行重置到列首） */
    for (uint16_t py = y0; py < y1; py++) {
        if (((py - y0) & 1u) != parity) continue;
        uint32_t row_off = (uint32_t)py * r->width;
        Vec3 base = renderer_row_base(r, py);   /* 行垂直分量预算一次 */
        ColIter c = col;
        for (uint16_t px = 0; px < r->width; px++) {
            Vec3 ro, rd;
            renderer_col_ray(r, base, &c, &ro, &rd);
            float rgb[3];
            scene_trace(&r->scene, ro, rd, rgb, RT_MAX_DEPTH, -1, px, py);
            buf16[row_off + px] = pack565(q8(rgb[0]), q8(rgb[1]), q8(rgb[2]));
            c.ndc_x += c.step_x;
            r->rays++;
        }
    }
}

#define CHUNK_PX  128

static void on_command(uint8_t type, const uint8_t *payload, uint16_t len);

/* 链路喂入一个字节；完整合法帧直接调 on_command */
static void link_feed(uint8_t b) {
    uint16_t i = g_rx_idx;
    g_rx_buf[i] = b;
    i++;

    if (i == 1) {                       /* MAGIC0 */
        if (b != RT_MAGIC0) { link_reset(); return; }
    } else if (i == 2) {                /* MAGIC1 */
        if (b != RT_MAGIC1) { link_reset(); return; }
    } else if (i == 3) {                /* TYPE */
        g_rx_type = b;
    } else if (i == 4) {                /* LEN low */
        g_rx_len = b;
    } else if (i == 5) {                /* LEN high */
        g_rx_len |= (uint16_t)b << 8;
        if (g_rx_len > RT_MAX_PAYLOAD) { link_reset(); return; }
    } else if (i == 6 + g_rx_len) {     /* CRC low */
        g_rx_crc = b;
    } else if (i == 7 + g_rx_len) {     /* CRC high -> 帧结束 */
        g_rx_crc |= (uint16_t)b << 8;
        const uint8_t *payload = g_rx_buf + 5;
        uint16_t crc = rt_crc16(payload, g_rx_len);
        if (crc == g_rx_crc) {
            on_command(g_rx_type, payload, g_rx_len);
        }
        link_reset();
        return;
    }

    g_rx_idx = i;
}

static void send_pixel_block(uint32_t start, uint16_t cnt, const uint8_t *rgb) {
    uint8_t hb[sizeof(PixelBlock)];
    hb[0] = (uint8_t)(start & 0xFF);
    hb[1] = (uint8_t)(start >> 8);
    hb[2] = (uint8_t)(cnt & 0xFF);
    hb[3] = (uint8_t)(cnt >> 8);
    link_send_frame(MSG_PIXELS, hb, sizeof(hb));
    /* RGB565：每像素 2 字节（小端） */
    link_send_frame(MSG_PIXELS, rgb, (uint16_t)((uint32_t)cnt * 2u));
}

static void send_frame(const Renderer *r, const uint8_t *buf) {
    /* 非取流模式：不向串口回传像素，避免整帧 565 的 flush 阻塞拖慢上屏 */
    if (!g_stream) return;

    uint32_t total = (uint32_t)r->width * r->height;
    FrameHdr hdr;
    hdr.width       = r->width;
    hdr.height      = r->height;
    hdr.pixel_count = (uint16_t)total;
    hdr.format      = RT_FMT_RGB565;
    hdr.reserved    = 0;
    hdr.frame_seq   = g_frame_seq;
    link_send_frame(MSG_FRAME_HDR, (const uint8_t *)&hdr, sizeof(hdr));

    uint32_t px = 0;
    while (px < total) {
        uint16_t cnt = (total - px > CHUNK_PX) ? CHUNK_PX : (uint16_t)(total - px);
        send_pixel_block(px, cnt, buf + px * 2);
        px += cnt;
    }
}

/* core0 常驻任务：等主核通知后渲染奇数行，完成后释放信号量 */
static void worker_task(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   // 等主核通知开始渲染
        render_rows_stride(g_work_slice.r, g_work_slice.buf,
                           g_work_slice.y0, g_work_slice.y1, 2, 1 /* parity 奇数行 */);
        *g_work_slice.rays = g_work_slice.r->rays;
        xSemaphoreGive(g_done_sem);
    }
}

static void render_once(const RenderCmd *cmd) {
    uint16_t w = cmd->width  ? cmd->width  : DEF_W;
    uint16_t h = cmd->height ? cmd->height : DEF_H;

    /* 渲染分辨率缩放档（reserved[1]）：0=1:1，1=1/2，2=1/4。
     * 内部低分辨率渲染，上屏时按整数倍放大铺满屏；缩放为内核通用机制，与场景无关。 */
    uint16_t div = (cmd->reserved[1] == 2) ? 4u : (cmd->reserved[1] == 1) ? 2u : 1u;
    uint16_t rw = (uint16_t)(w / div); if (rw < 1) rw = 1;
    uint16_t rh = (uint16_t)(h / div); if (rh < 1) rh = 1;

    uint32_t need = (uint32_t)rw * rh * 2u;  /* RGB565：2 字节/px */
    if (need > MAX_FRAME_BYTES) {
        rw = DEF_W; rh = DEF_H; div = 1;
        need = (uint32_t)rw * rh * 2u;
    }
    /* 按需扩容帧缓冲：优先内部 DRAM（快、确定），大分辨率再回落 PSRAM */
    if (need > g_frame_cap) {
        if (g_framebuf) free(g_framebuf);
        g_framebuf = (uint8_t *)heap_caps_malloc(need, MALLOC_CAP_DEFAULT);
        if (!g_framebuf) {
            g_framebuf = (uint8_t *)heap_caps_malloc(need, MALLOC_CAP_SPIRAM);
        }
        g_frame_cap = g_framebuf ? need : 0;
    }
    if (!g_framebuf) {
        char dbg[96];
        snprintf(dbg, sizeof(dbg),
                 "OOM psram=%u free=%u need=%u",
                 (unsigned)esp_psram_get_size(),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_DEFAULT),
                 (unsigned)need);
        link_send_log(dbg);
        return;
    }

    float anim_t = cmd->anim_t;
    uint8_t preset = cmd->reserved[0];   /* 场景预设：0=classic, 1=arena */
    /* A/B 诊断开关：samples 位0=关阴影，位1=关反射，位2=跳过几何，位3=关 AABB 剔除（默认 0=全开） */
    g_diag_no_shadow = (cmd->samples >> 0) & 1u;
    g_diag_no_refl   = (cmd->samples >> 1) & 1u;
    g_diag_no_geom   = (cmd->samples >> 2) & 1u;
    g_diag_no_box    = (cmd->samples >> 3) & 1u;
    renderer_init(&g_renderer, rw, rh, anim_t, preset);

    /* 集群：先广播 HELLO 探活并轮询收 ACK 上线，再同步场景表 / 相机 / 帧同步，
     * 最后把行块切片分给在线 worker。worker 回传块由双核兜底渲染之上覆盖。 */
    if (g_cluster_ready) {
        cluster_send_hello(&g_cluster);
        cluster_poll(&g_cluster, g_framebuf, g_renderer.width, g_renderer.height);
        cluster_broadcast_scene(&g_cluster, &g_renderer.scene, g_frame_seq);
        cluster_send_cam(&g_cluster, &g_renderer, anim_t, g_frame_seq);
        cluster_send_sync(&g_cluster, anim_t, g_frame_seq);
        cluster_assign_strips(&g_cluster, g_frame_seq, rw, rh);
    }

    uint32_t t0 = micros();
#if RT_DEBUG_RAYS
    g_dbg_shadow = 0;
    g_dbg_refl   = 0;
#endif

    /* 双核分片：loopTask 绑定 core1（CONFIG_ARDUINO_RUNNING_CORE=1），worker 绑 core0 空闲核 */
    uint16_t half = rh;

    /* 射线计数口径：主核 rays 累计整帧；worker 只渲染不重复计数 */
    g_rays_second = 0;
    g_renderer.rays = 0;

    /* 首帧创建常驻 worker 任务（绑 core0），之后每帧复用 */
    if (g_worker_task == nullptr) {
        g_done_sem = xSemaphoreCreateBinary();
        xTaskCreatePinnedToCore(worker_task, "rt_worker", 4096, nullptr,
                                1, &g_worker_task, 0);
    }
    /* 刷新 worker 参数（奇数行交错）并通知开工 */
    g_work_slice.r   = &g_renderer;
    g_work_slice.y0  = 0;
    g_work_slice.y1  = rh;
    g_work_slice.buf = g_framebuf;
    g_work_slice.rays = &g_rays_second;
    xTaskNotifyGive(g_worker_task);

    /* core1 渲染偶数行 */
    render_rows_stride(&g_renderer, g_framebuf, 0, half, 2, 0 /* parity 偶数行 */);

    /* 等 core0 完成奇数行（信号量带超时兜底，避免挂死） */
    if (g_done_sem) {
        xSemaphoreTake(g_done_sem, pdMS_TO_TICKS(2000));
    }

    /* 轮询 UART1：把在线 worker 回传的像素块落位到帧缓冲；超时块由单板兜底渲染覆盖。 */
    if (g_cluster_ready) {
        cluster_poll(&g_cluster, g_framebuf, g_renderer.width, g_renderer.height);
        cluster_reap_timeouts(&g_cluster);
    }

    uint32_t total_rays = g_renderer.rays;
    uint32_t t1 = micros();

    /* 渲染结果同时上 ST7789（内部低分辨率按 zoom 整数放大铺满屏） */
    disp_blit_565(g_framebuf, g_renderer.width, g_renderer.height, div);

    send_frame(&g_renderer, g_framebuf);

    FrameStat st;
    st.render_us = t1 - t0;
    st.rays      = total_rays;
    st.width     = rw;
    st.height    = rh;
    link_send_frame(MSG_DONE, (const uint8_t *)&st, sizeof(st));

#if RT_DEBUG_RAYS
    /* 诊断：阴影/反射射线条数（趋势用） */
    char dbg[96];
    snprintf(dbg, sizeof(dbg), "rays=%u shadow=%u refl=%u",
             (unsigned)total_rays, (unsigned)g_dbg_shadow, (unsigned)g_dbg_refl);
    link_send_log(dbg);
#endif
    g_frame_seq++;
    g_frame_cnt++;
}

static void on_command(uint8_t type, const uint8_t *payload, uint16_t len) {
    switch (type) {
        case CMD_PING:
            link_send_frame(MSG_PONG, nullptr, 0);
            break;
        case CMD_RENDER:
            if (len >= sizeof(RenderCmd)) {
                memcpy(&g_cmd, payload, sizeof(RenderCmd));
            } else {
                memset(&g_cmd, 0, sizeof(RenderCmd));
            }
            g_anim_t = g_cmd.anim_t;   /* 主机给定的动画时间接管本地节奏 */
            g_stream = (g_cmd.mode == 1);  /* mode=1：电脑窗口取流；否则纯屏演示 */
            g_auto = true;
            g_pending = true;
            break;
        case CMD_STOP:
            g_auto = false;
            g_pending = false;
            break;
        default:
            break;
    }
}

void setup() {
    /* UART0（板载 COM 口）；串口回传非本轮重点，保持 921600 */
    Serial.begin(921600);
    link_reset();
    delay(150);

    /* 集群双链路：UART1(TX17/RX16)->worker0，UART2(TX4/RX5)->worker1；初始化后待握手 */
    HardwareSerial *cluster_serials[CLUSTER_LINKS] = { &Serial1, &Serial2 };
    cluster_init(&g_cluster, cluster_serials);
    cluster_link_up(&g_cluster);
    g_cluster_ready = true;

    /* 初始化 ST7789 240x240 屏 */
    disp_init();
#if DISP_ENABLE_SELFTEST
    disp_self_test();
#endif

    char dbg[96];
    snprintf(dbg, sizeof(dbg),
             "ready psram=%u ramfree=%u",
             (unsigned)esp_psram_get_size(),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_DEFAULT));
    link_send_log(dbg);
}

void loop() {
    while (Serial.available() > 0) {
        uint8_t b = (uint8_t)Serial.read();
        link_feed(b);
    }

    /* 集群链路心跳/回传轮询（帧缓冲就绪后再落位，避免空指针） */
    if (g_cluster_ready && g_framebuf) {
        cluster_poll(&g_cluster, g_framebuf, g_renderer.width, g_renderer.height);
    }

    /* 自主连续渲染：未收到新命令也按本地动画时间逐帧上屏；
     * g_pending 用于响应主机刚下发的分辨率/参数变更。 */
    if (g_auto || g_pending) {
        g_pending = false;
        g_cmd.anim_t = g_anim_t;
        render_once(&g_cmd);
        g_anim_t += 1.0f / 25.0f;   /* 25fps 动画节奏 */
    }
}
