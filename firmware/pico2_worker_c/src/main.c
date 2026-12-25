/*
 * main.c - Pico2 (RP2350) worker firmware, Pico SDK C
 * ============================================================================
 * 角色：microGPU 集群中的 worker（副控 / 辅助运算）。Master = ESP32-S3，Worker = 本 RP2350。
 * Master 持相机 / 场景真值并切片调度；本板缓存场景表 + 相机参数，对分配行块求交着色，
 * 回传 RGB565，不驱屏、不接主机串口。
 *
 * 光追内核与 master 共用 ../common/rt_kernel.h（平台无关，着色结果两侧一致）。
 *
 * 板间接线（1v2，3.3V 直连，共地）：
 *   S3  UART1 TX(GPIO17) -> 本板 RX(PICO_RX=GP1)
 *   S3  UART1 RX(GPIO16) <- 本板 TX(PICO_TX=GP0)
 *   （worker1 接 S3 UART2 TX=GPIO4 / RX=GPIO5，板内引脚相同 GP0/1）
 *
 * 编译：见同级 CMakeLists.txt；RP2350 跑 core0 Cortex-M33（单精度 FPU，hard-float ABI）。
 * ============================================================================
 */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "rt_cluster_protocol.h"
#include "rt_kernel.h"

/* ---- 板间 UART 引脚 / 波特率（按实际接线改） ---- */
#define WORKER_UART      uart0
#define PICO_TX          0
#define PICO_RX          1
#define UART_BAUD        115200

/* worker 槽位号：由 CMake -DWORKER_ID=<n> 注入；默认 0。
 * 两块板子分别编 id=0 / id=1，master 按此槽位收帧落位。 */
#ifndef WORKER_ID
#define WORKER_ID        0
#endif
#define MAX_PAYLOAD      1024

/* ---- 线上结构（小端 packed，与 rt_cluster_protocol.h 格式串对齐） ---- */
typedef struct __attribute__((packed)) {
    uint8_t type;
    float   cx, cy, cz, radius;
    float   ar, ag, ab;
    uint8_t kind;
    float   mirror, orbit_r, orbit_w, orbit_phase, spin_w;
} WireGeom;
_Static_assert(sizeof(WireGeom) == 50, "WireGeom size");

typedef struct __attribute__((packed)) {
    float dx, dy, dz, cr, cg, cb, intensity;
    uint8_t cast_shadow;
} WireLight;
_Static_assert(sizeof(WireLight) == 29, "WireLight size");

typedef struct __attribute__((packed)) {
    uint8_t  wid;
    uint16_t w, h;
    float    anim_t;
    uint32_t scene_ver;
    float    px, py, pz;
    float    fx, fy, fz;
    float    rx, ry, rz;
    float    ux, uy, uz;
    float    tan_half, aspect;
} WireCam;
_Static_assert(sizeof(WireCam) == 69, "WireCam size");

typedef struct __attribute__((packed)) {
    uint8_t  wid;
    uint32_t seq;
    uint16_t y0, y1, px0, px1;
} WireTask;
_Static_assert(sizeof(WireTask) == 13, "WireTask size");

typedef struct __attribute__((packed)) {
    uint8_t  wid;
    uint32_t seq;
    uint16_t y0, y1, count;
} WireBlockHdr;
_Static_assert(sizeof(WireBlockHdr) == 11, "WireBlockHdr size");

typedef struct __attribute__((packed)) {
    uint8_t  wid;
    uint32_t scene_ver;
} WireAck;
_Static_assert(sizeof(WireAck) == 5, "WireAck size");

/* ---- CRC16 MODBUS（poly 0xA001, seed 0xFFFF），与 master 一致 ---- */
static uint16_t crc16(const uint8_t *data, uint16_t len) {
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

/* ---- 场景 / 相机缓存（派生量本地预算，不传输） ---- */
static Scene    g_scene;
static Cam      g_camk;
static WireCam  g_wcam;
static uint32_t g_scene_ver = 0;
static float    g_anim_t = 0.0f;
static uint8_t  g_cam_ready = 0;

/* ---- 组帧发送 ---- */
static void send_frame(const uint8_t *payload, uint16_t len, uint8_t type) {
    uint8_t hdr[5] = {0xA5, 0x5A, type, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
    uart_write_blocking(WORKER_UART, hdr, 5);
    if (len > 0) uart_write_blocking(WORKER_UART, payload, len);
    uint16_t crc = crc16(payload, len);
    uint8_t c[2] = {(uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8)};
    uart_write_blocking(WORKER_UART, c, 2);
}

static void send_ack(void) {
    WireAck a = {.wid = WORKER_ID, .scene_ver = g_scene_ver};
    send_frame((const uint8_t *)&a, sizeof(a), WK_ACK);
}

/* 场景表解包 + 本地预算半径派生量 */
static void scene_apply(const uint8_t *p) {
    uint16_t off = 1;                       /* worker_id = BROADCAST */
    uint8_t gn = p[off++];
    uint8_t ln = p[off++];
    if (gn > RT_MAX_GEOM) gn = RT_MAX_GEOM;
    if (ln > RT_MAX_LIGHT) ln = RT_MAX_LIGHT;
    g_scene.geom_n = gn;
    g_scene.light_n = ln;

    for (uint8_t i = 0; i < gn; i++) {
        const WireGeom *wg = (const WireGeom *)(p + off);
        off += sizeof(WireGeom);
        Geom *g = &g_scene.geoms[i];
        g->type = wg->type;
        g->center.x = wg->cx; g->center.y = wg->cy; g->center.z = wg->cz;
        g->radius = wg->radius;
        g->mat.albedo.x = wg->ar; g->mat.albedo.y = wg->ag; g->mat.albedo.z = wg->ab;
        g->mat.kind = wg->kind;
        g->mat.mirror = wg->mirror;
        g->orbit_r = wg->orbit_r; g->orbit_w = wg->orbit_w;
        g->orbit_phase = wg->orbit_phase; g->spin_w = wg->spin_w;
    }
    for (uint8_t i = 0; i < ln; i++) {
        const WireLight *wl = (const WireLight *)(p + off);
        off += sizeof(WireLight);
        Light *l = &g_scene.lights[i];
        l->dir.x = wl->dx; l->dir.y = wl->dy; l->dir.z = wl->dz;
        l->color.x = wl->cr; l->color.y = wl->cg; l->color.z = wl->cb;
        l->intensity = wl->intensity;
        l->cast_shadow = wl->cast_shadow;
    }
    scene_budget_radii(&g_scene);
}

/* 相机参数解包 + 投影预算，并用场景表当前 center 预算屏幕 AABB。
 * 口径：master 每帧广播的 Geom.center 已是其当前帧位置，worker 直接复用，
 * 不在此本地 scene_update（避免动态球被双方各推一次而跑快）。 */
static void cam_apply(const uint8_t *p) {
    memcpy(&g_wcam, p, sizeof(g_wcam));
    Vec3 pos   = {g_wcam.px, g_wcam.py, g_wcam.pz};
    Vec3 fwd   = {g_wcam.fx, g_wcam.fy, g_wcam.fz};
    Vec3 right = {g_wcam.rx, g_wcam.ry, g_wcam.rz};
    Vec3 up    = {g_wcam.ux, g_wcam.uy, g_wcam.uz};
    cam_fill(&g_camk, g_wcam.w, g_wcam.h, pos, fwd, right, up,
             g_wcam.tan_half, g_wcam.aspect);
    g_cam_ready = 1;
    scene_fit_boxes(&g_scene, g_camk.pos, g_camk.tan_half, g_camk.aspect,
                    g_camk.w, g_camk.h);
}

/* 帧同步：记录动画时间 / 版本；center 由 SCENE 帧带，AABB 随相机重算。 */
static void sync_apply(const uint8_t *p) {
    memcpy(&g_anim_t, p, 4);
    memcpy(&g_scene_ver, p + 4, 4);
    if (!g_cam_ready) return;
    scene_fit_boxes(&g_scene, g_camk.pos, g_camk.tan_half, g_camk.aspect,
                    g_camk.w, g_camk.h);
}

/*
 * 处理任务块：对 [px0,px1)×[y0,y1) 逐像素求交着色，按行分帧回传 BLOCK。
 * 每行一帧（列宽 ≤240，单行 ≤480B 像素，不超 MTU）；落位顺序与 master 一致（外层行、内层列）。
 */
static void handle_task(const WireTask *t) {
    if (!g_cam_ready || g_scene.geom_n == 0) {
        /* 场景/相机未就绪：回天空灰兜底，避免脏数据 */
        WireBlockHdr hdr = {.wid = WORKER_ID, .seq = t->seq, .y0 = t->y0, .y1 = t->y1, .count = 0};
        send_frame((const uint8_t *)&hdr, sizeof(hdr), WK_BLOCK);
        return;
    }

    static uint16_t row_buf[240];
    static uint8_t  tx[MAX_PAYLOAD];

    for (uint16_t y = t->y0; y < t->y1; y++) {
        Vec3 base = cam_row_base(&g_camk, y);
        ColIter ci = cam_col_begin(&g_camk);
        ci.ndc_x += t->px0 * ci.step_x;

        uint16_t count = 0;
        for (uint16_t x = t->px0; x < t->px1; x++) {
            Vec3 ro, rd;
            cam_col_ray(&g_camk, base, &ci, &ro, &rd);
            float rgb[3];
            scene_trace(&g_scene, ro, rd, rgb, RT_MAX_DEPTH, -1, x, y);
            row_buf[count++] = pack565(q8(rgb[0]), q8(rgb[1]), q8(rgb[2]));
            ci.ndc_x += ci.step_x;
        }

        WireBlockHdr hdr = {
            .wid = WORKER_ID, .seq = t->seq,
            .y0 = y, .y1 = (uint16_t)(y + 1), .count = count
        };
        memcpy(tx, &hdr, sizeof(hdr));
        memcpy(tx + sizeof(hdr), row_buf, count * 2);
        send_frame(tx, (uint16_t)(sizeof(hdr) + count * 2), WK_BLOCK);
    }
    printf("[wk] task done seq=%lu rows=%u\r\n",
           (unsigned long)t->seq, (uint16_t)(t->y1 - t->y0));
}

/* ---- 下行帧分发 ---- */
static void on_frame(uint8_t type, const uint8_t *p, uint16_t len) {
    switch (type) {
    case WK_HELLO:
        printf("[wk] hello\r\n");
        send_ack();
        break;

    case WK_SCENE:
        if (len >= 3) {
            scene_apply(p);
            printf("[wk] scene gn=%u ln=%u\r\n", g_scene.geom_n, g_scene.light_n);
        }
        send_ack();
        break;

    case WK_CAM:
        if (len >= sizeof(WireCam)) {
            cam_apply(p);
            printf("[wk] cam %ux%u t=%.3f\r\n", g_wcam.w, g_wcam.h, g_anim_t);
        }
        break;

    case WK_SYNC:
        if (len >= 8) {
            sync_apply(p);
            printf("[wk] sync t=%.3f ver=%lu\r\n", g_anim_t, (unsigned long)g_scene_ver);
        }
        break;

    case WK_TASK:
        if (len >= sizeof(WireTask)) {
            const WireTask *t = (const WireTask *)p;
            printf("[wk] task seq=%lu y[%u,%u) x[%u,%u)\r\n",
                   (unsigned long)t->seq, t->y0, t->y1, t->px0, t->px1);
            handle_task(t);
        }
        break;

    default:
        printf("[wk] unknown type=0x%02x len=%u\r\n", type, len);
        break;
    }
}

/* ---- 帧解析状态机（与 master 同款逐字节推进） ---- */
static uint8_t  f_state = 0, f_type = 0;
static uint16_t f_len = 0, f_idx = 0, f_crc_rx = 0;
static uint8_t  f_buf[MAX_PAYLOAD];

static void feed_byte(uint8_t b) {
    switch (f_state) {
    case 0: if (b == 0xA5) f_state = 1; break;
    case 1: f_state = (b == 0x5A) ? 2 : 0; break;
    case 2: f_type = b; f_state = 3; break;
    case 3: f_len = b; f_state = 4; break;
    case 4: f_len |= (uint16_t)b << 8; f_idx = 0; f_state = 5; break;
    case 5:
        if (f_idx < f_len) f_buf[f_idx] = b;
        f_idx++;
        if (f_idx >= f_len) f_state = 6;
        break;
    case 6: f_crc_rx = b; f_state = 7; break;
    case 7:
        f_crc_rx |= (uint16_t)b << 8;
        if (crc16(f_buf, f_len) == f_crc_rx) on_frame(f_type, f_buf, f_len);
        f_state = 0; f_len = 0; f_idx = 0;
        break;
    default: f_state = 0; break;
    }
}

int main() {
    stdio_init_all();

    uart_init(WORKER_UART, UART_BAUD);
    gpio_set_function(PICO_TX, GPIO_FUNC_UART);
    gpio_set_function(PICO_RX, GPIO_FUNC_UART);

    printf("pico2 worker %d up\r\n", WORKER_ID);

    while (true) {
        /* RP2350 SDK 的 uart_read_blocking 返回 void；逐字节取，避免阻塞攒整缓冲 */
        while (uart_is_readable(WORKER_UART)) {
            uint8_t b = (uint8_t)uart_getc(WORKER_UART);
            feed_byte(b);
        }
        tight_loop_contents();
    }
    return 0;
}
