/*
 * rt_cluster_master.h - ESP32-S3 集群 Master 调度层（模块化 · 平台绑定 Arduino UART）
 *
 * 角色定位（终态 1×S3 master + 8×RP2350 worker）：
 *   - Master 持有相机 / 场景真值，负责行块(strip)切片调度、收 Worker 回传像素拼帧；
 *   - Worker 缓存场景表 + 相机参数，对分配行块求交着色，回传 RGB565，不驱屏、不接主机。
 *
 * 本层只做：链路收发、场景/相机/任务打包、槽位状态管理、BLOCK 落位、超时兜底钩子。
 * 光追内核仍复用 rt_scene.h / rt_renderer.h；与主机回传协议（rt_protocol.h）互不影响。
 *
 * 物理链路（1v2 阶段，3.3V 直连共地；每条硬件 UART 接一块 worker）：
 *   link0  UART1 TX=GPIO17 / RX=GPIO16  -> worker 0
 *   link1  UART2 TX=GPIO4  / RX=GPIO5  -> worker 1
 * 终态 8 worker 的多链路扩展 / 总线仲裁（共享 UART + 地址寻址）留硬件阶段。
 *
 * 协议帧框架与主机链路一致：
 *   [A5][5A][TYPE u8][LEN u16 LE][PAYLOAD][CRC16 u16 LE]，CRC16 MODBUS。
 * 消息号 / 字段口径见 ../common/rt_cluster_protocol.h。
 */
#ifndef RT_CLUSTER_MASTER_H
#define RT_CLUSTER_MASTER_H

#include <Arduino.h>
#include <HardwareSerial.h>
#include <string.h>
#include "../common/rt_cluster_protocol.h"
#include "rt_renderer.h"

/* ---- 板间链路引脚 / 波特率（避开屏 SPI 与 UART0） ---- */
#define CLUSTER_BAUD       115200
#define CLUSTER_MTU        1024
#define CLUSTER_BLOCK_TIMEOUT_MS 60u   /* 单块回传超时；超时由 master 自渲染兜底 */

/* 硬件 UART 链路组数：当前 2 组分别接 worker 0 / 1；终态扩展时提高此值并补引脚表 */
#define CLUSTER_LINKS     2u

/* 各链路 TX / RX 引脚（与 link 下标一一对应） */
static const uint8_t CLUSTER_PIN_TX[CLUSTER_LINKS] = { 17, 4 };
static const uint8_t CLUSTER_PIN_RX[CLUSTER_LINKS] = { 16, 5 };

typedef enum {
    WK_OFFLINE = 0,   /* 从未握手 / 心跳丢失 */
    WK_ONLINE,        /* 已握手空闲，可分配 */
    WK_BUSY,          /* 已下发任务块，等待回传 */
    WK_DONE           /* 本块已回传完整 */
} wk_state_t;

typedef struct {
    wk_state_t state;
    uint8_t  id;
    uint8_t  link;     /* 所属硬件链路下标（CLUSTER_PIN_*） */
    uint32_t seq;      /* 所属帧序号 */
    uint16_t y0, y1;   /* 分配行区间 [y0,y1) */
    uint16_t px0, px1; /* 分配列区间 [px0,px1) */
    uint16_t got;      /* 已回传像素数 */
    uint32_t deadline; /* 超时戳 millis() */
} WorkerSlot;

/* 单条物理链路：串口句柄 + 独立逐字节帧解析状态机 */
typedef struct {
    HardwareSerial *serial;
    uint8_t  st;
    uint8_t  type;
    uint16_t len;
    uint16_t idx;
    uint16_t crc_rx;
    uint8_t  rx[CLUSTER_MTU];
} ClusterLink;

typedef struct {
    ClusterLink link[CLUSTER_LINKS];
    WorkerSlot slot[WK_MAX_WORKERS];
    uint8_t  online_n;
    uint8_t  geom_n;
    uint8_t  light_n;
} ClusterMaster;

/* ---------- 基础组帧（按链路） ---------- */

static void link_send_frame(ClusterLink *lk, uint8_t type,
                            const uint8_t *payload, uint16_t len) {
    uint8_t hdr[5];
    hdr[0] = RT_MAGIC0;
    hdr[1] = RT_MAGIC1;
    hdr[2] = type;
    hdr[3] = (uint8_t)(len & 0xFF);
    hdr[4] = (uint8_t)((len >> 8) & 0xFF);
    lk->serial->write(hdr, sizeof(hdr));
    if (len > 0) lk->serial->write(payload, len);
    uint16_t crc = rt_crc16(payload, len);
    lk->serial->write((uint8_t)(crc & 0xFF));
    lk->serial->write((uint8_t)(crc >> 8));
    lk->serial->flush();
}

/* 下行广播：同一份帧打到所有硬件链路 */
static void cluster_broadcast(ClusterMaster *cm, uint8_t type,
                              const uint8_t *payload, uint16_t len) {
    for (uint8_t li = 0; li < CLUSTER_LINKS; li++) {
        link_send_frame(&cm->link[li], type, payload, len);
    }
}

/* 打包单个几何表项（线上 50B，派生量 r2/inv_r/oc/oc2/AABB 不传，worker 本地预算） */
static void cluster_pack_geom(uint8_t *o, const Geom *g) {
    uint8_t *p = o;
    *p++ = g->type;
    memcpy(p, &g->center.x, 12); p += 12;
    memcpy(p, &g->radius,   4);  p += 4;
    memcpy(p, &g->mat.albedo.x, 12); p += 12;
    *p++ = g->mat.kind;
    memcpy(p, &g->mat.mirror, 4); p += 4;
    memcpy(p, &g->orbit_r,    16); p += 16; /* orbit_r,w,phase,spin_w */
}

/* 打包单个方向光（线上 29B） */
static void cluster_pack_light(uint8_t *o, const Light *l) {
    uint8_t *p = o;
    memcpy(p, &l->dir.x, 12);    p += 12;
    memcpy(p, &l->color.x, 12);  p += 12;
    memcpy(p, &l->intensity, 4); p += 4;
    *p++ = l->cast_shadow;
}

/* ---------- 初始化 / 链路 ---------- */

/* serials 长度须为 CLUSTER_LINKS；顺序与 CLUSTER_PIN_* 对齐。 */
static void cluster_init(ClusterMaster *cm, HardwareSerial *const *serials) {
    cm->online_n = 0;
    cm->geom_n = 0;
    cm->light_n = 0;
    for (uint8_t li = 0; li < CLUSTER_LINKS; li++) {
        cm->link[li].serial = serials[li];
        cm->link[li].st = 0; cm->link[li].type = 0;
        cm->link[li].len = 0; cm->link[li].idx = 0; cm->link[li].crc_rx = 0;
    }
    for (uint8_t i = 0; i < WK_MAX_WORKERS; i++) {
        cm->slot[i].state = WK_OFFLINE;
        cm->slot[i].id = i;
        cm->slot[i].link = (i < CLUSTER_LINKS) ? i : 0;  /* 前 N 槽位各占一条链路 */
        cm->slot[i].seq = 0;
        cm->slot[i].y0 = cm->slot[i].y1 = 0;
        cm->slot[i].px0 = cm->slot[i].px1 = 0;
        cm->slot[i].got = 0;
        cm->slot[i].deadline = 0;
    }
}

static void cluster_link_up(ClusterMaster *cm) {
    for (uint8_t li = 0; li < CLUSTER_LINKS; li++) {
        cm->link[li].serial->begin(CLUSTER_BAUD, SERIAL_8N1,
                                   CLUSTER_PIN_RX[li], CLUSTER_PIN_TX[li]);
    }
}

/* ---------- 下行广播：握手 / 场景表 / 相机 / 帧同步 ---------- */

/* 探活握手：广播 HELLO；离线 worker 回 ACK 后置 ONLINE。
 * 握手需一轮往返，故本帧发出的 worker 通常下一帧才进入调度。 */
static void cluster_send_hello(ClusterMaster *cm) {
    uint8_t p = WK_BROADCAST;
    cluster_broadcast(cm, WK_HELLO, &p, 1);
}

/* 广播场景表：[worker_id=BROADCAST, geom_n, light_n, Geom[], Light[]] */
static void cluster_broadcast_scene(ClusterMaster *cm, const Scene *sc, uint32_t ver) {
    uint8_t tx[CLUSTER_MTU];
    uint8_t *p = tx;
    *p++ = WK_BROADCAST;
    *p++ = sc->geom_n;
    *p++ = sc->light_n;
    for (uint8_t i = 0; i < sc->geom_n; i++) {
        cluster_pack_geom(p, &sc->geoms[i]);
        p += WK_GEOM_SIZE;
    }
    for (uint8_t i = 0; i < sc->light_n; i++) {
        cluster_pack_light(p, &sc->lights[i]);
        p += WK_LIGHT_SIZE;
    }
    cm->geom_n  = sc->geom_n;
    cm->light_n = sc->light_n;
    cluster_broadcast(cm, WK_SCENE, tx, (uint16_t)(p - tx));
    (void)ver;
}

/* 广播相机 + 帧参数：[wid, W, H, anim_t, ver, pos3, fwd3, right3, up3, tan_half, aspect] */
static void cluster_send_cam(ClusterMaster *cm, const Renderer *r, float anim_t, uint32_t ver) {
    uint8_t tx[WK_CAM_SIZE];
    uint8_t *p = tx;
    *p++ = WK_BROADCAST;
    memcpy(p, &r->width, 2);  p += 2;
    memcpy(p, &r->height, 2); p += 2;
    memcpy(p, &anim_t, 4);    p += 4;
    memcpy(p, &ver, 4);       p += 4;
    memcpy(p, &r->cam_pos.x,    12); p += 12;
    memcpy(p, &r->cam_forward.x, 12); p += 12;
    memcpy(p, &r->cam_right.x,  12); p += 12;
    memcpy(p, &r->cam_up.x,     12); p += 12;
    memcpy(p, &r->tan_half, 4); p += 4;
    memcpy(p, &r->aspect,   4); p += 4;
    cluster_broadcast(cm, WK_CAM, tx, WK_CAM_SIZE);
}

/* 帧起始同步：[anim_t, scene_ver] */
static void cluster_send_sync(ClusterMaster *cm, float anim_t, uint32_t ver) {
    uint8_t tx[8];
    memcpy(tx, &anim_t, 4);
    memcpy(tx + 4, &ver, 4);
    cluster_broadcast(cm, WK_SYNC, tx, sizeof(tx));
}

/* ---------- 行块切片调度 ---------- */

/*
 * 把 [0, rh) 行按在线 worker 数切成连续 strip，列全宽 [0, rw)。
 * 余数行数依次分给靠前的 worker；1v1 时整块归唯一 worker。
 */
static void cluster_assign_strips(ClusterMaster *cm, uint32_t seq, uint16_t rw, uint16_t rh) {
    uint8_t n = cm->online_n;
    if (n == 0) return;
    uint16_t base = rh / n;
    uint16_t rem   = rh % n;
    uint16_t y = 0;
    for (uint8_t i = 0; i < WK_MAX_WORKERS; i++) {
        if (cm->slot[i].state != WK_ONLINE) continue;
        uint16_t rows = base + (i < rem ? 1u : 0u);
        WorkerSlot *s = &cm->slot[i];
        s->seq  = seq;
        s->y0   = y;
        s->y1   = y + rows;
        s->px0  = 0;
        s->px1  = rw;
        s->got  = 0;
        s->state = WK_BUSY;
        s->deadline = millis() + CLUSTER_BLOCK_TIMEOUT_MS;
        y += rows;

        uint8_t tx[WK_TASK_SIZE];
        uint8_t *p = tx;
        *p++ = s->id;
        memcpy(p, &seq, 4); p += 4;
        memcpy(p, &s->y0, 2);  p += 2;
        memcpy(p, &s->y1, 2);  p += 2;
        memcpy(p, &s->px0, 2); p += 2;
        memcpy(p, &s->px1, 2); p += 2;
        link_send_frame(&cm->link[s->link], WK_TASK, tx, WK_TASK_SIZE);
    }
}

/* ---------- 上行解析：ACK / BLOCK / LOG ---------- */

/* BLOCK 落位到帧缓冲（RGB565 小端，行优先）。返回解析出的像素数。 */
static uint16_t cluster_place_block(ClusterMaster *cm, const uint8_t *p, uint16_t len,
                                    uint8_t *framebuf, uint16_t rw, uint16_t rh) {
    if (len < WK_BLOCK_HDR_SIZE) return 0;
    uint8_t  wid    = p[0];
    uint32_t seq;  memcpy(&seq, p + 1, 4);
    uint16_t y0, y1, count;
    memcpy(&y0,    p + 5, 2);
    memcpy(&y1,    p + 7, 2);
    memcpy(&count, p + 9, 2);
    p += WK_BLOCK_HDR_SIZE;

    if (wid >= WK_MAX_WORKERS) return 0;
    WorkerSlot *s = &cm->slot[wid];
    if (seq != s->seq) return 0;            /* 旧帧残留块，丢弃 */

    uint16_t avail = (uint16_t)((len - WK_BLOCK_HDR_SIZE) / 2);
    if (count > avail) count = avail;

    for (uint16_t k = 0; k < count; k++) {
        uint16_t py = y0 + (k / (rw));      /* 列全宽，行内顺序填充 */
        uint16_t px = s->px0 + (k % (rw));
        if (py >= y1 || py >= rh || px >= rw) break;
        uint16_t off = (uint32_t)py * rw + px;
        framebuf[off * 2 + 0] = p[k * 2 + 0];
        framebuf[off * 2 + 1] = p[k * 2 + 1];
    }
    s->got += count;
    /* 块内像素数 = 行数 × 列宽；回传满即视为完成 */
    uint16_t total = (uint16_t)((s->y1 - s->y0) * (s->px1 - s->px0));
    if (s->got >= total) s->state = WK_DONE;
    return count;
}

/* 收一帧完整合法帧后的分发（内部）。 */
static void cluster_dispatch(ClusterMaster *cm, uint8_t type, const uint8_t *payload,
                            uint16_t len, uint8_t *framebuf, uint16_t rw, uint16_t rh) {
    if (len == 0) return;
    switch (type) {
    case WK_ACK: {
        if (len >= 1) {
            uint8_t wid = payload[0];
            if (wid < WK_MAX_WORKERS && cm->slot[wid].state == WK_OFFLINE) {
                cm->slot[wid].state = WK_ONLINE;
                cm->online_n++;
            }
        }
        break;
    }
    case WK_BLOCK:
        cluster_place_block(cm, payload, len, framebuf, rw, rh);
        break;
    case WK_LOG:
        /* Worker 日志：第一阶段透传主机日志通道（预留），此处忽略 */
        break;
    default:
        break;
    }
}

/* 单链路逐字节喂入；framebuf/rw/rh 供 BLOCK 落位。返回 1 表示本帧已交付。 */
static uint8_t link_feed(ClusterMaster *cm, ClusterLink *lk, uint8_t b,
                         uint8_t *framebuf, uint16_t rw, uint16_t rh) {
    uint8_t st = lk->st;
    if (st == 0) {
        if (b == RT_MAGIC0) st = 1;
    } else if (st == 1) {
        st = (b == RT_MAGIC1) ? 2 : 0;
    } else if (st == 2) {
        lk->type = b; st = 3;
    } else if (st == 3) {
        lk->len = b; st = 4;
    } else if (st == 4) {
        lk->len |= (uint16_t)b << 8;
        if (lk->len > CLUSTER_MTU) { lk->st = 0; return 0; }
        lk->idx = 0; st = 5;
    } else if (st == 5) {
        if (lk->idx < lk->len) lk->rx[lk->idx++] = b;
        if (lk->idx >= lk->len) st = 6;
    } else if (st == 6) {
        lk->crc_rx = b; st = 7;
    } else if (st == 7) {
        lk->crc_rx |= (uint16_t)b << 8;
        if (rt_crc16(lk->rx, lk->len) == lk->crc_rx) {
            cluster_dispatch(cm, lk->type, lk->rx, lk->len, framebuf, rw, rh);
        }
        lk->st = 0; lk->len = 0; lk->idx = 0; lk->crc_rx = 0;
        return 1;
    } else {
        st = 0;
    }
    lk->st = st;
    return 0;
}

/* 轮询全部链路：读各 UART 可读字节并喂入独立状态机。 */
static void cluster_poll(ClusterMaster *cm, uint8_t *framebuf, uint16_t rw, uint16_t rh) {
    for (uint8_t li = 0; li < CLUSTER_LINKS; li++) {
        ClusterLink *lk = &cm->link[li];
        while (lk->serial->available() > 0) {
            uint8_t b = (uint8_t)lk->serial->read();
            link_feed(cm, lk, b, framebuf, rw, rh);
        }
    }
}

/* 超时检查：BUSY 块超过 deadline 标记回 ONLINE，交由 master 自渲染兜底。
 * 返回仍处于 BUSY（未完成且未超时）的块数；0 表示本帧可聚合结束。 */
static uint8_t cluster_reap_timeouts(ClusterMaster *cm) {
    uint8_t busy = 0;
    uint32_t now = millis();
    for (uint8_t i = 0; i < WK_MAX_WORKERS; i++) {
        WorkerSlot *s = &cm->slot[i];
        if (s->state != WK_BUSY) continue;
        if ((int32_t)(now - s->deadline) >= 0) {
            s->state = WK_ONLINE;   /* 超时降级：该块 master 自己渲 */
            s->got = 0;
        } else {
            busy++;
        }
    }
    return busy;
}

/* 本帧是否全部块已 DONE（在线 worker 的块都回传完整）。 */
static bool cluster_all_done(const ClusterMaster *cm) {
    for (uint8_t i = 0; i < WK_MAX_WORKERS; i++) {
        if (cm->slot[i].state == WK_BUSY) return false;
    }
    return true;
}

#endif /* RT_CLUSTER_MASTER_H */
