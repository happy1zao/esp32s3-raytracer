/*
 * rt_cluster_protocol.h - 集群（Master S3 <-> Worker Pico2/RP2350）通信协议定义
 *
 * 与主机 <-> 板端协议（rt_protocol.h）复用同一物理帧框架：
 *   [MAGIC0 0xA5][MAGIC1 0x5A][TYPE u8][LEN u16 LE][PAYLOAD][CRC16 u16 LE]
 *   CRC16 MODBUS poly 0xA001 seed 0xFFFF（复用 rt_crc16）。
 *
 * 本头文件平台无关（不依赖 Arduino.h），Master 固件与 Worker（SDK C）
 * 共用同一套消息号、字段顺序与小端打包口径，避免两侧结构漂移。
 *
 * 角色：
 *   Master = ESP32-S3：持有相机/场景真值，行块切片调度，收 Worker 回传拼帧。
 *   Worker = RP2350 Pico2：缓存场景表 + 相机参数，对分配行块求交着色，回传 RGB565。
 *
 * 序列化约定：
 *   - 全部小端（LE）；float 为 IEEE-754 单精度（f32）。
 *   - 派生量（r2 / inv_r / oc / oc2 / 屏幕 AABB）不传输，Worker 拿到表 + 相机后本地预算。
 *   - 动态球位置由双方用同一轨道参数 + 同一 anim_t 各自 scene_update(t) 推导，不传坐标。
 */
#ifndef RT_CLUSTER_PROTOCOL_H
#define RT_CLUSTER_PROTOCOL_H

#include <stdint.h>

/* ---- Worker 寻址 ---- */
#define WK_BROADCAST   0xFFu   /* 广播地址：下行帧 worker_id 填此值表示对所有 Worker */

/* ---- Master -> Worker（下行；payload 首字节 = worker_id，广播 0xFF） ---- */
#define WK_HELLO       0x10u  /* 探活/握手，payload = [worker_id] */
#define WK_SCENE       0x11u  /* 场景表同步：[worker_id, geom_n, light_n, Geom[], Light[]] */
#define WK_CAM         0x12u  /* 相机 + 帧参数：[worker_id, W,H, anim_t, scene_ver, 相机向量, tan_half, aspect] */
#define WK_TASK        0x13u  /* 任务块：[worker_id, frame_seq, y0,y1, px0,px1] */
#define WK_SYNC        0x14u  /* 帧起始广播：[anim_t, scene_ver] */

/* ---- Worker -> Master（上行） ---- */
#define WK_ACK         0x91u  /* 应答/心跳：[worker_id, scene_ver] */
#define WK_BLOCK       0x92u  /* 像素块：[worker_id, frame_seq, y0,y1,count, rgb565[count]] */
#define WK_LOG         0x9Fu  /* Worker 日志：[worker_id, ascii...] */

/* ---- 场景表项（线上布局，定序无 padding；与 rt_scene.h 字段对齐） ---- */

/* Geom 线上布局（50 字节）：
 *   type u8, center 3f, radius f32, albedo 3f, kind u8, mirror f32,
 *   orbit_r/orbit_w/orbit_phase/spin_w 4f
 * 对应 struct 格式串："<BfffffffBfffff"
 */
#define WK_GEOM_FMT    "<BfffffffBfffff"
#define WK_GEOM_SIZE   50u

/* Light 线上布局（29 字节）：
 *   dir 3f, color 3f, intensity f32, cast_shadow u8
 * 格式串："<fffffffB"
 */
#define WK_LIGHT_FMT   "<fffffffB"
#define WK_LIGHT_SIZE  29u

/* CAM payload 布局：
 *   worker_id u8, W u16, H u16, anim_t f32, scene_ver u32,
 *   cam_pos 3f, forward 3f, right 3f, up 3f, tan_half f32, aspect f32
 * 格式串："<BHHfIffffffffffffff"
 */
#define WK_CAM_FMT     "<BHHfIffffffffffffff"

/* TASK payload 布局：
 *   worker_id u8, frame_seq u32, y0 u16, y1 u16, px0 u16, px1 u16
 * 格式串："<BIHHHH"
 */
#define WK_TASK_FMT    "<BIHHHH"

/* BLOCK 头部（其后紧跟 count 个 RGB565，每像素 2 字节小端）：
 *   worker_id u8, frame_seq u32, y0 u16, y1 u16, count u16
 * 格式串："<BIHHH"
 */
#define WK_BLOCK_HDR_FMT "<BIHHH"

/* ACK payload 布局：worker_id u8, scene_ver u32；格式串 "<BI" */
#define WK_ACK_FMT     "<BI"

/* 线上结构定长（字节），与 worker 侧 Wire* 结构 _Static_assert 对齐 */
#define WK_CAM_SIZE        69u
#define WK_TASK_SIZE       13u
#define WK_BLOCK_HDR_SIZE  11u
#define WK_ACK_SIZE        5u

/* 角色常量（便于两侧代码自描述） */
#define WK_ROLE_MASTER 0
#define WK_ROLE_WORKER 1

/* 在线 Worker 上限（终态 8）；当前 1v2 阶段用 id 0 / 1 */
#define WK_MAX_WORKERS 8u

#endif /* RT_CLUSTER_PROTOCOL_H */
