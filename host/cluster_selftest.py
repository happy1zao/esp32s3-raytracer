"""集群协议自测：模拟 Master 打包、Worker 解包，校验字段对齐与 CRC。

不接硬件，纯本地 struct/CRC 自检；后续协议改动后跑一遍防两侧漂移。
用法: python cluster_selftest.py
"""
import os, sys, struct

# 与 firmware/common/rt_cluster_protocol.h 对齐的格式串
FMT_GEOM  = "<BfffffffBfffff"
FMT_LIGHT = "<fffffffB"
FMT_CAM   = "<BHHfIffffffffffffff"
FMT_TASK  = "<BIHHHH"
FMT_BLOCK = "<BIHHH"
FMT_ACK   = "<BI"

WK_HELLO, WK_SCENE, WK_CAM, WK_TASK, WK_SYNC = 0x10, 0x11, 0x12, 0x13, 0x14
WK_ACK, WK_BLOCK, WK_LOG = 0x91, 0x92, 0x9F


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else crc >> 1
    return crc & 0xFFFF


def pack_frame(type_: int, payload: bytes) -> bytes:
    n = len(payload)
    crc = crc16(payload)
    return (bytes([0xA5, 0x5A, type_, n & 0xFF, (n >> 8) & 0xFF])
            + payload + bytes([crc & 0xFF, (crc >> 8) & 0xFF]))


def parse_frame(frame: bytes):
    assert frame[0] == 0xA5 and frame[1] == 0x5A
    t = frame[2]
    n = frame[3] | (frame[4] << 8)
    payload = frame[5:5 + n]
    crc_rx = frame[5 + n] | (frame[6 + n] << 8)
    assert crc16(payload) == crc_rx, "CRC mismatch"
    return t, payload


def feq_tuple(a, b, int_idx=(), tol=1e-6):
    """整数字段精确比，浮点字段按 float32 往返容差比。"""
    assert len(a) == len(b)
    for i, (x, y) in enumerate(zip(a, b)):
        if i in int_idx:
            assert x == y, f"int field {i} mismatch {x}!={y}"
        else:
            assert abs(x - y) <= tol, f"float field {i} mismatch {x}!={y}"


def main():
    # --- Geom 样例（对齐 rt_scene.h 字段顺序）---
    geom = (1, 0.0, 1.0, 0.0, 0.6, 0.9, 0.2, 0.1, 2, 0.85,
            1.2, 0.7, 0.3, 0.5)
    light = ((0.4, 0.8, 0.5), (1.0, 1.0, 1.0), 1.2, 1)
    # 展平 Light: dir3 + color3 + intensity + cast_shadow
    light_flat = light[0] + light[1] + (light[2], light[3])

    g_b = struct.pack(FMT_GEOM, *geom)
    l_b = struct.pack(FMT_LIGHT, *light_flat)
    assert len(g_b) == 50, len(g_b)
    assert len(l_b) == 29, len(l_b)

    # SCENE payload: [id, gn, ln, Geom..., Light...]
    scene_payload = bytes([0, 1, 1]) + g_b + l_b
    t, p = parse_frame(pack_frame(WK_SCENE, scene_payload))
    off = 0
    wid, gn, ln = p[off], p[off + 1], p[off + 2]; off += 3
    g2 = struct.unpack_from(FMT_GEOM, p, off); off += 50
    l2 = struct.unpack_from(FMT_LIGHT, p, off)
    feq_tuple(g2, geom, int_idx=(0, 8))
    feq_tuple(l2, light_flat)
    print("SCENE  OK  geom_n=%d light_n=%d" % (gn, ln))

    # CAM
    cam_vals = (0, 240, 180, 1.5, 7,
                0.0, 0.0, 4.0, -0.3, 0.0, -0.95, 1.0, 0.0, 0.0,
                0.0, 1.0, 0.0, 0.6, 1.333)
    cam_payload = struct.pack(FMT_CAM, *cam_vals)
    t, p = parse_frame(pack_frame(WK_CAM, cam_payload))
    c2 = struct.unpack(FMT_CAM, p)
    feq_tuple(c2, cam_vals, int_idx=(0, 1, 2, 4))
    print("CAM    OK  %dx%d ver=%d" % (c2[1], c2[2], c2[4]))

    # TASK
    task_payload = struct.pack(FMT_TASK, 0, 1234, 40, 90, 0, 240)
    t, p = parse_frame(pack_frame(WK_TASK, task_payload))
    assert struct.unpack(FMT_TASK, p) == (0, 1234, 40, 90, 0, 240)
    print("TASK   OK  seq=%d y[%d,%d) x[%d,%d)" % (1234, 40, 90, 0, 240))

    # BLOCK 头 + 2 像素 RGB565
    count = 2
    px = struct.pack("<HH", 0xF800, 0x07E0)
    block_payload = struct.pack(FMT_BLOCK, 0, 1234, 40, 41, count) + px
    t, p = parse_frame(pack_frame(WK_BLOCK, block_payload))
    hdr = struct.unpack(FMT_BLOCK, p[:struct.calcsize(FMT_BLOCK)])
    assert hdr == (0, 1234, 40, 41, count)
    assert struct.unpack("<HH", p[struct.calcsize(FMT_BLOCK):]) == (0xF800, 0x07E0)
    print("BLOCK  OK  count=%d" % count)

    # ACK
    ack_payload = struct.pack(FMT_ACK, 0, 7)
    t, p = parse_frame(pack_frame(WK_ACK, ack_payload))
    assert struct.unpack(FMT_ACK, p) == (0, 7)
    print("ACK    OK  ver=7")

    print("\nall cluster protocol checks passed.")


if __name__ == "__main__":
    main()
