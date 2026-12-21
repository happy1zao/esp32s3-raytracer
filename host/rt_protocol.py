"""
rt_protocol.py - 电脑主机侧协议定义（与固件 rt_protocol.h 对齐）

帧格式（小端）：
  [MAGIC0 0xA5][MAGIC1 0x5A][TYPE u8][LEN u16 LE][PAYLOAD LEN 字节][CRC16 u16 LE]
"""
import struct

MAGIC0 = 0xA5
MAGIC1 = 0x5A

# 主机 -> 板端
CMD_PING   = 0x01
CMD_RENDER = 0x02
CMD_STOP   = 0x03

# 板端 -> 主机
MSG_PONG      = 0x81
MSG_FRAME_HDR = 0x82
MSG_PIXELS    = 0x83
MSG_DONE      = 0x84
MSG_LOG       = 0x8F

# 结构体格式（小端，与 C 端 pack 对齐）
# RenderCmd: u16 w, u16 h, u8 samples, u8 mode, u8[2] reserved,
#            i16 yaw, i16 pitch, i32 cam_dist, f32 anim_t  -> 20 字节
RENDER_CMD_FMT = "<HHBB2shhif"
FRAME_HDR_FMT  = "<HHHBB I"     # FrameHdr: w,h,pixel_count,format,reserved,frame_seq
FRAME_STAT_FMT = "<IIHH"       # FrameStat: render_us, rays, w, h
PIXEL_BLOCK_FMT = "<HH"        # PixelBlock: start, count（仅块头帧）

# 像素格式（FrameHdr.format）
FMT_RGB888 = 0
FMT_RGB565 = 1

# 每像素字节数（按格式）
PIX_BYTES = {FMT_RGB888: 3, FMT_RGB565: 2}

RENDER_CMD_SIZE = struct.calcsize(RENDER_CMD_FMT)
FRAME_HDR_SIZE  = struct.calcsize(FRAME_HDR_FMT)
FRAME_STAT_SIZE = struct.calcsize(FRAME_STAT_FMT)
PIXEL_BLOCK_SIZE = struct.calcsize(PIXEL_BLOCK_FMT)


def crc16(data: bytes) -> int:
    """CRC16-CCITT（MODBUS 多项式 0xA001，与板端 rt_crc16 一致）。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def decode565(pixel: int) -> tuple:
    """RGB565（16bit）解到 8bit RGB：R5 G6 B5。"""
    r = (pixel >> 11) & 0x1F
    g = (pixel >> 5) & 0x3F
    b = pixel & 0x1F
    return ((r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2))


def pack_frame(msg_type: int, payload: bytes = b"") -> bytes:
    """组一帧：头 + 负载 + CRC（长度小端）。"""
    hdr = struct.pack("<BBBH", MAGIC0, MAGIC1, msg_type, len(payload))
    crc = struct.pack("<H", crc16(payload))
    return hdr + payload + crc


def pack_render_cmd(width: int, height: int, samples: int = 1,
                    mode: int = 0, yaw: int = 0, pitch: int = 0,
                    cam_dist: int = 0, anim_t: float = 0.0,
                    preset: int = 0, scale: int = 0) -> bytes:
    """打包 CMD_RENDER 命令。
    preset: 0=classic, 1=arena（reserved[0]）；
    scale: 渲染分辨率缩放档 0=1:1,1=1/2,2=1/4（reserved[1]）。"""
    reserved = bytes([preset & 0xFF, scale & 0xFF])
    payload = struct.pack(RENDER_CMD_FMT,
                          width, height, samples, mode, reserved,
                          yaw, pitch, cam_dist, anim_t)
    return pack_frame(CMD_RENDER, payload)
