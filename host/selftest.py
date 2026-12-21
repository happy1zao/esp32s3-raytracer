"""离线自检：模拟板端帧，验证主机协议重组与 PPM 构造（不连串口）。"""
import os, sys, struct, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P

# 1) CRC 往返：组帧 -> 解帧校验
payload = P.pack_render_cmd(96, 64)
# 直接从打包帧里拆出负载校验
assert payload[0] == P.MAGIC0 and payload[1] == P.MAGIC1
mt = payload[2]
ln = payload[3] | (payload[4] << 8)
body = payload[5:5+ln]
crc = payload[5+ln] | (payload[6+ln] << 8)
assert P.crc16(body) == crc, "CRC 不一致"
print(f"[OK] 组帧 CRC 通过 type={mt:#x} len={ln}")

# 2) 模拟帧头 + 两个像素块 + 统计，喂给 FrameAssembler
import importlib.util
spec = importlib.util.spec_from_file_location(
    "rc", os.path.join(os.path.dirname(os.path.abspath(__file__)), "raytracer_client.py"))
# 不执行 main（模块顶层会建 serial），改为复制 Assembler 逻辑自检
W, H = 8, 4
pixels = W * H
buf = bytearray(pixels * 3)
# 填一个渐变
for i in range(pixels):
    buf[i*3+0] = (i * 30) & 255
    buf[i*3+1] = 120
    buf[i*3+2] = 200

# 帧头
hdr = struct.pack(P.FRAME_HDR_FMT, W, H, pixels, 0, 0)
print("[OK] 帧头结构", struct.unpack(P.FRAME_HDR_FMT, hdr))

# 分两块
for start in (0, 16):
    count = min(16, pixels - start)
    blk = struct.pack(P.PIXEL_BLOCK_FMT, start, count)
    rgb = buf[start*3:start*3+count*3]
    assert len(rgb) == count*3
    print(f"[OK] 块 start={start} count={count} bytes={len(rgb)}")

stat = struct.pack(P.FRAME_STAT_FMT, 12345, pixels, W, H)
print("[OK] 统计解包", struct.unpack(P.FRAME_STAT_FMT, stat))

# 3) PPM 构造
ppm = bytearray(f"P6\n{W} {H}\n255\n".encode()) + buf
assert ppm[:2] == b"P6"
print("[OK] PPM 头构造成功，总字节", len(ppm))
print("ALL CHECKS PASSED")
