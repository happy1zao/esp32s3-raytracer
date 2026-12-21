"""诊断：逐块打印收到的块头帧 / RGB 帧，定位回传错位。"""
import os, serial, time, struct, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P

s = serial.Serial("<PORT>", 115200, timeout=2)
time.sleep(1); s.read(4096)
s.write(P.pack_render_cmd(96, 64))

hdr = None; stat = None; pend = None; t0 = time.time()
n_blocks = 0
while time.time() - t0 < 10:
    n = s.in_waiting
    if n == 0: time.sleep(0.02); continue
    data = s.read(n); i = 0
    while i < len(data):
        if data[i] != P.MAGIC0: i += 1; continue
        if i + 1 >= len(data) or data[i+1] != P.MAGIC1: i += 1; continue
        t = data[i+2]; ln = data[i+3] | (data[i+4] << 8)
        if i + 5 + ln + 2 > len(data): i += 1; continue
        body = data[i+5:i+5+ln]; crc = data[i+5+ln] | (data[i+6+ln] << 8)
        if P.crc16(body) == crc:
            if t == P.MSG_FRAME_HDR: hdr = struct.unpack(P.FRAME_HDR_FMT, body)
            elif t == P.MSG_PIXELS:
                if ln == P.PIXEL_BLOCK_SIZE:
                    pend = struct.unpack(P.PIXEL_BLOCK_FMT, body)
                    print(f"HDR-BLK start={pend[0]} count={pend[1]}")
                else:
                    n_blocks += 1
                    print(f"RGB-BLK start={pend[0] if pend else -1} rblen={len(body)} "
                          f"first={tuple(body[:3])} max={max(body)}")
            elif t == P.MSG_DONE: stat = struct.unpack(P.FRAME_STAT_FMT, body)
            elif t == P.MSG_LOG:
                print("LOG", body.decode("utf-8", "replace"))
        i += 5 + ln + 2
    if stat: break
s.close()
print("hdr", hdr, "stat", stat, "rgb blocks", n_blocks)
