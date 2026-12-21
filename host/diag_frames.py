"""持续读到 DONE，逐帧校验 CRC，统计 HDR/RGB 帧数与坏帧。"""
import os, serial, time, sys, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P

s = serial.Serial("<PORT>", 115200, timeout=2)
time.sleep(1); s.read(4096)
s.write(P.pack_render_cmd(96, 64))
t0 = time.time(); raw = b""
idle = 0
while time.time() - t0 < 10:
    n = s.in_waiting
    if n:
        raw += s.read(n); idle = 0
    else:
        idle += 1
        if b"\x84" in raw and idle > 5: break
        time.sleep(0.01)
s.close()
print("raw bytes", len(raw))

i = 0; hdr_n = rgb_n = bad = 0; done = False
while i + 5 <= len(raw):
    if raw[i] != P.MAGIC0 or raw[i+1] != P.MAGIC1:
        i += 1; continue
    t = raw[i+2]; ln = raw[i+3] | (raw[i+4] << 8)
    if i + 5 + ln + 2 > len(raw):
        print(f"[trunc] type={t:#x} len={ln} at {i}"); break
    body = raw[i+5:i+5+ln]; crc = raw[i+5+ln] | (raw[i+6+ln] << 8)
    ok = P.crc16(body) == crc
    if t == P.MSG_FRAME_HDR: hdr_n += 1
    elif t == P.MSG_PIXELS:
        if ln == 4: hdr_n += 0
        else: rgb_n += 1
    elif t == P.MSG_DONE: done = True
    if not ok:
        bad += 1
        print(f"[CRC BAD] type={t:#x} len={ln}")
    i += 5 + ln + 2
print(f"hdr/pixblk={hdr_n} rgb={rgb_n} bad={bad} done={done}")
