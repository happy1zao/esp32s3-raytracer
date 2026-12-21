"""原始字节审计：发 PING + RENDER，抓全部字节，逐帧解析并标记 CRC 好坏。"""
import os, serial, time, sys, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P

ser = serial.Serial("<PORT>", 115200, timeout=1)
time.sleep(0.8); ser.read(4096)
ser.write(P.pack_frame(P.CMD_PING)); time.sleep(0.3)
ser.write(P.pack_render_cmd(96, 64))

t0 = time.time(); raw = b""
while time.time() - t0 < 8:
    n = ser.in_waiting
    if n: raw += ser.read(n)
    if b"\x84" in raw: break
    time.sleep(0.02)
ser.close()
print("raw bytes", len(raw))

i = 0; good = {}; bad = 0
while i + 5 <= len(raw):
    if raw[i] != P.MAGIC0 or raw[i+1] != P.MAGIC1:
        i += 1; continue
    t = raw[i+2]; ln = raw[i+3] | (raw[i+4] << 8)
    if i + 5 + ln + 2 > len(raw):
        print(f"[trunc] type={t:#x} len={ln} at {i}"); break
    body = raw[i+5:i+5+ln]; crc = raw[i+5+ln] | (raw[i+6+ln] << 8)
    ok = P.crc16(body) == crc
    good[hex(t)] = good.get(hex(t), 0) + (1 if ok else 0)
    if not ok: bad += 1
    if t != P.MSG_PIXELS:
        print(f"type={t:#x} len={ln:4d} crc={'OK' if ok else 'BAD'}")
    i += 5 + ln + 2
print("good", good, "bad", bad)
