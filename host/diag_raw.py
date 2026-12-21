"""原始字节抓取：打印前两个像素块头帧之后的 hex。"""
import os, serial, time, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P

s = serial.Serial("<PORT>", 115200, timeout=2)
time.sleep(1); s.read(4096)
s.write(P.pack_render_cmd(96, 64))
t0 = time.time(); raw = b""
while time.time() - t0 < 8:
    n = s.in_waiting
    if n: raw += s.read(n)
    if raw.count(bytes([P.MAGIC0, P.MAGIC1])) >= 6: break
    time.sleep(0.02)
s.close()
i = raw.find(bytes([P.MAGIC0, P.MAGIC1, P.MSG_FRAME_HDR]))
seg = raw[i:]
print("seg len", len(seg))
print(seg[:120].hex())
