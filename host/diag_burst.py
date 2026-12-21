"""确定性连发：复位后立即 PING + RENDER，主机状态机逐帧打印类型/CRC/长度。"""
import os, serial, time, sys, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P

ser = serial.Serial("<PORT>", 115200, timeout=1)
time.sleep(1.2); ser.read(4096)

# 两条命令背靠背写入（模拟客户端 after 调度，板子 loop 间到达）
ser.write(P.pack_frame(P.CMD_PING))
time.sleep(0.05)
ser.write(P.pack_render_cmd(96, 64))

t0 = time.time(); raw = b""
while time.time() - t0 < 8:
    n = ser.in_waiting
    if n: raw += ser.read(n)
    if b"\x84" in raw: break
    time.sleep(0.01)
ser.close()

i = 0; frames = []
while i + 5 <= len(raw):
    if raw[i] != P.MAGIC0 or raw[i+1] != P.MAGIC1:
        i += 1; continue
    t = raw[i+2]; ln = raw[i+3] | (raw[i+4] << 8)
    if i + 5 + ln + 2 > len(raw):
        frames.append(("trunc", t, ln)); break
    body = raw[i+5:i+5+ln]; crc = raw[i+5+ln] | (raw[i+6+ln] << 8)
    ok = P.crc16(body) == crc
    frames.append((hex(t), ln, "OK" if ok else "BAD", body[:8].hex()))
    i += 5 + ln + 2

for f in frames: print(f)
print("raw bytes", len(raw))
