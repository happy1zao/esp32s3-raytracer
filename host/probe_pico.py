"""只读探测 Pico2 (RP2350) CDC 口当前固件：抓启动 banner / 原始字节，不写数据、不触发命令。

用法: python probe_pico.py <PORT> [秒数]
"""
import sys, time, serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM5"
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 2.5

# 不主动拉 DTR/RTS，避免复位目标板；仅监听
ser = serial.Serial(port, 115200, timeout=1, dsrdtr=False, rtscts=False)
ser.dtr = False
ser.rts = False
time.sleep(0.3)
ser.read(4096)  # 清空缓冲

t0 = time.time()
buf = bytearray()
while time.time() - t0 < secs:
    n = ser.in_waiting
    if n:
        buf += ser.read(n)
    else:
        time.sleep(0.05)

ser.close()
print(f"=== {port} 收到 {len(buf)} 字节 ===")
# 可打印 ASCII
ascii_view = "".join(chr(b) if 32 <= b < 127 else "." for b in buf)
print("ASCII:", ascii_view[:500])
print("HEX  :", buf[:64].hex())
