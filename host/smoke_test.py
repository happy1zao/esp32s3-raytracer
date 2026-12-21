"""无头联调：连接 ESP32，请求一帧 96x64，重组后保存 PPM 并打印统计。

解析采用累积缓冲 + 状态机，可跨串口分包重组，避免一次性切片越界。
"""
import os, sys, time, struct, serial
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P

port = sys.argv[1] if len(sys.argv) > 1 else "<PORT>"
s = serial.Serial(port, 115200, timeout=2)
time.sleep(1.0); s.read(4096)

s.write(P.pack_render_cmd(96, 64))

hdr = None; buf = bytearray(6144 * 3); stat = None
pend_start = 0; pend_count = 0
st = 0; ftype = 0; flen = 0; fidx = 0; fpayload = bytearray(); fcrc = 0
raw = b""
t0 = time.time(); idle = 0

def handle(t, body):
    global hdr, stat, pend_start, pend_count
    if t == P.MSG_FRAME_HDR:
        hdr = struct.unpack(P.FRAME_HDR_FMT, body)
    elif t == P.MSG_PIXELS:
        if len(body) == P.PIXEL_BLOCK_SIZE:
            pend_start, pend_count = struct.unpack(P.PIXEL_BLOCK_FMT, body)
        else:
            off = pend_start * 3
            buf[off:off+len(body)] = body
    elif t == P.MSG_DONE:
        stat = struct.unpack(P.FRAME_STAT_FMT, body)
    elif t == P.MSG_LOG:
        print("LOG", body.decode("utf-8", "replace"))

while time.time() - t0 < 10:
    n = s.in_waiting
    if n:
        raw += s.read(n); idle = 0
    else:
        idle += 1
        if stat and idle > 5: break
        time.sleep(0.01)

    i = 0
    while i < len(raw):
        b = raw[i]
        if st == 0:
            if b == P.MAGIC0: st = 1
        elif st == 1:
            st = 2 if b == P.MAGIC1 else 0
        elif st == 2:
            ftype = b; st = 3
        elif st == 3:
            flen = b; st = 4
        elif st == 4:
            flen |= b << 8; fidx = 0
            fpayload = bytearray(flen); st = 5
        elif st == 5:
            fpayload[fidx] = b; fidx += 1
            if fidx >= flen: st = 6
        elif st == 6:
            fcrc = b; st = 7
        elif st == 7:
            fcrc |= b << 8
            if P.crc16(bytes(fpayload)) == fcrc:
                handle(ftype, bytes(fpayload))
            st = 0
        i += 1
    raw = b""

s.close()
if not hdr or not stat:
    print("FAIL: 未收到完整帧"); sys.exit(1)

w, h, pc, fmt, _ = hdr
img = buf[:pc*3]
render_us, rays, rw, rh = stat
print(f"HDR {w}x{h} px={pc}  STAT render={render_us/1000:.2f}ms rays={rays}")

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "frame_test.ppm")
with open(out, "wb") as f:
    f.write(f"P6\n{w} {h}\n255\n".encode()); f.write(img)
print("saved", out, "bytes", len(img))
