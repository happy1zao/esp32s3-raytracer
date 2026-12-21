# -*- coding: utf-8 -*-
# 对比两种 samples 配置下的整帧像素差异，验证 AABB 剔除不改变画面（不漏球）。
import os, sys, time, queue, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P
from serial import Serial
from raytracer_client import LinkReceiver, FrameAssembler

def grab(ser, evt, w, h, preset, scale, samples):
    ser.reset_input_buffer(); evt.queue.clear()
    asm = FrameAssembler()
    ser.write(P.pack_render_cmd(w, h, samples=samples, mode=1, anim_t=0.0,
                                preset=preset, scale=scale))
    t0 = time.time()
    while time.time() - t0 < 8.0:
        try:
            mtype, payload = evt.get(timeout=0.5)
        except queue.Empty:
            continue
        if mtype == P.MSG_FRAME_HDR: asm.begin_frame(payload)
        elif mtype == P.MSG_PIXELS: asm.put_block(payload)
        elif mtype == P.MSG_DONE and asm.ready():
            break
        if asm.ready():
            break
    return bytes(asm.buf) if asm.ready() else None

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "<PORT>"
    size = sys.argv[2] if len(sys.argv) > 2 else "240x180"
    preset = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    scale = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    s1 = int(sys.argv[5]) if len(sys.argv) > 5 else 0
    s2 = int(sys.argv[6]) if len(sys.argv) > 6 else 8
    w, h = (int(x) for x in size.lower().split("x"))
    ser = Serial(port, 921600, timeout=1); time.sleep(1.0)
    evt = queue.Queue(); rx = LinkReceiver(ser, evt); rx.start()

    a = grab(ser, evt, w, h, preset, scale, s1)
    b = grab(ser, evt, w, h, preset, scale, s2)
    if not a or not b:
        print("frame missing", len(a) if a else 0, len(b) if b else 0); return
    n = w*h
    diff = 0; maxd = 0; sse = 0
    for i in range(n):
        for k in range(3):
            d = abs(a[i*3+k]-b[i*3+k]);
            if d: diff += 1
            if d > maxd: maxd = d
            sse += d*d
    print(f"px={n} diff_channels={diff} ({diff/(n*3)*100:.2f}%) maxchan={maxd} rmse={ (sse/(n*3))**0.5:.2f}")
    rx.stop(); ser.close()

if __name__ == "__main__":
    main()
