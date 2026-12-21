# -*- coding: utf-8 -*-
"""收一帧落盘 PPM，统计非黑/主色，核验几何与颜色是否正常。"""
import os, sys, time, queue, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P
from serial import Serial
from raytracer_client import LinkReceiver, FrameAssembler

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "<PORT>"
    w, h = (int(x) for x in sys.argv[2].lower().split("x")) if len(sys.argv) > 2 else (200, 150)
    preset = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    scale = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    ser = Serial(port, 921600, timeout=1)
    time.sleep(1.0)
    ser.reset_input_buffer()                      # 清空堆积的旧像素流
    evt = queue.Queue(); rx = LinkReceiver(ser, evt); rx.start()
    ser.write(P.pack_render_cmd(w, h, 1, 1, 0, 0, 0, 0.0, preset=preset, scale=scale))  # mode=1 取流
    asm = FrameAssembler()
    t0 = time.time()
    counts = {}
    while time.time() - t0 < 8.0:
        try:
            mtype, payload = evt.get(timeout=0.5)
            counts[hex(mtype)] = counts.get(hex(mtype), 0) + 1
        except queue.Empty:
            continue
        if mtype == P.MSG_FRAME_HDR: asm.begin_frame(payload)
        elif mtype == P.MSG_PIXELS: asm.put_block(payload)
        elif mtype == P.MSG_DONE and asm.ready():
            break
        if asm.ready():
            break

    print("counts", counts)
    if not asm.ready():
        print("frame not ready", asm.width, asm.height, asm.arrived); return
    img = bytes(asm.buf)
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "verify_frame.ppm")
    with open(out, "wb") as f:
        f.write(f"P6\n{asm.width} {asm.height}\n255\n".encode()); f.write(img)
    nonblack = sum(1 for i in range(0, len(img), 3) if img[i] or img[i+1] or img[i+2])
    # 粗略主色：红/绿/蓝/灰/白占比
    r = g = b = gray = 0
    for i in range(0, len(img), 3):
        R, G, B = img[i], img[i+1], img[i+2]
        if R > 150 and G < 100 and B < 100: r += 1
        elif B > 150 and R < 100 and G < 140: b += 1
        elif abs(R-G) < 25 and abs(G-B) < 25: gray += 1
        elif R > 180 and G > 180 and B > 180: g += 1
    n = asm.width * asm.height
    print(f"{asm.width}x{asm.height} px={asm.arrived} nonblack={nonblack} ({nonblack/n*100:.0f}%)")
    print(f"red={r/n*100:.1f}% blue={b/n*100:.1f}% gray={gray/n*100:.1f}% white={g/n*100:.1f}%")
    print("saved", out)
    rx.stop(); ser.close()

if __name__ == "__main__": main()
