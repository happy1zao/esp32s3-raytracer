# -*- coding: utf-8 -*-
"""抓板端 MSG_LOG（blit_us）与 DONE stat，分离渲染/上屏耗时。"""
import os, sys, time, queue, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P
from serial import Serial
from raytracer_client import LinkReceiver, FrameAssembler

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "<PORT>"
    sizes = [tuple(int(x) for x in s.lower().split("x")) for s in sys.argv[2].split(",")] if len(sys.argv) > 2 else [(200,150)]
    N = int(sys.argv[3]) if len(sys.argv) > 3 else 3
    ser = Serial(port, 921600, timeout=1); time.sleep(1.0)
    evt = queue.Queue(); rx = LinkReceiver(ser, evt); rx.start()
    for w, h in sizes:
        blits, renders = [], []
        for _ in range(N):
            ser.reset_input_buffer(); evt.queue.clear()
            ser.write(P.pack_render_cmd(w, h, anim_t=0.0))
            asm = FrameAssembler()
            while True:
                try: mtype, payload = evt.get(timeout=2.0)
                except queue.Empty: break
                if mtype == P.MSG_FRAME_HDR: asm.begin_frame(payload)
                elif mtype == P.MSG_PIXELS: asm.put_block(payload)
                elif mtype == P.MSG_LOG:
                    t = payload.decode("utf-8", "replace")
                    if "blit_us" in t:
                        blits.append(int(t.split("=")[1]))
                elif mtype == P.MSG_DONE:
                    renders.append(struct.unpack(P.FRAME_STAT_FMT, payload)[0]); break
        ar = sum(renders)/len(renders)/1000 if renders else -1
        ab = sum(blits)/len(blits)/1000 if blits else -1
        print(f"{w}x{h}: render={ar:.1f}ms blit={ab:.1f}ms sum={ar+ab:.1f}ms fps={1000/(ar+ab):.1f}", flush=True)
    rx.stop(); ser.close()

if __name__ == "__main__": main()
