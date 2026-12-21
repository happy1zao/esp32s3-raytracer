# -*- coding: utf-8 -*-
import os, sys, time, queue, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P
from serial import Serial
from raytracer_client import LinkReceiver, FrameAssembler

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "<PORT>"
    sizes = [tuple(int(x) for x in s.lower().split("x")) for s in sys.argv[2].split(",")] if len(sys.argv) > 2 else [(160,120),(200,150),(240,180)]
    N = int(sys.argv[3]) if len(sys.argv) > 3 else 4
    preset = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    scale = int(sys.argv[5]) if len(sys.argv) > 5 else 0
    ser = Serial(port, 921600, timeout=1)
    time.sleep(1.5)
    evt = queue.Queue()
    rx = LinkReceiver(ser, evt); rx.start()
    ser.write(P.pack_frame(P.CMD_PING, b"")); time.sleep(0.3)

    def run(w, h):
        rt, wall, hdr = [], [], []
        for _ in range(N):
            ser.reset_input_buffer(); evt.queue.clear()
            t0 = time.perf_counter()
            ser.write(P.pack_render_cmd(w, h, anim_t=0.0, preset=preset, scale=scale))
            asm = FrameAssembler()
            render_us = None
            while True:
                try:
                    mtype, payload = evt.get(timeout=2.0)
                except queue.Empty:
                    break
                if mtype == P.MSG_FRAME_HDR:
                    asm.begin_frame(payload)
                    hdr.append((asm.width, asm.height))
                elif mtype == P.MSG_PIXELS:
                    asm.put_block(payload)
                elif mtype == P.MSG_DONE:
                    render_us = struct.unpack(P.FRAME_STAT_FMT, payload)[0]
                    break
            if render_us is not None:
                rt.append(render_us); wall.append((time.perf_counter()-t0)*1e6)
        ar = sum(rt)/len(rt)/1000 if rt else -1
        aw = sum(wall)/len(wall)/1000 if wall else -1
        print(f"[preset={preset} scale={scale}] {w}x{h}: render={ar:.1f}ms  wall={aw:.1f}ms  nonrender={aw-ar:.1f}ms  hdr={hdr[:2]}  n={len(rt)}", flush=True)

    for w, h in sizes: run(w, h)
    rx.stop(); ser.close()

if __name__ == "__main__": main()
