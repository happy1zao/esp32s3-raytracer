# -*- coding: utf-8 -*-
# A/B 成本分离：samples 位0=关阴影, 位1=关反射，对比四种组合 render_us
import os, sys, time, queue, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P
from serial import Serial
from raytracer_client import LinkReceiver

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "<PORT>"
    size = sys.argv[2] if len(sys.argv) > 2 else "240x180"
    preset = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    scale = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    w, h = (int(x) for x in size.lower().split("x"))
    N = int(sys.argv[5]) if len(sys.argv) > 5 else 6
    ser = Serial(port, 921600, timeout=1)
    time.sleep(1.5)
    evt = queue.Queue()
    rx = LinkReceiver(ser, evt); rx.start()
    ser.write(P.pack_frame(P.CMD_PING, b"")); time.sleep(0.3)

    cases = [(0, "开AABB剔除"), (8, "关AABB剔除"),
             (4, "跳过几何(骨架)"), (7, "骨架+全关")]
    for samples, label in cases:
        rts = []
        for _ in range(N):
            ser.reset_input_buffer(); evt.queue.clear()
            ser.write(P.pack_render_cmd(w, h, samples=samples, anim_t=0.0,
                                        preset=preset, scale=scale))
            render_us = None
            while True:
                try:
                    mtype, payload = evt.get(timeout=2.0)
                except queue.Empty:
                    break
                if mtype == P.MSG_DONE:
                    render_us = struct.unpack(P.FRAME_STAT_FMT, payload)[0]
                    break
            if render_us is not None:
                rts.append(render_us)
        avg = sum(rts)/len(rts)/1000 if rts else -1
        print(f"samples={samples} {label:14s} render={avg:.1f}ms  n={len(rts)}", flush=True)

    rx.stop(); ser.close()

if __name__ == "__main__":
    main()
