# -*- coding: utf-8 -*-
# 诊断：抓 DONE 的 render_us 与 LOG 中的 shadow/refl 射线条数，定位二次射线占比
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
    N = int(sys.argv[5]) if len(sys.argv) > 5 else 5
    ser = Serial(port, 921600, timeout=1)
    time.sleep(1.5)
    evt = queue.Queue()
    rx = LinkReceiver(ser, evt); rx.start()
    ser.write(P.pack_frame(P.CMD_PING, b"")); time.sleep(0.3)

    for _ in range(N):
        ser.reset_input_buffer(); evt.queue.clear()
        t0 = time.perf_counter()
        ser.write(P.pack_render_cmd(w, h, anim_t=0.0, preset=preset, scale=scale))
        render_us = None; log = ""
        done_at = None
        while True:
            try:
                mtype, payload = evt.get(timeout=0.15)
            except queue.Empty:
                break
            if mtype == P.MSG_DONE:
                render_us = struct.unpack(P.FRAME_STAT_FMT, payload)[0]
                done_at = time.perf_counter()
            elif mtype == P.MSG_LOG:
                log = payload.decode("utf-8", "replace")
            # DONE 后留 0.15s 收紧随的 LOG，再退出（板端自主循环会持续出帧，不能无限等）
            if done_at and time.perf_counter() - done_at > 0.12:
                break
        wall = (time.perf_counter() - t0) * 1e3
        print(f"render={render_us/1000:.1f}ms wall={wall:.1f}ms  {log}", flush=True)

    rx.stop(); ser.close()

if __name__ == "__main__":
    main()
