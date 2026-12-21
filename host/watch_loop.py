# -*- coding: utf-8 -*-
"""监听板端自主循环：统计 DONE 帧间隔（端到端帧率）与 render_us，不主动推命令。"""
import os, sys, time, queue, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P
from serial import Serial
from raytracer_client import LinkReceiver, FrameAssembler

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "<PORT>"
    dur = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
    ser = Serial(port, 921600, timeout=1); time.sleep(1.5)
    evt = queue.Queue(); rx = LinkReceiver(ser, evt); rx.start()
    times, renders, pixels = [], [], 0
    t_end = time.time() + dur
    while time.time() < t_end:
        try: mtype, payload = evt.get(timeout=0.5)
        except queue.Empty: continue
        if mtype == P.MSG_PIXELS: pixels += 1
        elif mtype == P.MSG_DONE:
            renders.append(struct.unpack(P.FRAME_STAT_FMT, payload)[0])
            times.append(time.time())
    rx.stop(); ser.close()
    if len(times) < 2:
        print(f"frames={len(times)} 不足"); return
    gaps = [(times[i]-times[i-1])*1000 for i in range(1, len(times))]
    avg = sum(gaps)/len(gaps)
    ar = sum(renders)/len(renders)/1000
    print(f"frames={len(times)} pixel_msgs={pixels}")
    print(f"frame gap avg={avg:.1f}ms  fps={1000/avg:.1f}  render={ar:.1f}ms")
    print("gap ms:", [f"{g:.0f}" for g in gaps])

if __name__ == "__main__": main()
