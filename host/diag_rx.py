"""最小复现：复用客户端 LinkReceiver，直读串口，打印解出的帧类型。"""
import os, sys, time, serial, queue
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rt_protocol as P
from raytracer_client import LinkReceiver

ser = serial.Serial("<PORT>", 115200, timeout=1)
time.sleep(0.8); ser.read(4096)
evt = queue.Queue()
rx = LinkReceiver(ser, evt); rx.start()

ser.write(P.pack_frame(P.CMD_PING))
time.sleep(0.3)
ser.write(P.pack_render_cmd(96, 64))

t0 = time.time()
counts = {}
while time.time() - t0 < 8:
    try:
        mt, pl = evt.get_nowait()
        counts[mt] = counts.get(mt, 0) + 1
        if mt != P.MSG_PIXELS:
            print("FRAME", hex(mt), "len", len(pl), pl[:20])
    except queue.Empty:
        time.sleep(0.02)
print("counts", {hex(k): v for k, v in counts.items()})
rx.stop(); ser.close()
