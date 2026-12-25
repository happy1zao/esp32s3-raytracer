# -*- coding: utf-8 -*-
"""cluster_watch.py - 集群联调观测：同时监听 S3 master 串口与两块 worker 的 USB CDC 日志。

用途：接线后一次看清握手（HELLO/ACK）、场景/相机/同步下发、任务下发与块回传，
     不必在三个串口窗口间来回切。只读，不向任何板下发命令、不触发复位。

用法:
    python host/cluster_watch.py --s3 COM6 --w0 COM7 --w1 COM8 --dur 12
    # 只监听一块 worker 时可省略 --w1；某口不存在则跳过。

串口口径:
    S3 master UART0 = 921600；worker USB CDC 日志口 = 115200（USB 全速，波特率仅占位）。
"""
import argparse
import sys
import threading
import time
import serial


def _read_tagged(label: str, port: str, baud: int, dur: float, sink: list):
    """单口线程：按换行切行，带时间戳标签投递到 sink。"""
    try:
        ser = serial.Serial(port, baud, timeout=1, dsrdtr=False, rtscts=False)
        ser.dtr = False
        ser.rts = False
    except Exception as e:  # 口不存在/被占用
        sink.append(f"[{label}] open failed: {e}")
        return
    sink.append(f"[{label}] {port} opened @{baud}")
    buf = bytearray()
    t0 = time.time()
    try:
        while time.time() - t0 < dur:
            n = ser.in_waiting
            if n:
                buf += ser.read(n)
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    line = line.replace(b"\r", b"").decode("ascii", "replace").strip()
                    if line:
                        sink.append(f"[{label} {time.time()-t0:6.2f}s] {line}")
            else:
                time.sleep(0.03)
        tail = buf.replace(b"\r", b"").decode("ascii", "replace").strip()
        if tail:
            sink.append(f"[{label} {time.time()-t0:6.2f}s] {tail}")
    finally:
        ser.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--s3", default="COM6", help="S3 master UART0 口")
    ap.add_argument("--w0", default="COM7", help="worker0 USB CDC 口")
    ap.add_argument("--w1", default="", help="worker1 USB CDC 口（可空）")
    ap.add_argument("--dur", type=float, default=12.0, help="监听时长（秒）")
    args = ap.parse_args()

    jobs = [("S3", args.s3, 921600)]
    if args.w0:
        jobs.append(("W0", args.w0, 115200))
    if args.w1:
        jobs.append(("W1", args.w1, 115200))

    sink = []
    threads = []
    for label, port, baud in jobs:
        t = threading.Thread(target=_read_tagged, args=(label, port, baud, args.dur, sink),
                             daemon=True)
        t.start()
        threads.append(t)

    seen = 0
    t_end = time.time() + args.dur
    while time.time() < t_end:
        while seen < len(sink):
            print(sink[seen], flush=True)
            seen += 1
        time.sleep(0.05)
    while seen < len(sink):
        print(sink[seen], flush=True)
        seen += 1


if __name__ == "__main__":
    main()
