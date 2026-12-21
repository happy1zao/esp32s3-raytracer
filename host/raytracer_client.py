"""
raytracer_client.py - 电脑主机实时显示客户端

功能：
  - 串口连接 ESP32-S3（默认 auto 自动探测，可命令行覆盖）；
  - 后台线程按协议状态机接收帧，重组一整幅 RGB888 图像；
  - tkinter 小窗口实时刷新，状态栏显示分辨率 / 板端渲染耗时 / 射线数 / FPS；
  - 可选连续渲染（循环下发 CMD_RENDER），默认单帧 + 手动刷新。

用法：
  python raytracer_client.py                 # 自动探测端口，96x64 单帧
  python raytracer_client.py --port <PORT> --size 128x96 --loop
  python raytracer_client.py --list-ports
"""
import argparse
import queue
import struct
import sys
import threading
import time
from collections import deque

import serial
import serial.tools.list_ports

import rt_protocol as P


class LinkReceiver(threading.Thread):
    """后台串口接收线程：解析帧 -> 投递事件队列，并唤醒主线程刷新。"""

    def __init__(self, ser: serial.Serial, evt: queue.Queue, wake=None):
        super().__init__(daemon=True)
        self.ser = ser
        self.evt = evt
        self.wake = wake          # 可回调：主线程入口（root.after_idle）
        self._stop = threading.Event()
        self._state = 0
        self._type = 0
        self._len = 0
        self._idx = 0
        self._payload = bytearray()
        self._crc = 0

    def stop(self):
        self._stop.set()

    def _reset(self):
        self._state = 0
        self._len = 0
        self._idx = 0
        self._payload = bytearray()

    def run(self):
        while not self._stop.is_set():
            n = self.ser.in_waiting
            if n == 0:
                time.sleep(0.005)
                continue
            chunk = self.ser.read(n)
            for b in chunk:
                self._feed(b)
            # 有事件投递后，唤醒主线程；隔离桌面下周期 after 定时器可能被抑制，
            # 因此这里主动回主线程调度一次，而不是空等定时回调。
            if self.wake and not self.evt.empty():
                try:
                    self.wake()
                except Exception:
                    pass

    def _feed(self, b: int):
        # 状态：0 MAGIC0 · 1 MAGIC1 · 2 TYPE · 3 LEN低 · 4 LEN高 ·
        #       5 负载 · 6 CRC低 · 7 CRC高。每字节只在当前状态上处理，
        #       推进到下一状态由后续字节进入，避免同一 elif 链跨级跳。
        cur = self._state
        if cur == 0:
            if b == P.MAGIC0: self._state = 1
        elif cur == 1:
            self._state = 2 if b == P.MAGIC1 else 0
        elif cur == 2:
            self._type = b; self._state = 3
        elif cur == 3:
            self._len = b; self._state = 4
        elif cur == 4:
            self._len |= b << 8
            if self._len > 1024:
                self._reset(); return
            self._idx = 0
            self._payload = bytearray(self._len)
            self._state = 5 if self._len else 6   # 空负载无负载字节，直接进 CRC 低
        elif cur == 5:
            if self._idx >= self._len:
                self._reset(); return
            self._payload[self._idx] = b; self._idx += 1
            if self._idx >= self._len: self._state = 6
        elif cur == 6:
            self._crc = b; self._state = 7
        elif cur == 7:
            self._crc |= b << 8
            payload = bytes(self._payload)
            if P.crc16(payload) == self._crc:
                self.evt.put((self._type, payload))
            else:
                self.evt.put(("CRC_ERR", self._type))
            self._reset()


class FrameAssembler:
    """按帧头 + 像素块重组当前帧。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.width = 0
        self.height = 0
        self.pixels = 0
        self.fmt = P.FMT_RGB888
        self.buf = bytearray()
        self.arrived = 0
        self.frame_seq = 0
        # 待写像素块：上一块头帧记录的 start / count（下一个 RGB 帧落地）
        self.pending_start = 0
        self.pending_count = 0
        self._header_next = False

    def begin_frame(self, payload: bytes):
        w, h, pc, fmt, _res, seq = struct.unpack(P.FRAME_HDR_FMT, payload)
        self.reset()
        self.width, self.height, self.pixels = w, h, pc
        self.fmt = fmt
        self.frame_seq = seq
        # 主机内部缓冲恒为 RGB888（3 字节/px），565 在写入时解码
        self.buf = bytearray(pc * 3)

    def put_block(self, payload: bytes):
        """块头帧（4B）与像素帧（2B/px @565，3B/px @888）成对到达，类型同为 MSG_PIXELS。"""
        if len(payload) == P.PIXEL_BLOCK_SIZE:
            # 块头帧：记录起点与像素数，等待紧随的像素帧
            self.pending_start, self.pending_count = struct.unpack(
                P.PIXEL_BLOCK_FMT, payload)
            self._header_next = True
            return
        if self.arrived >= self.pixels:
            return  # 本帧像素已收齐，忽略跨帧残留块
        if self.fmt == P.FMT_RGB565:
            # RGB565：按 16bit 解码到 8bit RGB
            px = self.pending_start
            for i in range(0, len(payload), 2):
                c = payload[i] | (payload[i + 1] << 8)
                r, g, b = P.decode565(c)
                off = px * 3
                self.buf[off:off + 3] = (r, g, b)
                px += 1
        else:
            off = self.pending_start * 3
            self.buf[off:off + len(payload)] = payload
        self.arrived += self.pending_count
        self._header_next = False

    def ready(self) -> bool:
        return self.pixels > 0 and self.arrived >= self.pixels


def list_ports():
    for p in serial.tools.list_ports.comports():
        print(f"{p.device}\t{p.description}")


def auto_port() -> str:
    """自动挑选乐鑫 ESP32 串口（VID 303A）；没有则回退第一个可用口。"""
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if p.vid == 0x303A:
            return p.device
    if ports:
        return ports[0].device
    raise RuntimeError("未发现可用串口")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="auto", help="串口，auto=自动探测乐鑫设备")
    ap.add_argument("--size", default="200x150", help="WxH（下发分辨率，板端按帧头回传）")
    ap.add_argument("--loop", action="store_true", help="连续渲染（动画）")
    ap.add_argument("--stream", action="store_true",
                    help="开启像素回传到窗口；默认纯屏演示（板端自主上屏，不走串口像素流）")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--scale", type=int, default=3, help="画布整数放大倍数")
    ap.add_argument("--preset", type=int, default=0,
                    help="场景预设：0=classic 三球，1=arena 六球双光")
    ap.add_argument("--render-scale", type=int, default=0,
                    help="板端渲染分辨率缩放：0=1:1,1=1/2,2=1/4（低分辨率上采样提速）")
    ap.add_argument("--list-ports", action="store_true")
    args = ap.parse_args()

    if args.list_ports:
        list_ports(); return

    try:
        w, h = (int(x) for x in args.size.lower().split("x"))
    except ValueError:
        print("size 格式应为 WxH，例如 160x120"); sys.exit(1)

    port = auto_port() if args.port == "auto" else args.port
    print(f"[host] 串口 {port} @ {args.baud}")
    ser = serial.Serial(port, args.baud, timeout=1)
    evt = queue.Queue()

    asm = FrameAssembler()
    latest = {"img": None, "stat": None, "fps": 0.0, "w": 0, "h": 0}
    frames = deque(maxlen=30)
    anim = {"t": 0.0, "seq": 0}

    # ---- tkinter UI ----
    import tkinter as tk
    from tkinter import messagebox

    root = tk.Tk()
    root.title("ESP32-S3 Raytracer (microGPU)")
    root.configure(bg="#0b1618")

    scale = args.scale
    canvas = tk.Canvas(root, width=w * scale, height=h * scale,
                       bg="#000", highlightthickness=1,
                       highlightbackground="#1f3a3d")
    canvas.pack(padx=10, pady=10)

    status = tk.Label(root, text="连接中…", fg="#5ff2e0", bg="#0b1618",
                      font=("Consolas", 10), anchor="w")
    status.pack(fill="x", padx=10)

    img_ref = {"photo": None}
    canvas_size = {"w": w, "h": h}

    def send_render():
        # 动画时间随帧递增；板端据此更新动态球位置；mode=1 才回传像素到窗口
        anim["t"] += 1.0 / 25.0
        mode = 1 if args.stream else 0
        ser.write(P.pack_render_cmd(w, h, 1, mode, 0, 0, 0, anim["t"],
                                    preset=args.preset, scale=args.render_scale))

    def ensure_canvas(nw, nh):
        """板端帧头分辨率变化时，调整画布尺寸。"""
        if nw != canvas_size["w"] or nh != canvas_size["h"]:
            canvas_size["w"], canvas_size["h"] = nw, nh
            canvas.config(width=nw * scale, height=nh * scale)

    def poll_events():
        drained = 0
        try:
            while True:
                msg_type, payload = evt.get_nowait()
                drained += 1
                if msg_type == P.MSG_PONG:
                    status.config(text="板端在线 (PONG)")
                elif msg_type == P.MSG_FRAME_HDR:
                    asm.begin_frame(payload)
                    ensure_canvas(asm.width, asm.height)
                elif msg_type == P.MSG_PIXELS:
                    asm.put_block(payload)
                elif msg_type == P.MSG_DONE:
                    if asm.ready():
                        latest["img"] = bytes(asm.buf)
                        latest["stat"] = struct.unpack(P.FRAME_STAT_FMT, payload)
                        latest["w"], latest["h"] = asm.width, asm.height
                        now = time.time()
                        frames.append(now)
                        if len(frames) >= 2:
                            dt = frames[-1] - frames[0]
                            latest["fps"] = (len(frames) - 1) / dt if dt > 0 else 0
                        nonblack = sum(1 for i in range(0, len(latest["img"]), 3)
                                       if latest["img"][i] or latest["img"][i+1] or latest["img"][i+2])
                        print(f"[frame] seq={asm.frame_seq} {asm.width}x{asm.height} "
                              f"px={asm.arrived} nonblack={nonblack} stat={latest['stat']}", flush=True)
                        # 诊断：落盘最近一帧 PPM，便于脱离 GUI 核验像素
                        import os
                        _ppm = bytearray(f"P6\n{asm.width} {asm.height}\n255\n".encode())
                        _ppm += latest["img"]
                        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                               "latest_frame.ppm"), "wb") as f:
                            f.write(bytes(_ppm))
                    asm.reset()
                elif msg_type == P.MSG_LOG:
                    status.config(text="板端: " + payload.decode("utf-8", "replace"))
                elif msg_type == "CRC_ERR":
                    status.config(text="CRC 校验失败，丢帧")
        except queue.Empty:
            pass
        if drained:
            print(f"[poll] drained={drained} qsize={evt.qsize()}", flush=True)

        draw_image()

    # 接收线程把 poll_events 经 after_idle 回主线程执行；
    # 用时间戳节流，避免 idle 回调递归堆积挤掉事件循环的重绘机会。
    last_wake = {"t": 0.0}
    def wake():
        now = time.time()
        if now - last_wake["t"] < 0.05:
            return
        last_wake["t"] = now
        root.after_idle(poll_events)
    rx = LinkReceiver(ser, evt, wake=wake)
    rx.start()

    def fallback():
        poll_events()
        root.after(200, fallback)
    root.after(200, fallback)

    def draw_image():
        if latest["img"] is None:
            return
        from tkinter import PhotoImage
        # 用 PPM（P6）构造 PhotoImage，避免引入 PIL；宽高取快照，避免 asm 已被下一帧 reset
        lw, lh = latest["w"], latest["h"]
        if lw <= 0 or lh <= 0:
            return
        ppm = bytearray()
        ppm += f"P6\n{lw} {lh}\n255\n".encode()
        ppm += latest["img"]
        try:
            photo = PhotoImage(data=bytes(ppm))
            photo = photo.zoom(scale, scale)
            img_ref["photo"] = photo
            canvas.delete("all")
            canvas.create_image(0, 0, anchor="nw", image=photo)
            root.update_idletasks()
            print(f"[draw] photo {photo.width()}x{photo.height()}", flush=True)
        except Exception as e:
            status.config(text=f"图像刷新失败: {e}")
            print("[draw] FAIL:", repr(e), flush=True)

        if latest["stat"]:
            render_us, rays, rw, rh = latest["stat"]
            status.config(
                text=f"{rw}x{rh}  板端渲染 {render_us/1000:.2f} ms  "
                     f"射线 {rays}  FPS {latest['fps']:.1f}")

    def on_close():
        rx.stop()
        try: ser.write(P.pack_frame(P.CMD_STOP))
        except Exception: pass
        ser.close()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)

    # 启动：先 ping 再下发首帧
    root.after(200, lambda: ser.write(P.pack_frame(P.CMD_PING)))
    root.after(400, send_render)

    if args.loop:
        def loop_render():
            if root.winfo_exists():
                send_render()
                # 节奏跟随板端渲染+发送耗时；160×120 约 250ms/帧
                root.after(250, loop_render)
        root.after(600, loop_render)

    root.mainloop()


if __name__ == "__main__":
    main()
