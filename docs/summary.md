# microGPU — ESP32-S3 Raytracer Demo · Summary

> A DIY GPU-style ray tracing demo: host PC sends a render command over serial, ESP32-S3 traces one frame on-chip, and the host window displays the result in real time.
> 自制 GPU 风格光线追踪演示：电脑经串口下发渲染命令，ESP32-S3 板端逐像素光追，主机窗口实时显示。

**Status / 状态:** Working link, mirror reflection + animated scenes + **hard shadows**, RGB565 bandwidth-compressed, dual-core parallel render, hand-driven ST7789 240×240 panel straight off the S3. Scene/geometry/material/lighting are now **table-driven** (data-driven presets, no hard-coded geometry in the trace core); two presets — `classic` (3 spheres + floor) and `arena` (6 geoms, dual light, mixed materials). A render-resolution scale tier (1:1 / 1/2 / 1/4 internal render + integer upscale) exposes the fps/quality trade-off. **25–30 fps is reachable only at 1/4 internal resolution**: classic ~39 fps, arena ~38 fps; 1/2 upscale ~22–24 fps; native 1:1 240×180 is ~10–12 fps. · 链路跑通，镜面反射 + 动态场景 + **硬阴影**，RGB565 降带宽，双核并行，板端自主循环上屏。场景/几何/材质/光照已**表驱动**（预设填数据，追踪内核不写死几何）：`classic` 三球、`arena` 六球双光混合材质。渲染分辨率缩放档（1:1/1/2/1/4 内部分辨率 + 整数上采样）可调帧率/画质；**25–30fps 仅在 1/4 内部分辨率达成**：classic ~39fps、arena ~38fps；1/2 上采样约 22–24fps；原生 1:1 240×180 约 10–12fps。

---

## What it does / 功能

- Host sends `CMD_RENDER` (resolution, camera params, `anim_t`, `preset`, `scale`) over UART.
- Firmware traces a **table-driven** scene: `Geom[]` (sphere/plane), `Material[]` (matte / mirror / metal), `Light[]`; the trace core iterates these arrays and never hard-codes sphere/light counts. Two presets: `classic` (three metal spheres — silver mirror-like center, red and blue colored metals — + checkerboard floor, one shadow-casting light) and `arena` (two mirror spheres + four matte red/green/blue/yellow spheres, two directional lights — main casts shadow, fill lights only). Directional Lambert shading + sky gradient.
- **Metal material** (`MAT_METAL`): bounced reflection is tinted by the surface albedo (colored metal), with a Fresnel edge boost (reflectance rises at grazing angles) and a moderate diffuse base so the surface color stays visible.
- Pixels are sent as RGB565 (R5 G6 B5, 2 bytes/px) to cut serial bandwidth; host decodes back to 8-bit for display.
- Frame is split into 128-px blocks; host reassembles and displays in a tkinter window with render time / ray count / FPS.
- Render scale tier (`scale` 0/1/2 = 1:1, 1/2, 1/4): the board renders at a lower internal resolution and blits an integer-upscaled frame to the panel; headroom reserved for larger frames, 640×480 is not real-time on a single S3 (see limits below).

## Architecture / 架构

```
firmware/esp32s3_raytracer/
  esp32s3_raytracer.ino   setup/loop, command dispatch, render schedule, frame send
  rt_protocol.h            protocol frames / structs / CRC16 (device side)
  rt_link.h                UART link: state-machine parse + framed send
  rt_scene.h               ray tracing core: Vec3, table-driven Geom/Material/Light, hit tests, reflection, shading, presets
  rt_renderer.h            camera projection, scanline loop, row-base vector hoist, animation
  rt_display.h            hand-written ST7789 240x240 SPI driver (init/window/fill/blit with integer upscale)
  rt_cluster_master.h     cluster master: multi-UART link mgmt, strip assign, block reassembly, timeout fallback
  build.ps1               parallel build + -O2 overrides + optional upload
firmware/common/
  rt_kernel.h             shared platform-independent trace kernel (same source on S3 + RP2350)
  rt_cluster_protocol.h   cluster message ids / wire layouts / size macros
firmware/pico2_worker_c/   RP2350 worker (Pico SDK C, Cortex-M33 hard-float), CMake/main.c/build.ps1/flash.ps1
host/
  rt_protocol.py          host protocol: pack/parse/CRC/auto port
  raytracer_client.py     tkinter live client (rx thread + assembler + display)
  cluster_selftest.py     offline cluster frame pack/parse/CRC16 check
  smoke_test.py           headless one-shot capture -> PPM
  selftest.py             offline CRC / struct-size / PPM checks
  watch_loop.py           listen to autonomous loop: frame gap / fps / pixel msgs
  bench_render.py         three-tier render_us + wall-clock benchmark
  bench_blit.py           split render vs SPI blit timing
  verify_frame.py         capture one frame -> PPM + color-ratio check
  diag_*.py               block/frame/raw-byte diagnostics
```

## Protocol / 协议

Frame (LE): `A5 5A TYPE LEN(LE16) PAYLOAD CRC16(LE16)`, CRC16 MODBUS poly 0xA001, seed 0xFFFF.

- Host → device: `PING 0x01`, `RENDER 0x02`, `STOP 0x03`.
- Device → host: `PONG 0x81`, `FRAME_HDR 0x82`, `PIXELS 0x83`, `DONE 0x84`, `LOG 0x8F`.
- `PIXELS` carries two frame kinds under the same type: a 4-byte block header (`start,count`) followed by a `count*3` RGB frame.
- Structs: `RenderCmd` 20B `<HHBB2shhif>`, `FrameHdr` 12B `<HHHBB I>`, `FrameStat` 12B `<IIHH>`, `PixelBlock` 4B `<HH>`.
- `RenderCmd.reserved[0]` = scene preset (0=classic, 1=arena); `reserved[1]` = render scale tier (0=1:1, 1=1/2, 2=1/4). Host client flags: `--preset`, `--render-scale`.
- Pixel format in `FrameHdr.format`: `0=RGB888` (3 B/px), `1=RGB565` (2 B/px, little-endian). Block payload length = `count * bpp`.

## Cluster expansion (in progress) / 集群扩展（进行中）

Target topology: **1× ESP32-S3 master** + **8× RP2350 (Pico2) workers**; current bench is 1 S3 + 2 Pico2. The master holds the true camera/scene, splits rows into strips, and reassembles returned pixel blocks; each worker caches the scene table + camera, traces its assigned strip, and sends back RGB565. The trace kernel is shared source (`firmware/common/rt_kernel.h`), so shading matches on both sides.

- **Protocol**: reuses the same frame + CRC16 as the host link. Master→worker: `HELLO 0x10`, `SCENE 0x11`, `CAM 0x12`, `TASK 0x13`, `SYNC 0x14`; worker→master: `ACK 0x91`, `BLOCK 0x92`, `LOG 0x9F`. Wire layouts/sizes live in `rt_cluster_protocol.h`; offline check: `python host/cluster_selftest.py`.
- **Links (1v2)**: two hardware UARTs, each with an independent byte-level parse state machine.
  - link0 UART1: TX=GPIO17, RX=GPIO16 → worker 0
  - link1 UART2: TX=GPIO4, RX=GPIO5 → worker 1
  - Wiring: master TX→worker RX, master RX←worker TX, common GND (3.3V direct, shared ground).
- **Worker firmware**: Pico SDK C on Cortex-M33 with hard-float ABI (`rp2350-arm-s`, `-O2 -ffast-math`); worker slot id is injected at compile time (`PICO_WORKER_ID`, builds `pico2_worker_w0` / `w1`). USB CDC is the independent log port; the inter-board protocol runs on bare `uart0` (GP0 TX / GP1 RX).
- **Status**: S3 master + both worker firmwares compile and were flashed; protocol self-test passes. On-site check: S3 master renders autonomously (200×150 classic, render ≈47.6 ms/frame, ~8 fps end-to-end); one worker enumerates on USB CDC (COM8), the second Pico2 did not enumerate on USB at all (power/USB-contact or stall, not a firmware issue). Board-to-board HELLO/ACK handshake, strip scheduling and block reassembly are **not yet verified on hardware**; offline workers' strips fall back to dual-core self-render on the master, with timeout reclaim.
- **现场状态**：S3 master 与两块 worker 固件均已编译并烧录；协议自测通过。现场复测 S3 自主渲染正常（200×150 classic，render ≈47.6ms/帧，端到端 ~8fps）；一块 worker 经 USB CDC 枚举（COM8），第二块 Pico2 在 USB 总线完全未枚举（供电/接触或启动卡死，非固件问题）。板间 HELLO/ACK 握手、切片调度、块拼帧**尚未在硬件上验证**；离线 worker 的行块由 master 双核兜底自渲染并超时回收。
- Future: shared-bus addressing or arbitration beyond the available hardware UARTs; RP2350 second core (Hazard3 RISC-V) reserved for parallel work.

## Build & run / 编译运行

```powershell
# Compile (parallel, -O2, 240MHz, no-OTA, PSRAM enabled)
arduino-cli compile --fqbn "esp32:esp32:esp32s3" `
  --board-options "CPUFreq=240,PartitionScheme=no_ota,FlashSize=4M,PSRAM=enabled,JTAGAdapter=builtin,USBMode=hwcdc,CDCOnBoot=default" `
  --jobs 0 `
  --build-property "compiler.optimization_flags=-O2" .\firmware\esp32s3_raytracer

# Upload to the onboard COM port (UART0, TX=GPIO43/RX=GPIO44); replace <PORT>
.\firmware\esp32s3_raytracer\build.ps1 -Upload -Port <PORT>
```

```powershell
# Headless capture -> PPM
python host\smoke_test.py <PORT>
# Live window (use a Python with Tcl/Tk; system Python 3.14 verified)
python host\raytracer_client.py --port <PORT> --loop --baud 921600 --scale 3
```

## Measured facts / 实测要点

- MCU: ESP32-S3 QFN56 rev v0.2, dual-core 240 MHz, 8MB PSRAM, VID 0x303A.
- Render time (dual-core, `-O2 -ffast-math`, RGB565, internal DRAM): 160×120 **38.7 ms**, 200×150 **47.1 ms**, 240×180 **67.6–72.2 ms** (classic, after Q_rsqrt pass). On-panel end-to-end (render + 40 MHz SPI blit): 200×150 ~15 fps, **240×180 ~12 fps** (78–83 ms). Ray count ≈ pixels (primary rays only; mirror bounce rays not counted).
- **Shadows**: a shadow ray is cast from the hit point toward the parallel light; occluded points keep ambient 25% only. Shadow rays are culled to primary-ray, non-mirror hit points (mirror bounce color and recursive bounces skip the shadow pass), offsetting the extra intersection cost.
- Kernel tweaks this round: `inv_w/inv_h` hoisted to init (per-pixel `/w`,`/h` division → multiply); sphere normal divided by radius (skip `sqrtf`); `-ffast-math -fno-math-errno`. A ray-direction no-normalize attempt was a **net loss** (+30~34%) and was reverted — keep directions normalized.
- **Table-driven refactor**: Geom/Material/Light arrays with unified `geom_intersect/geom_normal` dispatch; adding a geometry type touches only the intersection/normal switch, adding a scene only fills a preset table. A per-row `row_base` vector hoists the up/vertical component once per scanline (~6% render saving).
- **Scale-tier benchmark (command size 240×180, dual-core, -O2, RGB565, 40 MHz SPI)**:

| preset | scale | internal render | render | end-to-end | fps |
| --- | --- | --- | --- | --- | --- |
| classic | 0 | 240×180 | 67.6–72.2 ms | 78.0–83.2 ms | ~12 |
| classic | 1 | 120×90 | 23.1 ms | 45.7 ms | 21.9 |
| classic | 2 | 60×45 | 5.9 ms | 25.4 ms | **39.4** |
| arena | 0 | 240×180 | 80.6–87.2 ms | 96.3–108.0 ms | ~10 |
| arena | 1 | 120×90 | 31.8 ms | 41.0 ms | 24.4 |
| arena | 2 | 60×45 | 8.0 ms | 26.5 ms | **37.7** |

  25–30 fps on a single S3 is only reachable at 1/4 internal render + integer upscale; the full-screen SPI blit (~17–23 ms at 40 MHz) is the remaining bandwidth ceiling. Modular array traversal adds a fixed render cost over the old hard-coded classic scene.
- **Ray-count diagnosis** (classic 240×180, `RT_DEBUG_RAYS`): 43200 primary rays, 2888 shadow rays, 5845 reflection bounce rays. Secondary rays are only ~20% of primary; the primary-ray geometry traversal accounts for ~87% of intersection tests — the hotspot is primary-ray sphere hit tests, not shadow/reflection passes.
- **Algorithm-level pass (A/B cost split)**: runtime diag bits in `RenderCmd.samples` low 4 bits toggle shadow / reflection / geometry-skip / AABB-cull off. Split (classic 240×180 render): geometry traversal ≈44.5 ms (~62%), skeleton (ray gen + sky + quantize/frame write) ≈27.9 ms, shadow+reflection ≈6.1 ms. **Screen-space AABB cull**: each sphere projects to a pixel box (`sx0..sy1`); primary rays outside the box skip the quadratic test (bounce rays don't cull). PPM channel diff cull on/off 2.15% vs pure-animation baseline 2.27% — no missed sphere, ~2% gain, kept. **Fast inverse sqrt (Q_rsqrt + one Newton)** replaces `sqrtf` + divide in `vnorm`: render 79.2 → 64.6 ms (~−18.4%); sampled pixels match pre-change exactly, ~0.17% direction error acceptable. Geometry precompute caches `r2`, `inv_r`, and the camera-space `oc/oc2` (view-only; bounce/shadow rays use the live origin, not the cached view vector).
- **This round's adopted micro-optimizations**: upward rays skip the plane division; shadow rays skip the plane; frame buffer written as `uint16_t` (no byte split); 1:1 blit writes the whole frame straight to SPI (no rowbuf copy); per-column NDC x advanced by linear recurrence; sphere hit test scalarized (no `oc` Vec3 temp); reflection bounce excludes its own convex body (avoids self-intersection); `Material` passed by pointer (no struct stack copy); upscale blit copies 16-bit words. Rejected after measurement: `-O3` (no gain on non-SIMD Xtensa, code larger), split plane/sphere two-pass loop (type checks doubled, slower), 50 MHz SPI (80 MHz APB can't divide evenly, worse), no-normalize direction (net loss, kept normalized).
- `host/diag_rays.py` captures the shadow/reflection ray counts from the device log; enable `RT_DEBUG_RAYS=1` in firmware to turn the counters on.
- Dual-core layout: Arduino `loopTask` runs on core1 (`CONFIG_ARDUINO_RUNNING_CORE=1`); the render worker is pinned to core0. Odd/even rows are split across cores to balance the animated scene. A persistent worker task wakes via task notification, reports completion over a binary semaphore; the shared scene is read-only, each core writes disjoint rows, ray count is accumulated on the main core only.
- Bandwidth vs RGB888: pixel payload 57.6 KB → 36.4 KB (−36.9%).
- Flash ~13%, RAM ~7%.
- **Use the onboard COM port (UART0)** for flash + serial; the left `USB` port (native USB, GPIO19/20) is reserved for later TinyUSB CDC. Two CDC configs were tried and do not deliver app-layer data on this board — do not repeat.
- Host Python: project venv's Python 3.13 lacks Tcl/Tk (`init.tcl` missing); system Python 3.14 has tkinter 9.0 + pyserial 3.5 and is used for the window.
- Serial is 921600; 2 M baud not yet stress-tested.

## Resolution / performance limits / 分辨率上限

Scaled from the 96×64 baseline (mirror bounce adds extra cost):

| Resolution | Geometric render | Frame data | Uplink @921600 |
| --- | --- | --- | --- |
| 160×120 | ~58 ms (84 ms w/ reflection) | 57.6 KB | ~0.63 s |
| 240×180 | ~130 ms | 129.6 KB | ~1.4 s |
| 320×240 | ~230 ms | 230.4 KB | ~2.5 s |
| 640×480 | ~0.95 s geometry | 921.6 KB | ~10 s+ |

640×480 is not real-time on a single-core S3; needs dual-core scanline split, fixed-point, or an attached accelerator array.

## ST7789 direct-on-panel / 屏上直显

A 240×240 ST7789 SPI panel is driven directly from the S3 with a hand-written, zero-dependency driver (`rt_display.h`, hardware HSPI, RGB565 written straight to RAM).

- Wiring (matches a previously working board): SCK=GPIO12, MOSI=GPIO11, DC=GPIO10, BLK=GPIO7, RST=GPIO18, VCC=3V3, GND common; this module has **no CS** (chip select held effectively asserted).
- **Grey-screen root cause (fixed)**: ESP32 + ST7789 must run **SPI_MODE3** (the GFX library sets `_override_datamode = SPI_MODE3`); an initial MODE0 driver sampled on the wrong edge and misread every command → grey screen. COLMOD must be `0x55` (16-bit), not `0x05`. RST reset sequence: high → 100 ms → low 120 ms → high 120 ms before SWRESET. Red showing as blue was fixed by setting the BGR bit in MADCTL (`0x08`).
- Current default frame 200×150, horizontally centered on the 240 panel (top/bottom bars). SPI clock **40 MHz** (drop back to 32/24 MHz if wiring shows artifacts). 240×180 blit ≈21.6 ms at 40 MHz.
- **Autonomous loop + serial decoupling (fixed "frozen panel")**: the board now renders on its own `loop()` with a local `anim_t` — it does not wait for the host to push frames. Pixel uplink is opt-in: `RENDER.mode=1` opens the pixel stream; otherwise `send_frame` returns early and only the `DONE` stat goes out. This removed the per-frame `Serial.flush()` that blocked the panel for ~650–788 ms on a full 565 frame. Host client: add `--stream` to open the window pixel stream; default is panel-only.
- Kernel micro-optimizations in this round (`rt_scene.h`): early-out in `hit_sphere` when the sphere is behind the ray and the origin is outside (skip `sqrtf`); checkerboard floor switched from `floorf/fmodf` to an integer XOR parity test (no libm call per floor pixel).
- Measured render (dual-core, -O2, RGB565): 240×180 classic 67.6–72.2 ms / arena 80.6–87.2 ms after the Q_rsqrt pass; time scales ~linearly with pixel count.

## Known issues / 已知问题

- **Dual-core affinity pitfall (fixed)**: the first worker was pinned to core1, but the Arduino `loopTask` already runs on core1 — both tasks time-shared one core while core0 sat idle, so parallelism never engaged (86 ms). Fix: worker pinned to core0, odd/even row split. Always check `CONFIG_ARDUINO_RUNNING_CORE` before pinning a second task; per-core timing diagnostics (main / wait / total) reveal whether cores truly ran in parallel.
- **PSRAM not seen by firmware**: `esp_psram_get_size()` returns 0 despite an 8MB PSRAM being detected by esptool; current firmware falls back to internal DRAM (enough for 160×120). Larger frames need PSRAM enabled or dual-core splitting.
- **RGB565 trade-off**: 5-bit R/B and 6-bit G introduce mild banding on gradients and may lose red detail in mirror highlights; dithering can be added on the host.
- **Frame buffer OOM (fixed)**: allocation order was SPIRAM→default; the fallback not taking effect; changed to internal DRAM first, PSRAM second, with OOM diagnostics carrying psram/free/need.
- **Client draw race (fixed)**: frame snapshot was taken before `asm` was reset by the next frame, but `draw_image` later read `asm.width/height`, giving a 0-dimension PPM and `TclError`. Fixed by snapshotting `w/h` alongside the image and reading those in `draw_image`.
- **Build trap (root cause of the "stuck" PING)**: a failing compile still lets `upload` flash the previous successful bin; always grep the compile log for `error` and check bin timestamp before trusting firmware changes. The link buffer must not be `volatile` (C++ rejects `volatile T*` → `const T*` in CRC).
- **Flash-layout trap**: never write `app.bin` to offset `0x0` with esptool directly — it overwrites bootloader/partition table, giving a `SHA-256 comparison failed` image and a watchdog reset loop (`rst:0x7`). Always use `build.ps1 -Upload` (arduino-cli upload), which flashes bootloader / partition table / app at their correct offsets.
- **Client state-machine bug**: CRC low/high bytes were collapsed into one state and jumped two levels in the same elif chain, dropping the CRC high byte; empty-payload frames (PONG) were missed first. Fixed by giving CRC low (6) and high (7) separate states.
- **Client main-loop scheduling bug**: polling the background thread's event queue was hooked only to a periodic `after(30,…)` timer; in the isolated/hidden desktop that timer's callbacks were throttled, so the main thread never drained the queue. Fixed by letting the RX thread wake the main thread via `root.after_idle(poll_events)` (50 ms throttled), with a 200 ms fallback timer.
- GUI screenshot verification not completed from this side (desktop isolation/PIP–Main binding timeout); frame data independently verified via headless PPM + pixel classification.
- Second unconnected ESP32 ("ESP32E") not yet wired for parallel expansion.

## Next steps / 下一步

1. ~~Dual-core scanline split~~ **done**: worker on core0, loopTask on core1, odd/even rows.
2. ~~ST7789 direct-on-panel~~ **done**: MODE3, COLMOD 0x55, RST sequence, BGR MADCTL; 200×150 centered.
3. ~~Integer upscale from low internal resolution~~ **done** (scale tier 1/2/1/4, nearest-neighbor row/col replication); upgrade to bilinear upscale, fixed-point Q16.16 to reduce FPU pressure, supersampling/denoise.
4. Raise UART baud (test 2 M) or move to native USB CDC; frame-delta/RLE on top of RGB565; host-side dithering to hide 565 banding. (Serial uplink is currently deprioritized; panel loop already runs without it.)
5. Scene: soft shadows / shadow map, deeper reflection/refraction, BVH acceleration. (Hard shadows done this round.)
6. Multi-board: second ESP32 over ribbon cable for split-frame parallel rendering.

## Earlier selection context / 选型背景

Compared RP2350 cluster, CH32V small-core cluster, GW1N FPGA array. On raw FP32, 14× RP2350 outperform a single GW1N-9; with fixed-point/half precision, FPGA dataflow is more efficient. Current stage runs the demo on ESP32-S3's own compute first.
