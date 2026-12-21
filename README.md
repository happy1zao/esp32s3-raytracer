# microGPU · ESP32-S3 Real-time Ray Tracer

> A DIY GPU-style ray tracing demo on a single ESP32-S3: the host PC sends a render
> command over serial, the board traces one frame on-chip (mirror reflection, metal
> shading, hard shadows, animated scenes), and the result is shown both in a host
> tkinter window and straight on a hand-driven ST7789 240×240 panel.
>
> 单颗 ESP32-S3 上的自制 GPU 风格实时光追演示：电脑经串口下发渲染命令，板端逐像素
> 光追（镜面反射、金属着色、硬阴影、动态场景），结果同时显示在电脑 tkinter 窗口与
> 手写驱动的 ST7789 240×240 屏上。

---

## Features / 功能

- **Table-driven kernel** — geometry / material / lighting live in data tables; the
  trace core never hard-codes sphere or light counts. Adding a geometry type touches
  only the intersection/normal switch; adding a scene fills one preset table.
- **Materials** — matte Lambert, mirror (white specular), and metal (reflection tinted
  by albedo with a Fresnel edge boost). One reflection bounce (`RT_MAX_DEPTH = 1`).
- **Hard shadows** — shadow rays cast from the hit point toward the shadow-casting
  light; occluded points keep ambient only.
- **Two presets** — `classic`: three metal spheres + checkerboard floor, one light;
  `arena`: two mirror spheres + four matte colored spheres, two lights (main casts
  shadow, fill lights only).
- **Render scale tier** — internal render at 1:1 / 1:2 / 1:4 and integer-upscale to the
  panel, exposing the fps/quality trade-off.
- **RGB565 uplink** — pixels sent as 16-bit (R5 G6 B5) to cut serial bandwidth; host
  decodes back to 8-bit.
- **Dual-core parallel** — `loopTask` on core1, render worker pinned to core0, odd/even
  rows split across cores.

## Layout / 目录

```
firmware/
  esp32s3_raytracer/
    esp32s3_raytracer.ino   setup/loop, command dispatch, render schedule, frame send
    rt_protocol.h            protocol frames / structs / CRC16 (device side)
    rt_link.h                UART link: state-machine parse + framed send
    rt_scene.h               ray trace core: Vec3, Geom/Material/Light, hit tests, shading
    rt_renderer.h            camera projection, scanline loop, row-base hoist, animation
    rt_display.h             hand-written ST7789 240x240 SPI driver (init/window/fill/blit)
    build.ps1                parallel build + -O2 overrides + optional upload
  echo_test/                 early serial echo sanity sketch
host/
  rt_protocol.py             host protocol: pack/parse/CRC/auto port
  raytracer_client.py        tkinter live client (rx thread + assembler + display)
  smoke_test.py              headless one-shot capture -> PPM
  verify_frame.py            capture one frame -> PPM + color-ratio check
  selftest.py                offline CRC / struct-size / PPM checks (no serial)
  bench_render.py            render_us + wall-clock benchmark by preset/scale
  bench_blit.py              split render vs SPI blit timing
  ab_bench.py                A/B cost split: toggle shadow / reflection / geometry / cull
  cmp_box.py                 PPM channel diff between two diagnostic states
  diag_*.py                  block/frame/raw-byte/ray-count diagnostics
  watch_loop.py              listen to autonomous loop: frame gap / fps
docs/
  summary.md                 concise bilingual (EN/ZH) measured facts and notes
```

## Wiring / 接线 (ST7789, module has no CS)

| Panel | ESP32-S3 GPIO |
| --- | --- |
| SCK | GPIO12 |
| MOSI | GPIO11 |
| DC | GPIO10 |
| BLK / backlight | GPIO7 |
| RST | GPIO18 |
| VCC | 3V3 (**not 5V**) |
| GND | common ground |

UART0 (onboard COM port): TX=GPIO43, RX=GPIO44. Native USB (GPIO19/20) is reserved
for later TinyUSB CDC.

## Build & flash / 编译烧录

```powershell
# Compile (parallel, -O2, 240 MHz, no-OTA, PSRAM enabled)
.\firmware\esp32s3_raytracer\build.ps1

# Compile + upload to the onboard COM port (replace <PORT> with your port)
.\firmware\esp32s3_raytracer\build.ps1 -Upload -Port <PORT>
```

Board options: `CPUFreq=240, PartitionScheme=no_ota, FlashSize=4M, PSRAM=enabled,
JTAGAdapter=builtin, USBMode=hwcdc, CDCOnBoot=default`. Build flags:
`-O2 -ffast-math -fno-math-errno`, `build.code_debug=0`.

## Run host client / 主机运行

Requires Python with Tcl/Tk + pyserial (system Python 3.14 verified; a bare venv
without Tcl/Tk cannot open the window).

```powershell
# Headless capture -> PPM
python host\smoke_test.py <PORT>

# Live window (loop, RGB565 stream, 3x upscale)
python host\raytracer_client.py --port <PORT> --loop --baud 921600 --scale 3
```

Benchmark:

```powershell
python host\bench_render.py <PORT> 240x180 8 0 0   # port size N preset scale
python host\ab_bench.py    <PORT> 240x180 0 0 8    # A/B cost split
```

## Measured facts / 实测要点

Dual-core, `-O2 -ffast-math`, RGB565, 40 MHz SPI, panel-only autonomous loop;
command size 240×180.

| preset | scale | internal render | render | end-to-end | fps |
| --- | --- | --- | --- | --- | --- |
| classic | 0 | 240×180 | 67.6–72.2 ms | 78.0–83.2 ms | ~12 |
| classic | 1 | 120×90 | 23.1 ms | 45.7 ms | 21.9 |
| classic | 2 | 60×45 | 5.9 ms | 25.4 ms | **39.4** |
| arena | 0 | 240×180 | 80.6–87.2 ms | 96.3–108.0 ms | ~10 |
| arena | 1 | 120×90 | 31.8 ms | 41.0 ms | 24.4 |
| arena | 2 | 60×45 | 8.0 ms | 26.5 ms | **37.7** |

- 25–30 fps on a single S3 is reachable only at 1/4 internal render + integer upscale;
  the full-screen SPI blit (~17–23 ms at 40 MHz) is the remaining bandwidth ceiling.
- Hotspot: primary-ray sphere hit tests. Secondary (shadow + bounce) rays are only
  ~20% of primary rays.
- Kernel speedups in use: Q_rsqrt fast inverse sqrt in `vnorm`; screen-space AABB cull
  for primary rays; precomputed `r2`, `inv_r`, camera-space `oc`; upward rays skip the
  plane division; shadow rays skip the plane; reflection bounce excludes its own convex
  body; frame buffer written as `uint16_t`; per-column NDC recurrence; `Material` by
  pointer.

## Protocol / 协议

Frame (LE): `A5 5A TYPE LEN(LE16) PAYLOAD CRC16(LE16)`, CRC16 MODBUS poly `0xA001`,
seed `0xFFFF`.

- Host → device: `PING 0x01`, `RENDER 0x02`, `STOP 0x03`.
- Device → host: `PONG 0x81`, `FRAME_HDR 0x82`, `PIXELS 0x83`, `DONE 0x84`, `LOG 0x8F`.
- `RenderCmd` 20B `<HHBB2shhif>`; `reserved[0]` = preset (0=classic, 1=arena),
  `reserved[1]` = scale (0=1:1, 1=1/2, 2=1/4). Samples low 4 bits are A/B diag flags.
- Pixel format: `0=RGB888` (3 B/px), `1=RGB565` (2 B/px, little-endian).

## Limits & next steps / 限制与下一步

- 1:1 native 240×180 stays ~10–12 fps on a single S3; fixed-point Q16.16, BVH spatial
  culling, or a second ESP32 over ribbon cable are the larger remaining levers.
- Soft shadows / shadow map, deeper reflection/refraction, bilinear upscale, host-side
  dithering to hide 565 banding.
- Raise UART baud (test 2 M) or move to native USB CDC; RLE / frame-delta on top of RGB565.

## Notes / 备注

- Never write `app.bin` to offset `0x0` with esptool directly — it overwrites the
  bootloader/partition table. Always use `build.ps1 -Upload` (arduino-cli upload).
- This module has no CS; hold the select effectively asserted. SPI mode must be **MODE3**,
  COLMOD `0x55` (16-bit), BGR bit set in MADCTL.
