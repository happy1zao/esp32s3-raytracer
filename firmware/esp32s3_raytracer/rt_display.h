/*
 * rt_display.h - ST7789 240x240 SPI 显示屏驱动（手写、零外部库依赖）
 *
 * 设计取舍：
 *  - 直接用硬件 SPI（HSPI），帧缓冲已是 RGB565，可整块直写，无需二次转换；
 *  - 本屏模块【无 CS 引脚】：片选恒有效，代码不控制 CS；
 *  - RST 接 GPIO18：上电先硬复位（拉低 20ms → 拉高 120ms），再软件复位；
 *  - 引脚在下方宏定义，集中一处便于改线；避开 UART0(43/44)、USB(19/20)、Flash(26-37)、板载 LED(47/48)。
 *
 * 接线（ESP32-S3 <-> ST7789，与已验证工程一致）：
 *   VCC  -> 3V3       GND  -> GND
 *   SCL  -> GPIO12    SDA/MOSI -> GPIO11
 *   DC   -> GPIO10    BLK  -> GPIO7     RES/RST -> GPIO18
 *   CS   -> 本屏无此脚，不接（能亮工程用 CS=9，本模块片选恒有效）
 */
#ifndef RT_DISPLAY_H
#define RT_DISPLAY_H

#include <Arduino.h>
#include <SPI.h>

/* ---- 引脚映射（与已验证可亮屏工程 ESP32-MC-Client 一致：12/11/10/18/7） ---- */
#define DISP_PIN_SCK   12
#define DISP_PIN_MOSI  11
#define DISP_PIN_DC    10
#define DISP_PIN_BL    7
/* RST：接空闲 GPIO 做硬复位；-1 = 悬空 */
#define DISP_PIN_RST   18

#define DISP_W 240
#define DISP_H 240

/* ST7789 命令字 */
#define ST7789_SWRESET  0x01
#define ST7789_SLPOUT   0x11
#define ST7789_NORON    0x13
#define ST7789_INVON    0x21
#define ST7789_DISPON   0x29
#define ST7789_CASET    0x2A
#define ST7789_RASET    0x2B
#define ST7789_RAMWR    0x2C
#define ST7789_MADCTL   0x36
#define ST7789_COLMOD   0x3A

/* SPI 时钟：40MHz（80MHz APB 整数二分频，信号最稳；实测 50MHz 非整除分频反而降速，故保留 40） */
#define DISP_SPI_FREQ  40000000UL

static SPIClass g_disp_spi(HSPI);

static void disp_cmd(uint8_t cmd) {
    digitalWrite(DISP_PIN_DC, LOW);
    g_disp_spi.transfer(cmd);
}

static void disp_data8(uint8_t d) {
    digitalWrite(DISP_PIN_DC, HIGH);
    g_disp_spi.transfer(d);
}

static void disp_write_cmd(uint8_t cmd, const uint8_t *args, uint8_t n) {
    disp_cmd(cmd);
    for (uint8_t i = 0; i < n; i++) disp_data8(args[i]);
}

/* 前向声明：清屏函数在 init 中被调用 */
static void disp_fill_565(uint16_t color565);

/* 上电纯色自检：依次刷 红/绿/蓝/黄/青/白，每色 1.2s，用于定位通道映射错位。
 * 目视对照：发"红"却显示蓝 => R/B 错位；发"绿"却显示红/蓝 => G 错位。
 * 排查完把 DISP_ENABLE_SELFTEST 置 0 关闭。 */
#define DISP_ENABLE_SELFTEST 0
static void disp_self_test(void) {
    static const uint16_t cols[] = {0xF800, 0x07E0, 0x001F, 0xFFE0, 0x07FF, 0xFFFF};
    for (int i = 0; i < 6; i++) {
        disp_fill_565(cols[i]);
        delay(1200);
    }
}

static void disp_init(void) {
    /* 1) 信号脚置安全态：DC=LOW(命令)、SCL/MOSI=LOW、BL=HIGH */
    pinMode(DISP_PIN_DC,   OUTPUT); digitalWrite(DISP_PIN_DC,   LOW);
    pinMode(DISP_PIN_SCK,  OUTPUT); digitalWrite(DISP_PIN_SCK,  LOW);
    pinMode(DISP_PIN_MOSI,OUTPUT); digitalWrite(DISP_PIN_MOSI, LOW);
    pinMode(DISP_PIN_BL,  OUTPUT); digitalWrite(DISP_PIN_BL,  HIGH);

    /* 2) RST 标准硬复位（对照 Arduino_ST7789::tftInit）：高 → 低 120ms → 高 120ms */
    pinMode(DISP_PIN_RST, OUTPUT);
    digitalWrite(DISP_PIN_RST, HIGH);
    delay(100);
    digitalWrite(DISP_PIN_RST, LOW);
    delay(120);
    digitalWrite(DISP_PIN_RST, HIGH);
    delay(120);

    /* 3) 初始化 SPI 总线：ESP32 + ST7789 固定 SPI_MODE3（对照库源码 _override_datamode） */
    g_disp_spi.begin(DISP_PIN_SCK, -1, DISP_PIN_MOSI, -1);
    g_disp_spi.setHwCs(false);
    g_disp_spi.beginTransaction(SPISettings(DISP_SPI_FREQ, MSBFIRST, SPI_MODE3));

    disp_write_cmd(ST7789_SWRESET, nullptr, 0);
    delay(120);
    disp_write_cmd(ST7789_SLPOUT, nullptr, 0);
    delay(120);
    /* 像素格式 16bit RGB565（0x55 = 16bit/pixel，对照能亮工程 type1 初始化） */
    disp_write_cmd(ST7789_COLMOD, (const uint8_t[]){0x55}, 1);
    delay(10);
    /* MADCTL：0x00 RGB；若红/蓝互换加 BGR 位 0x08；翻转/镜像改 MX/MY/MV 位 */
    disp_write_cmd(ST7789_MADCTL, (const uint8_t[]){0x08}, 1);
    /* ST7789 IPS 屏需开反转 */
    disp_write_cmd(ST7789_INVON, nullptr, 0);
    disp_write_cmd(ST7789_NORON, nullptr, 0);
    disp_write_cmd(ST7789_DISPON, nullptr, 0);
    delay(20);
    g_disp_spi.endTransaction();
    /* 自检：白底全屏，便于判断色彩/方向；跑通后由光追帧覆盖 */
    disp_fill_565(0xFFFF);
}

/* 设窗口：x/y 起点 + 宽高（240 内） */
static void disp_set_window(uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
    uint16_t x0 = x, x1 = x + w - 1;
    uint16_t y0 = y, y1 = y + h - 1;
    uint8_t ca[4] = { (uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1 };
    uint8_t ra[4] = { (uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1 };
    disp_write_cmd(ST7789_CASET, ca, 4);
    disp_write_cmd(ST7789_RASET, ra, 4);
}

/* 整块填色（565）；repeat 为像素个数（每像素 2 字节），用于清屏/背景 */
static void disp_fill_565(uint16_t color565) {
    g_disp_spi.beginTransaction(SPISettings(DISP_SPI_FREQ, MSBFIRST, SPI_MODE3));
    disp_set_window(0, 0, DISP_W, DISP_H);
    disp_cmd(ST7789_RAMWR);
    digitalWrite(DISP_PIN_DC, HIGH);
    g_disp_spi.writePattern((const uint8_t *)&color565, 2, (uint32_t)DISP_W * DISP_H);
    g_disp_spi.endTransaction();
}

/*
 * 上屏一块 RGB565 缓冲（2 字节/px，小端，与板端帧缓冲一致）。
 * buf_w/buf_h 为缓冲尺寸；zoom 为整数放大倍数（1=1:1，2/4=低分辨率上采样）。
 * 放大后在 240 屏上居中放置。
 */
static void disp_blit_565(const uint8_t *buf, uint16_t buf_w, uint16_t buf_h,
                          uint16_t zoom) {
    if (zoom == 0) zoom = 1;
    uint16_t dw = (uint16_t)(buf_w * zoom);
    uint16_t dh = (uint16_t)(buf_h * zoom);
    if (dw > DISP_W) dw = DISP_W;
    if (dh > DISP_H) dh = DISP_H;
    uint16_t ox = (DISP_W - dw) / 2;
    uint16_t oy = (DISP_H - dh) / 2;

    static uint8_t rowbuf[DISP_W * 2];   /* 一行放大后的目标行（静态，避免栈占用） */

    g_disp_spi.beginTransaction(SPISettings(DISP_SPI_FREQ, MSBFIRST, SPI_MODE3));
    disp_set_window(ox, oy, dw, dh);
    disp_cmd(ST7789_RAMWR);
    digitalWrite(DISP_PIN_DC, HIGH);

    if (zoom == 1) {
        /* 1:1 直写整帧，跳过行缓冲组装拷贝 */
        g_disp_spi.writePixels(buf, (uint32_t)dw * dh * 2u);
    } else {
        const uint16_t *src16 = (const uint16_t *)buf;
        uint16_t *dst16 = (uint16_t *)rowbuf;
        for (uint16_t sy = 0; sy < buf_h; sy++) {
            /* 水平放大：每个源像素按 16bit 直写复制 zoom 次（免逐字节拆分） */
            for (uint16_t sx = 0; sx < buf_w; sx++) {
                uint16_t c = src16[sy * buf_w + sx];
                for (uint16_t k = 0; k < zoom; k++) {
                    dst16[sx * zoom + k] = c;
                }
            }
            /* 垂直放大：源行纵向重复 zoom 次 */
            for (uint16_t v = 0; v < zoom; v++) {
                g_disp_spi.writePixels(rowbuf, (uint32_t)dw * 2u);
            }
        }
    }
    g_disp_spi.endTransaction();
}

#endif /* RT_DISPLAY_H */
