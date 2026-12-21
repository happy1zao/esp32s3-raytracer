/*
 * rt_renderer.h - 帧渲染调度：相机投射 + 逐像素扫描 + 量化到帧缓冲
 *
 * 优化预留（先跑通，后续逐项打开）：
 *  - 行区间分片：core0 扫上半帧 / core1 扫下半帧（双核并行）；
 *  - 定点化：把 Vec3 换成 Q16.16，减少 FPU 压力；
 *  - 超采样/降噪在主机侧或后段流水线完成；
 *  - 帧缓冲与串口发送缓冲分离，避免边算边发造成的阻塞。
 *
 * 色深/带宽：板端帧缓冲按 RGB565 存储（16 bit/px），每通道 R/G 5bit、B 6bit，
 * 较 RGB888 减少 1/3 回传带宽；解码到 8bit 由主机侧完成。
 */
#ifndef RT_RENDERER_H
#define RT_RENDERER_H

#include <stdint.h>
#include <string.h>
#include "rt_scene.h"

typedef struct {
    Scene   scene;
    uint16_t width;
    uint16_t height;
    Vec3    cam_pos;
    Vec3    cam_forward;
    Vec3    cam_right;
    Vec3    cam_up;
    float   fov;          // 垂直视场角（弧度）
    float   tan_half;     // 预算的 tan(fov/2)，避免每像素重复 tanf
    float   aspect;       // 预算的宽高比 w/h
    float   inv_w;        // 预算的 1/width，避免每像素除法
    float   inv_h;        // 预算的 1/height
    uint32_t rays;
    uint8_t preset;       // 场景预设 ID（0=classic, 1=arena）
    float   anim_t;       // 动画时间（秒），驱动场景动态
} Renderer;

/* 初始化相机：固定朝 -Z，位于原点附近；anim_t=0；preset 选择场景预设 */
RT_IRAM void renderer_init(Renderer *r, uint16_t w, uint16_t h, float anim_t, uint8_t preset) {
    r->width  = w;
    r->height = h;
    r->preset = preset;
    r->cam_pos     = (Vec3){0.0f, 0.9f, 1.5f};
    r->cam_forward = (Vec3){0.0f, 0.0f, -1.0f};
    r->cam_right   = (Vec3){1.0f, 0.0f, 0.0f};
    r->cam_up      = (Vec3){0.0f, 1.0f, 0.0f};
    r->fov = 60.0f * 3.14159265f / 180.0f;
    r->tan_half = tanf(r->fov * 0.5f);
    r->aspect = (float)w / (float)h;
    r->inv_w = 1.0f / (float)w;
    r->inv_h = 1.0f / (float)h;
    r->rays = 0;
    r->anim_t = anim_t;
    scene_build(&r->scene, preset);
    scene_update(&r->scene, anim_t);
    scene_fit_boxes(&r->scene, r->cam_pos, r->tan_half, r->aspect, r->width, r->height);
}

/* 计算某像素的射线方向（NDC -> 相机空间）。方向保持归一化（实测：免归一化会让
 * 判别式/反射路径数值尺度变化，反成负优化，故保留 vnorm）。 */
RT_IRAM void renderer_pixel_ray(const Renderer *r, uint16_t px, uint16_t py,
                                       Vec3 *ro, Vec3 *rd) {
    float ndc_x = ((float)px + 0.5f) * r->inv_w * 2.0f - 1.0f;
    float ndc_y = 1.0f - ((float)py + 0.5f) * r->inv_h * 2.0f;

    Vec3 dir = vadd(r->cam_forward,
               vadd(vmul(r->cam_right, ndc_x * r->tan_half * r->aspect),
                    vmul(r->cam_up,    ndc_y * r->tan_half)));
    *ro = r->cam_pos;
    *rd = vnorm(dir);
}

/* 行基准：同一扫描行 py 固定，垂直（up）分量只算一次，预算进 base。
 * 像素射线再叠加水平（right）分量，减少每像素重复的 up 向量运算。 */
RT_IRAM Vec3 renderer_row_base(const Renderer *r, uint16_t py) {
    float ndc_y = 1.0f - ((float)py + 0.5f) * r->inv_h * 2.0f;
    return vadd(r->cam_forward, vmul(r->cam_up, ndc_y * r->tan_half));
}

/* 列方向迭代器：水平分量随 px 线性变化，ndc_x 用累加递推，避免每像素重复
 * 乘 inv_w/aspect/tan_half。right_k 为预算好的 cam_right * tan_half * aspect。 */
typedef struct { Vec3 right_k; float ndc_x; float step_x; } ColIter;

RT_IRAM ColIter renderer_col_begin(const Renderer *r) {
    ColIter c;
    c.right_k = vmul(r->cam_right, r->tan_half * r->aspect);
    c.ndc_x   = (0.5f * r->inv_w) * 2.0f - 1.0f;   /* px=0 的 NDC x */
    c.step_x  = 2.0f * r->inv_w;
    return c;
}

/* 由行基准 + 当前列迭代器算射线方向（水平分量线性递推）。 */
RT_IRAM void renderer_col_ray(const Renderer *r, Vec3 base, const ColIter *c,
                               Vec3 *ro, Vec3 *rd) {
    Vec3 dir = vadd(base, vmul(c->right_k, c->ndc_x));
    *ro = r->cam_pos;
    *rd = vnorm(dir);
}

static inline uint8_t q8(float v) {
    if (v < 0.0f) v = 0.0f;
    if (v > 1.0f) v = 1.0f;
    return (uint8_t)(v * 255.0f + 0.5f);
}

/*
 * RGB565 打包：R 5bit、G 6bit、B 5bit，返回 16bit（小端发送时低字节在前）。
 *   r/g/b 为 0..255；高位截位，避免浮点到定点的二次缩放。
 */
static inline uint16_t pack565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

/*
 * 渲染整帧到 buf（RGB565，长度 width*height*2 字节）。
 * 可选行分片 [y0, y1)，为后续双核并行预留；默认整帧。
 */
static void renderer_render(Renderer *r, uint8_t *buf,
                            uint16_t y0, uint16_t y1) {
    Scene *sc = &r->scene;
    for (uint16_t py = y0; py < y1; py++) {
        uint32_t row_off = (uint32_t)py * r->width;
        for (uint16_t px = 0; px < r->width; px++) {
            Vec3 ro, rd;
            renderer_pixel_ray(r, px, py, &ro, &rd);
            float rgb[3];
            scene_trace(sc, ro, rd, rgb, RT_MAX_DEPTH, -1, px, py);
            uint16_t c565 = pack565(q8(rgb[0]), q8(rgb[1]), q8(rgb[2]));
            uint32_t off = (row_off + px) * 2;
            buf[off + 0] = (uint8_t)(c565 & 0xFF);
            buf[off + 1] = (uint8_t)(c565 >> 8);
            r->rays++;
        }
    }
}

#endif /* RT_RENDERER_H */
