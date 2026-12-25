/*
 * rt_kernel.h - 平台无关光线追踪内核（S3 master / RP2350 worker 共用）
 *
 * 分层与取舍：
 *  - 单精度 float；RP2350 Cortex-M33 带单精度 FPU（hard-float ABI），硬件直跑；
 *  - 几何 / 材质 / 光照全部表驱动：内核遍历几何数组，不写死球数、地面、光源数；
 *  - 材质分漫反射 Lambert（matte）、镜面反射（mirror，1 次弹射）、金属（metal，染色+菲涅尔）；
 *  - 递归深度限 1（一次镜面反射），避免射线数爆炸；
 *  - 本头不依赖任何 SDK / Arduino / 屏驱动，只含 math.h / stdint.h / string.h；
 *    两侧把本头 include 进各自工程即可得到完全一致的着色结果。
 *
 * 派生量约定（与集群协议一致，线上不传，worker 本地预算）：
 *  - r2 / inv_r：半径平方 / 半径倒数（半径不变，收到场景表算一次）；
 *  - oc / oc2：球心 - 相机位置 及其模方（相机固定，主射线免每射线重算）；
 *  - sx0..sy1：球投影到屏幕的像素 AABB（收到相机后预算，主射线剔除用）；
 *  - 动态球位置由双方用同一轨道参数 + 同一 anim_t 各自 scene_update(t) 推导。
 */
#ifndef RT_KERNEL_H
#define RT_KERNEL_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#define RT_KERNEL_INLINE static inline __attribute__((always_inline))

/* ---- 几何类型 / 材质类型（表驱动枚举，新增类型在此扩展） ---- */
enum { GEOM_SPHERE = 0, GEOM_PLANE = 1 };
enum { MAT_MATTE  = 0, MAT_MIRROR = 1, MAT_METAL = 2 };

#define RT_MAX_DEPTH 1   /* 镜面递归弹射次数（1 = 只反射一次） */

typedef struct { float x, y, z; } Vec3;

RT_KERNEL_INLINE Vec3 vadd(Vec3 a, Vec3 b) { return (Vec3){a.x+b.x, a.y+b.y, a.z+b.z}; }
RT_KERNEL_INLINE Vec3 vsub(Vec3 a, Vec3 b) { return (Vec3){a.x-b.x, a.y-b.y, a.z-b.z}; }
RT_KERNEL_INLINE Vec3 vmul(Vec3 a, float s) { return (Vec3){a.x*s, a.y*s, a.z*s}; }
RT_KERNEL_INLINE float vdot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
RT_KERNEL_INLINE float vlen(Vec3 a)         { return sqrtf(vdot(a,a)); }

RT_KERNEL_INLINE float fast_invsqrt(float x) {
    float xhalf = 0.5f * x;
    union { float f; int32_t i; } u;
    u.f = x;
    u.i = 0x5f3759df - (u.i >> 1);
    u.f = u.f * (1.5f - xhalf * u.f * u.f);
    return u.f;
}
RT_KERNEL_INLINE Vec3 vnorm(Vec3 a) {
    float l2 = vdot(a, a);
    if (l2 < 1e-8f) return (Vec3){0,0,0};
    return vmul(a, fast_invsqrt(l2));
}

/* 反射向量 r = d - 2*(d·n)*n（n 为单位法线） */
RT_KERNEL_INLINE Vec3 vreflect(Vec3 d, Vec3 n) {
    return vsub(d, vmul(n, 2.0f * vdot(d, n)));
}

/* 材质：漫反射颜色 + 类型 + 反射权重 */
typedef struct {
    Vec3    albedo;
    uint8_t kind;
    float   mirror;
} Material;

/* 统一几何表项：球体 / 平面。平面用 center.y 作为平面高度，法线恒 +Y。 */
typedef struct {
    uint8_t  type;
    Vec3     center;
    float    radius;
    Material mat;
    /* 动态轨道参数（仅球体使用；平面置 0） */
    float orbit_r, orbit_w, orbit_phase, spin_w;
    /* 本地预算值（线上不传） */
    float r2, inv_r;
    Vec3   oc;
    float  oc2;
    int16_t sx0, sx1, sy0, sy1;
} Geom;

/* 方向光：dir 单位方向（指向光源），color 发光色，intensity 强度；
 * cast_shadow=1 发射阴影射线，=0 只贡献漫反射。 */
typedef struct {
    Vec3    dir;
    Vec3    color;
    float   intensity;
    uint8_t cast_shadow;
} Light;

#define RT_MAX_GEOM  8
#define RT_MAX_LIGHT 2

typedef struct {
    Geom    geoms[RT_MAX_GEOM];
    uint8_t geom_n;
    Light   lights[RT_MAX_LIGHT];
    uint8_t light_n;
} Scene;

/* ---- 单几何求交 / 法线 ---- */

/* 通用球体求交：返回最近 t（>0），未命中返回 -1。射线起点 ro 实时参与。 */
RT_KERNEL_INLINE float sphere_intersect(const Geom *g, Vec3 ro, Vec3 rd) {
    float ox = ro.x - g->center.x;
    float oy = ro.y - g->center.y;
    float oz = ro.z - g->center.z;
    float b = ox*rd.x + oy*rd.y + oz*rd.z;
    float c = ox*ox + oy*oy + oz*oz - g->r2;
    if (b > 0.0f && c > 0.0f) return -1.0f;
    float disc = b*b - c;
    if (disc < 0.0f) return -1.0f;
    float t = -b - sqrtf(disc);
    if (t > 1e-4f) return t;
    t = -b + sqrtf(disc);
    if (t > 1e-4f) return t;
    return -1.0f;
}

/* 主射线专用：起点为相机，复用预算 oc / oc2。 */
RT_KERNEL_INLINE float sphere_intersect_view(const Geom *g, Vec3 rd) {
    float b = g->oc.x*rd.x + g->oc.y*rd.y + g->oc.z*rd.z;
    float c = g->oc2 - g->r2;
    if (b > 0.0f && c > 0.0f) return -1.0f;
    float disc = b*b - c;
    if (disc < 0.0f) return -1.0f;
    float t = -b - sqrtf(disc);
    if (t > 1e-4f) return t;
    t = -b + sqrtf(disc);
    if (t > 1e-4f) return t;
    return -1.0f;
}

/* 水平平面求交（y = center.y，法线 +Y）。射线向上不可能命中脚下平面。 */
RT_KERNEL_INLINE float plane_intersect(const Geom *g, Vec3 ro, Vec3 rd) {
    if (rd.y >= 0.0f) return -1.0f;
    float t = (g->center.y - ro.y) / rd.y;
    return (t > 1e-4f) ? t : -1.0f;
}

RT_KERNEL_INLINE float geom_intersect(const Geom *g, Vec3 ro, Vec3 rd) {
    if (g->type == GEOM_SPHERE) return sphere_intersect(g, ro, rd);
    return plane_intersect(g, ro, rd);
}

RT_KERNEL_INLINE Vec3 geom_normal(const Geom *g, Vec3 p) {
    if (g->type == GEOM_SPHERE) {
        Vec3 n = vsub(p, g->center);
        n.x *= g->inv_r; n.y *= g->inv_r; n.z *= g->inv_r;
        return n;
    }
    return (Vec3){0.0f, 1.0f, 0.0f};
}

/* 预算每个球体投影到屏幕的像素 AABB（主射线剔除用）。相机朝 -Z。 */
RT_KERNEL_INLINE void scene_fit_boxes(Scene *sc, Vec3 cam_pos, float tan_half, float aspect,
                                      uint16_t W, uint16_t H) {
    for (uint8_t i = 0; i < sc->geom_n; i++) {
        Geom *g = &sc->geoms[i];
        if (g->type != GEOM_SPHERE) { g->sx0 = 1; g->sx1 = 0; continue; }
        g->oc.x = cam_pos.x - g->center.x;
        g->oc.y = cam_pos.y - g->center.y;
        g->oc.z = cam_pos.z - g->center.z;
        g->oc2  = g->oc.x*g->oc.x + g->oc.y*g->oc.y + g->oc.z*g->oc.z;
        float depth = cam_pos.z - g->center.z;
        if (depth < 0.1f) { g->sx0 = 1; g->sx1 = 0; continue; }
        float vx = g->center.x - cam_pos.x;
        float vy = g->center.y - cam_pos.y;
        float ndc_x = vx / depth * tan_half * aspect;
        float ndc_y = vy / depth * tan_half;
        float cx = (ndc_x + 1.0f) * 0.5f * W;
        float cy = (1.0f - ndc_y) * 0.5f * H;
        float ang = g->radius / depth;
        float rx = ang / (tan_half * aspect) * 0.5f * W + 1.0f;
        float ry = ang / tan_half * 0.5f * H + 1.0f;
        int16_t x0 = (int16_t)(cx - rx), x1 = (int16_t)(cx + rx);
        int16_t y0 = (int16_t)(cy - ry), y1 = (int16_t)(cy + ry);
        if (x0 < 0) x0 = 0;  if (y0 < 0) y0 = 0;
        if (x1 >= W) x1 = (int16_t)(W - 1);
        if (y1 >= H) y1 = (int16_t)(H - 1);
        g->sx0 = x0; g->sx1 = x1; g->sy0 = y0; g->sy1 = y1;
    }
}

/* 背景：按射线方向 y 做天空渐变（上蓝下暖灰） */
RT_KERNEL_INLINE void sky_color(Vec3 rd, float out[3]) {
    float t = 0.5f * (rd.y + 1.0f);
    out[0] = (1.0f - t) * 0.95f + t * 0.32f;
    out[1] = (1.0f - t) * 0.92f + t * 0.52f;
    out[2] = (1.0f - t) * 0.85f + t * 0.90f;
}

/* 阴影判定：命中点 p 沿法线偏移后，向方向光发阴影射线；任一球体遮挡即返回 1。 */
RT_KERNEL_INLINE int shadow_blocked(const Scene *sc, Vec3 p, Vec3 n, Vec3 light_dir) {
    Vec3 ro = vadd(p, vmul(n, 0.002f));
    for (uint8_t i = 0; i < sc->geom_n; i++) {
        const Geom *g = &sc->geoms[i];
        if (g->type == GEOM_PLANE) continue;
        if (geom_intersect(g, ro, light_dir) > 1e-3f) return 1;
    }
    return 0;
}

/*
 * 追踪一条射线，写入 RGB（0..1）。depth 为剩余递归深度。
 * exclude_hit 为需跳过的几何索引（反射弹射排除刚命中的凸体自身），-1=无排除。
 * 返回 1 命中几何体，0 天空。
 */
RT_KERNEL_INLINE int scene_trace(const Scene *sc, Vec3 ro, Vec3 rd, float rgb[3], int depth,
                                 int exclude_hit, uint16_t px, uint16_t py) {
    float best = 1e30f;
    int   hit  = -1;
    for (uint8_t i = 0; i < sc->geom_n; i++) {
        if (i == exclude_hit) continue;
        const Geom *g = &sc->geoms[i];
        /* 主射线按屏幕 AABB 剔除球体；反射弹射（depth>0）无屏幕坐标，不剔除。 */
        if (depth == 0 && g->type == GEOM_SPHERE &&
            (px < g->sx0 || px > g->sx1 || py < g->sy0 || py > g->sy1)) continue;
        float t = (depth == 0 && g->type == GEOM_SPHERE)
                  ? sphere_intersect_view(g, rd)
                  : geom_intersect(g, ro, rd);
        if (t > 0.0f && t < best) { best = t; hit = i; }
    }

    if (hit < 0) { sky_color(rd, rgb); return 0; }

    const Geom *hg = &sc->geoms[hit];
    Vec3 p = vadd(ro, vmul(rd, best));
    Vec3 n = geom_normal(hg, p);
    const Material *mat = &hg->mat;

    /* 棋盘地面：落点整数坐标奇偶判据；仅平面生效，球体保持自身 albedo。 */
    Vec3 albedo = mat->albedo;
    if (hg->type == GEOM_PLANE) {
        int ix = (int)(p.x >= 0 ? p.x : p.x - 1.0f);
        int iz = (int)(p.z >= 0 ? p.z : p.z - 1.0f);
        float g = (((ix ^ iz) & 1) == 0) ? 0.50f : 0.74f;
        albedo = (Vec3){g, g, g};
    }

    /* 多光照 Lambert：环境光打底，逐光累加漫反射；被阴影遮挡的光不计入。 */
    float shade = 0.25f;
    int need_shadow = (depth == 0 && mat->kind == MAT_MATTE);
    for (uint8_t li = 0; li < sc->light_n; li++) {
        const Light *L = &sc->lights[li];
        float diff = vdot(n, L->dir);
        if (diff < 0.0f) diff = 0.0f;
        if (need_shadow && L->cast_shadow && shadow_blocked(sc, p, n, L->dir)) continue;
        shade += 0.75f * L->intensity * diff / (float)sc->light_n;
    }
    if (shade > 1.0f) shade = 1.0f;

    Vec3 base = vmul(albedo, shade);

    if (mat->kind != MAT_MATTE && depth > 0) {
        Vec3 rr = vreflect(rd, n);
        float refl[3];
        scene_trace(sc, p, rr, refl, depth - 1, hit, 0, 0);

        if (mat->kind == MAT_METAL) {
            float ndotv = vdot(n, rd);
            if (ndotv < 0.0f) ndotv = 0.0f;
            float fres = 1.0f - ndotv;
            fres = fres * fres * fres * fres * fres;
            float mr = mat->mirror + (1.0f - mat->mirror) * fres;
            Vec3 weak = vmul(base, 0.40f);
            rgb[0] = weak.x * (1.0f - mr) + refl[0] * albedo.x * mr;
            rgb[1] = weak.y * (1.0f - mr) + refl[1] * albedo.y * mr;
            rgb[2] = weak.z * (1.0f - mr) + refl[2] * albedo.z * mr;
        } else {
            float mr = mat->mirror;
            rgb[0] = base.x * (1.0f - mr) + refl[0] * mr;
            rgb[1] = base.y * (1.0f - mr) + refl[1] * mr;
            rgb[2] = base.z * (1.0f - mr) + refl[2] * mr;
        }
    } else {
        rgb[0] = base.x; rgb[1] = base.y; rgb[2] = base.z;
    }
    return 1;
}

/* 按时间 t 更新动态球轨道（平面 / 静止球跳过）。公式与 master 端严格一致。 */
RT_KERNEL_INLINE void scene_update(Scene *s, float t) {
    for (uint8_t i = 0; i < s->geom_n; i++) {
        Geom *sp = &s->geoms[i];
        if (sp->type != GEOM_SPHERE) continue;
        if (sp->orbit_w == 0.0f) continue;
        float ang = sp->orbit_phase + sp->orbit_w * t;
        sp->center.x = sp->orbit_r * sinf(ang);
        sp->center.z = -2.2f + sp->orbit_r * cosf(ang) * 0.6f;
        if (sp->orbit_r > 1.0f) {
            sp->center.y = 0.5f + 0.1f * sinf(sp->spin_w * t + sp->orbit_phase);
        }
    }
}

/* 收到场景表后本地预算 r2 / inv_r（半径不变，只算一次）。 */
RT_KERNEL_INLINE void scene_budget_radii(Scene *s) {
    for (uint8_t i = 0; i < s->geom_n; i++) {
        Geom *g = &s->geoms[i];
        if (g->type == GEOM_SPHERE) {
            g->r2 = g->radius * g->radius;
            g->inv_r = 1.0f / g->radius;
        } else {
            g->r2 = 0.0f; g->inv_r = 0.0f;
        }
    }
}

/* ---- 相机投射（平台无关；参数由 master 下发的 CAM 帧填充） ---- */

typedef struct {
    Vec3    pos, fwd, right, up;
    float   tan_half, aspect;
    float   inv_w, inv_h;
    uint16_t w, h;
} Cam;

RT_KERNEL_INLINE void cam_fill(Cam *c, uint16_t w, uint16_t h,
                               Vec3 pos, Vec3 fwd, Vec3 right, Vec3 up,
                               float tan_half, float aspect) {
    c->pos = pos; c->fwd = fwd; c->right = right; c->up = up;
    c->tan_half = tan_half; c->aspect = aspect;
    c->w = w; c->h = h;
    c->inv_w = 1.0f / (float)w;
    c->inv_h = 1.0f / (float)h;
}

RT_KERNEL_INLINE void cam_pixel_ray(const Cam *c, uint16_t px, uint16_t py,
                                    Vec3 *ro, Vec3 *rd) {
    float ndc_x = ((float)px + 0.5f) * c->inv_w * 2.0f - 1.0f;
    float ndc_y = 1.0f - ((float)py + 0.5f) * c->inv_h * 2.0f;
    Vec3 dir = vadd(c->fwd,
               vadd(vmul(c->right, ndc_x * c->tan_half * c->aspect),
                    vmul(c->up,    ndc_y * c->tan_half)));
    *ro = c->pos;
    *rd = vnorm(dir);
}

/* 行基准：同一扫描行 py 固定，垂直（up）分量只算一次。 */
RT_KERNEL_INLINE Vec3 cam_row_base(const Cam *c, uint16_t py) {
    float ndc_y = 1.0f - ((float)py + 0.5f) * c->inv_h * 2.0f;
    return vadd(c->fwd, vmul(c->up, ndc_y * c->tan_half));
}

typedef struct { Vec3 right_k; float ndc_x; float step_x; } ColIter;

RT_KERNEL_INLINE ColIter cam_col_begin(const Cam *c) {
    ColIter ci;
    ci.right_k = vmul(c->right, c->tan_half * c->aspect);
    ci.ndc_x   = (0.5f * c->inv_w) * 2.0f - 1.0f;
    ci.step_x  = 2.0f * c->inv_w;
    return ci;
}

RT_KERNEL_INLINE void cam_col_ray(const Cam *c, Vec3 base, const ColIter *ci,
                                  Vec3 *ro, Vec3 *rd) {
    Vec3 dir = vadd(base, vmul(ci->right_k, ci->ndc_x));
    *ro = c->pos;
    *rd = vnorm(dir);
}

/* ---- 量化 / 打包（RGB565，小端） ---- */

RT_KERNEL_INLINE uint8_t q8(float v) {
    if (v < 0.0f) v = 0.0f;
    if (v > 1.0f) v = 1.0f;
    return (uint8_t)(v * 255.0f + 0.5f);
}

RT_KERNEL_INLINE uint16_t pack565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

#endif /* RT_KERNEL_H */
