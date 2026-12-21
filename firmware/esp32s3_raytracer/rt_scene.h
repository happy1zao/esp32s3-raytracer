/*
 * rt_scene.h - 光线追踪内核（模块化 · 数据驱动版）
 *
 * 分层与取舍：
 *  - float（ESP32-S3 Xtensa LX7 带 FPU，单精度硬件直跑）；
 *  - 几何 / 材质 / 光照全部表驱动：内核遍历几何数组，不写死球数、地面、光源数；
 *    新增几何体类型只需在 geom_intersect / geom_normal 加一个 case，新增场景只需
 *    在 scene_build 填一张表，光追求交/着色内核无需改动；
 *  - 材质分漫反射 Lambert（matte）、镜面反射（mirror，1 次递归弹射）；
 *  - 递归深度限 1（一次镜面反射），避免 S3 上射线数爆炸；
 *  - 热路径函数强制内联；本头文件不直接用 IRAM_ATTR（避免在 Arduino.h 之前展开段属性）。
 */
#ifndef RT_SCENE_H
#define RT_SCENE_H

#include <math.h>
#include <stdint.h>

#define RT_IRAM static inline __attribute__((always_inline))

/* 射线诊断计数开关：1=统计本帧阴影/反射射线条数并经日志带出（热路径有轻微开销）；0=关闭 */
#define RT_DEBUG_RAYS 0
#if RT_DEBUG_RAYS
volatile uint32_t g_dbg_shadow = 0;
volatile uint32_t g_dbg_refl   = 0;
#endif

/* A/B 诊断开关（经 RenderCmd.samples 位下发，默认 0=全开）：
 * 位0=1 关阴影射线；位1=1 关反射弹射；位2=1 跳过几何求交；位3=1 关闭屏幕 AABB 剔除。
 * 用于分离各段 render 成本，正式演示保持 0。 */
uint8_t g_diag_no_shadow = 0;
uint8_t g_diag_no_refl   = 0;
uint8_t g_diag_no_geom   = 0;
uint8_t g_diag_no_box    = 0;

typedef struct { float x, y, z; } Vec3;

RT_IRAM Vec3 vadd(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
RT_IRAM Vec3 vsub(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
RT_IRAM Vec3 vmul(Vec3 a, float s) { return {a.x*s, a.y*s, a.z*s}; }
RT_IRAM Vec3 vscale(Vec3 a, Vec3 b){ return {a.x*b.x, a.y*b.y, a.z*b.z}; }
RT_IRAM float vdot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
RT_IRAM float vlen(Vec3 a)         { return sqrtf(vdot(a,a)); }

/* 快速反平方根（Q_rsqrt + 一次 Newton 迭代），替代 1/sqrtf。
 * 硬件 sqrtf/除法在 LX7 FPU 上本就较快；此为 A/B 试探项，实测若负优化则回退 vnorm。 */
RT_IRAM float fast_invsqrt(float x) {
    float xhalf = 0.5f * x;
    union { float f; int32_t i; } u;
    u.f = x;
    u.i = 0x5f3759df - (u.i >> 1);
    u.f = u.f * (1.5f - xhalf * u.f * u.f);
    return u.f;
}
RT_IRAM Vec3 vnorm(Vec3 a) {
    float l2 = vdot(a, a);
    if (l2 < 1e-8f) return {0,0,0};
    return vmul(a, fast_invsqrt(l2));
}

/* 反射向量 r = d - 2*(d·n)*n（n 为单位法线） */
RT_IRAM Vec3 vreflect(Vec3 d, Vec3 n) {
    return vsub(d, vmul(n, 2.0f * vdot(d, n)));
}

/* ---- 几何类型 / 材质类型（表驱动枚举，新增类型在此扩展） ---- */
enum { GEOM_SPHERE = 0, GEOM_PLANE = 1 };
enum { MAT_MATTE   = 0, MAT_MIRROR = 1, MAT_METAL = 2 };

/* 材质：漫反射颜色 + 类型 + 反射权重
 *  MAT_MATTE  漫反射 Lambert；
 *  MAT_MIRROR 镜面反射（反射环境不染色，白镜）；
 *  MAT_METAL  金属：反射环境被 albedo 染色，弱漫反射 + 菲涅尔边缘增强。 */
typedef struct {
    Vec3    albedo;
    uint8_t kind;
    float   mirror;
} Material;

/* 统一几何表项：球体 / 平面。平面用 center.y 作为平面高度，法线恒为 +Y。
 * sx0..sy1 为该球投影到屏幕的像素 AABB（主射线剔除用；后方/无效球 sx0>sx1）。 */
typedef struct {
    uint8_t  type;
    Vec3     center;
    float    radius;
    Material mat;
    /* 动态轨道参数（仅球体使用；平面置 0） */
    float orbit_r, orbit_w, orbit_phase, spin_w;
    /* 预算值：半径平方（求交免每射线重乘）、半径倒数（法线免每命中除法） */
    float r2, inv_r;
    /* 视图预算：oc = 球心 - 相机位置；oc2 = |oc|²。相机固定，求交免每射线每球重算 */
    Vec3   oc;
    float  oc2;
    int16_t  sx0, sx1, sy0, sy1;
} Geom;

/* 方向光：dir 为单位方向（指向光源），color 为发光色，intensity 强度；
 * cast_shadow=1 时该光发射阴影射线（投影），=0 只贡献漫反射（省一轮几何求交）。 */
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

#define RT_MAX_DEPTH 1   /* 镜面递归弹射次数（1 = 只反射一次） */

/* ---- 单几何求交 / 法线（新增几何类型只改这里） ---- */

/* 球体求交：返回最近 t（>0），未命中返回 -1。
 * 标量直算（不构造 oc 向量临时），减少 Vec3 按值传参的栈对象与拷贝。 */
/* 通用球体求交：射线起点 ro 实时参与（反射/阴影射线起点为命中点，不能用视图预算）。 */
RT_IRAM float sphere_intersect(const Geom *g, Vec3 ro, Vec3 rd) {
    float ox = ro.x - g->center.x;
    float oy = ro.y - g->center.y;
    float oz = ro.z - g->center.z;
    float b = ox*rd.x + oy*rd.y + oz*rd.z;
    float c = ox*ox + oy*oy + oz*oz - g->r2;
    /* 快速剔除：球在射线后方且起点不在球内（c>0），直接跳过 sqrtf */
    if (b > 0.0f && c > 0.0f) return -1.0f;
    float disc = b*b - c;
    if (disc < 0.0f) return -1.0f;
    float t = -b - sqrtf(disc);
    if (t > 1e-4f) return t;
    t = -b + sqrtf(disc);
    if (t > 1e-4f) return t;
    return -1.0f;
}

/* 主射线专用：起点为相机（ro 忽略），直接复用预算 oc / oc2，省去每射线每球的减法与平方。 */
RT_IRAM float sphere_intersect_view(const Geom *g, Vec3 rd) {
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

/* 水平平面求交（y = center.y，法线 +Y）。射线向上（rd.y>=0）不可能命中脚下平面，
 * 直接跳过除法；相机在平面上方。 */
RT_IRAM float plane_intersect(const Geom *g, Vec3 ro, Vec3 rd) {
    if (rd.y >= 0.0f) return -1.0f;
    float t = (g->center.y - ro.y) / rd.y;
    return (t > 1e-4f) ? t : -1.0f;
}

/* 统一求交入口 */
RT_IRAM float geom_intersect(const Geom *g, Vec3 ro, Vec3 rd) {
    if (g->type == GEOM_SPHERE) return sphere_intersect(g, ro, rd);
    return plane_intersect(g, ro, rd);
}

/* 几何体在命中点的单位法线 */
RT_IRAM Vec3 geom_normal(const Geom *g, Vec3 p) {
    if (g->type == GEOM_SPHERE) {
        Vec3 n = vsub(p, g->center);
        n.x *= g->inv_r; n.y *= g->inv_r; n.z *= g->inv_r;
        return n;
    }
    return (Vec3){0.0f, 1.0f, 0.0f};
}

/* 预算每个球体投影到屏幕的像素 AABB（主射线剔除用）。
 * 相机固定朝 -Z：depth = cam_pos.z - center.z；小角近似投影半径 r/depth。
 * 后方/过近的球标为无效（sx0>sx1）。AABB 外扩 1px 保守，避免边缘剔除漏球。 */
RT_IRAM void scene_fit_boxes(Scene *sc, Vec3 cam_pos, float tan_half, float aspect,
                             uint16_t W, uint16_t H) {
    for (uint8_t i = 0; i < sc->geom_n; i++) {
        Geom *g = &sc->geoms[i];
        if (g->type != GEOM_SPHERE) { g->sx0 = 1; g->sx1 = 0; continue; }
        /* 预算球心到相机向量 oc = ro - center 及其模方（求交免每射线重算） */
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
RT_IRAM void sky_color(Vec3 rd, float out[3]) {
    float t = 0.5f * (rd.y + 1.0f);
    out[0] = (1.0f - t) * 0.95f + t * 0.32f;
    out[1] = (1.0f - t) * 0.92f + t * 0.52f;
    out[2] = (1.0f - t) * 0.85f + t * 0.90f;
}

/* 阴影判定：命中点 p 沿法线偏移后，向指定方向光发阴影射线；
 * 任一球体在前方遮挡即返回 1。平面不参与阴影（阴影射线朝光向上，脚下平面不自遮挡）。 */
RT_IRAM int shadow_blocked(const Scene *sc, Vec3 p, Vec3 n, Vec3 light_dir) {
#if RT_DEBUG_RAYS
    g_dbg_shadow++;
#endif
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
 * exclude_hit 为需跳过的几何索引（反射弹射排除刚命中的凸体自身，避免自交），-1=无排除。
 * 返回 1 命中几何体，0 天空。
 */
RT_IRAM int scene_trace(const Scene *sc, Vec3 ro, Vec3 rd, float rgb[3], int depth,
                        int exclude_hit, uint16_t px, uint16_t py) {
#if RT_DEBUG_RAYS
    if (depth < RT_MAX_DEPTH) g_dbg_refl++;   /* 反射弹射射线计数 */
#endif
    if (g_diag_no_geom) { sky_color(rd, rgb); return 0; }   /* A/B：跳过几何遍历 */
    float best = 1e30f;
    int   hit  = -1;
    for (uint8_t i = 0; i < sc->geom_n; i++) {
        if (i == exclude_hit) continue;
        const Geom *g = &sc->geoms[i];
        /* 主射线按屏幕 AABB 剔除球体：像素不在球投影框内则跳过二次方程求交；
         * 反射弹射（depth>0）无屏幕坐标，不做此剔除。 */
        if (!g_diag_no_box && depth == 0 && g->type == GEOM_SPHERE &&
            (px < g->sx0 || px > g->sx1 || py < g->sy0 || py > g->sy1)) continue;
        /* 主射线起点为相机，复用视图预算 oc；反射/阴影射线起点为命中点，走通用实时求交 */
        float t = (depth == 0 && g->type == GEOM_SPHERE)
                  ? sphere_intersect_view(g, rd)
                  : geom_intersect(g, ro, rd);
        if (t > 0.0f && t < best) { best = t; hit = i; }
    }

    if (hit < 0) { sky_color(rd, rgb); return 0; }

    const Geom *hg = &sc->geoms[hit];
    Vec3 p = vadd(ro, vmul(rd, best));
    Vec3 n = geom_normal(hg, p);
    const Material *mat = &hg->mat;   /* 指针访问，避免整段 Material 结构体栈拷贝 */

    /* 棋盘地面：用落点整数坐标奇偶位判据，避免 floorf/fmodf 走 libm；
     * 仅对平面几何生效，球体保持自身 albedo。 */
    Vec3 albedo = mat->albedo;
    if (hg->type == GEOM_PLANE) {
        int ix = (int)(p.x >= 0 ? p.x : p.x - 1.0f);
        int iz = (int)(p.z >= 0 ? p.z : p.z - 1.0f);
        float g = (((ix ^ iz) & 1) == 0) ? 0.50f : 0.74f;
        albedo = (Vec3){g, g, g};
    }

    /* 多光照 Lambert：环境光打底，逐光累加漫反射；被阴影遮挡的光不计入。
     * 阴影射线只在主射线命中点（depth==0）且漫反射材质时发送；镜面/金属由
     * 反射色主导，跳过阴影求交。 */
    float shade = 0.25f;
    int need_shadow = (depth == 0 && mat->kind == MAT_MATTE && !g_diag_no_shadow);
    for (uint8_t li = 0; li < sc->light_n; li++) {
        const Light *L = &sc->lights[li];
        float diff = vdot(n, L->dir);
        if (diff < 0.0f) diff = 0.0f;
        if (need_shadow && L->cast_shadow && shadow_blocked(sc, p, n, L->dir)) continue;
        shade += 0.75f * L->intensity * diff / (float)sc->light_n;
    }
    if (shade > 1.0f) shade = 1.0f;

    /* 基底即 albedo × shade（light_color 走光照强度，不再做冗余向量乘） */
    Vec3 base = vmul(albedo, shade);

    if (mat->kind != MAT_MATTE && depth > 0 && !g_diag_no_refl) {
        Vec3 rr = vreflect(rd, n);
        float refl[3];
        scene_trace(sc, p, rr, refl, depth - 1, hit, 0, 0);   /* 排除自身凸体；反射不做 AABB 剔除 */

        if (mat->kind == MAT_METAL) {
            /* 金属：反射环境被 albedo 染色（反射带自身色）；弱漫反射基底；
             * 菲涅尔——视线掠射（边缘）时反射权重抬高。 */
            float ndotv = vdot(n, rd);
            if (ndotv < 0.0f) ndotv = 0.0f;
            float fres = 1.0f - ndotv;
            fres = fres * fres * fres * fres * fres;            /* ^5 边缘增强 */
            float mr = mat->mirror + (1.0f - mat->mirror) * fres;
            Vec3 weak = vmul(base, 0.40f);                       /* 彩金属保留可观自身色 */
            rgb[0] = weak.x * (1.0f - mr) + refl[0] * albedo.x * mr;
            rgb[1] = weak.y * (1.0f - mr) + refl[1] * albedo.y * mr;
            rgb[2] = weak.z * (1.0f - mr) + refl[2] * albedo.z * mr;
        } else {
            /* 镜面：反射环境不染色（白镜），基底漫反射按权重混入 */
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

/* ---- 场景预设（新增场景只在这里填表，不动内核） ---- */

/* 预设 0：经典三球 + 棋盘地面，单方向光；三球均为金属反光表面（银/红/蓝金属） */
RT_IRAM void build_preset_classic(Scene *s) {
    s->geom_n = 0;
    Geom *g;
    /* 0: 中央银金属球（高反射，近白 albedo 不显著染色） */
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_SPHERE, {0.0f, 0.8f, -2.2f}, 0.8f,
                 {{0.92f, 0.94f, 0.98f}, MAT_METAL, 0.70f},
                 0.35f, 0.6f, 0.0f, 1.2f };
    /* 1: 左红金属球（反射染红） */
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_SPHERE, {-1.4f, 0.5f, -2.0f}, 0.5f,
                 {{0.85f, 0.22f, 0.18f}, MAT_METAL, 0.55f},
                 1.55f, 0.9f, 2.1f, 0.0f };
    /* 2: 右蓝金属球（反射染蓝） */
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_SPHERE, {1.5f, 0.55f, -2.3f}, 0.55f,
                 {{0.20f, 0.50f, 0.85f}, MAT_METAL, 0.55f},
                 1.65f, -0.7f, 4.0f, 0.0f };
    /* 3: 棋盘地面 */
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_PLANE, {0.0f, 0.0f, 0.0f}, 0.0f,
                 {{0.74f, 0.74f, 0.74f}, MAT_MATTE, 0.0f},
                 0.0f, 0.0f, 0.0f, 0.0f };

    s->light_n = 1;
    s->lights[0] = (Light){ vnorm((Vec3){0.5f, 1.0f, 0.35f}),
                           {1.0f, 1.0f, 1.0f}, 1.0f, 1 };
}

/* 预设 1：竞技场 —— 更多球体 + 双方向光 + 混合材质（高难度，验证内核通用性） */
RT_IRAM void build_preset_arena(Scene *s) {
    s->geom_n = 0;
    Geom *g;
    /* 中央大镜面球 */
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_SPHERE, {0.0f, 0.9f, -2.4f}, 0.85f,
                 {{0.90f, 0.93f, 0.97f}, MAT_MIRROR, 0.82f},
                 0.30f, 0.5f, 0.0f, 1.0f };
    /* 环绕漫反射彩球（红 / 绿 / 蓝 / 黄），不同轨道半径与相位 */
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_SPHERE, {-1.6f, 0.5f, -2.0f}, 0.5f,
                 {{0.90f, 0.28f, 0.26f}, MAT_MATTE, 0.0f},
                 1.70f, 0.8f, 0.0f, 0.0f };
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_SPHERE, {1.6f, 0.55f, -2.2f}, 0.55f,
                 {{0.28f, 0.62f, 0.92f}, MAT_MATTE, 0.0f},
                 1.75f, -0.7f, 1.3f, 0.0f };
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_SPHERE, {-0.9f, 0.42f, -2.9f}, 0.42f,
                 {{0.34f, 0.80f, 0.38f}, MAT_MATTE, 0.0f},
                 1.10f, 1.1f, 2.6f, 0.0f };
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_SPHERE, {1.0f, 0.40f, -3.0f}, 0.40f,
                 {{0.92f, 0.78f, 0.22f}, MAT_MATTE, 0.0f},
                 1.20f, -0.9f, 4.0f, 0.0f };
    /* 侧置小镜面球（第二反射体） */
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_SPHERE, {2.0f, 0.7f, -1.6f}, 0.45f,
                 {{0.85f, 0.88f, 0.92f}, MAT_MIRROR, 0.78f},
                 0.0f, 0.0f, 0.0f, 0.0f };
    /* 棋盘地面 */
    g = &s->geoms[s->geom_n++];
    *g = (Geom){ GEOM_PLANE, {0.0f, 0.0f, 0.0f}, 0.0f,
                 {{0.74f, 0.74f, 0.74f}, MAT_MATTE, 0.0f},
                 0.0f, 0.0f, 0.0f, 0.0f };

    /* 双方向光：主暖光投影，侧冷补光只照明不投影（省一半阴影射线） */
    s->light_n = 2;
    s->lights[0] = (Light){ vnorm((Vec3){0.5f, 1.0f, 0.35f}),
                            {1.0f, 0.96f, 0.88f}, 1.0f, 1 };
    s->lights[1] = (Light){ vnorm((Vec3){-0.6f, 0.7f, -0.3f}),
                            {0.70f, 0.82f, 1.0f}, 0.55f, 0 };
}

/* 按 preset 构建场景：0=classic，1=arena；未知值回落 classic */
RT_IRAM void scene_build(Scene *s, uint8_t preset) {
    if (preset == 1) build_preset_arena(s);
    else             build_preset_classic(s);
    /* 预算球体 r2 / inv_r（radius 在动态轨道中不变，只算一次） */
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

/* 兼容旧接口：默认 classic 预设 */
RT_IRAM void scene_init(Scene *s) { scene_build(s, 0); }

/* 按时间 t 更新动态球轨道（遍历球体几何，平面 / 静止球跳过） */
RT_IRAM void scene_update(Scene *s, float t) {
    for (uint8_t i = 0; i < s->geom_n; i++) {
        Geom *sp = &s->geoms[i];
        if (sp->type != GEOM_SPHERE) continue;
        if (sp->orbit_w == 0.0f) continue;   /* 静止球：保留初始 center */
        float ang = sp->orbit_phase + sp->orbit_w * t;
        sp->center.x = sp->orbit_r * sinf(ang);
        sp->center.z = -2.2f + sp->orbit_r * cosf(ang) * 0.6f;
        if (sp->orbit_r > 1.0f) {
            sp->center.y = 0.5f + 0.1f * sinf(sp->spin_w * t + sp->orbit_phase);
        }
    }
}

#endif /* RT_SCENE_H */
