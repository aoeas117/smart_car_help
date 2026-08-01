/**********************************************************************************************************************
 * \file control_park.c
 * \brief 倒车入库路径生成 —— 直线 + 90° 圆弧 + 直线, 全程倒车
 *
 * 几何推导见 control_park.h 的头注释。这里只补一处最容易搞错的地方:
 *
 *   倒车时瞬时转动中心 (ICR) 在车身的哪一侧?
 *
 *   车在原点朝 +x, ICR 在 (0, c)。刚体绕 ICR 以角速度 ω 转动, 原点的速度
 *   v = ω·ẑ × (原点 − ICR) = ω·ẑ × (0, −c) = ω·(c, 0)。
 *     前进 (v_x > 0) 要求 ω·c > 0
 *     倒车 (v_x < 0) 要求 ω·c < 0
 *   所以 *倒车* 且车身逆时针转 (ω>0) 时, c < 0 —— ICR 在车身 *右* 侧。
 *   这正是"倒车右打舵, 车尾甩向右, 车身逆时针转"的日常经验。
 *
 *   右后方库位需要车尾甩向右 → ω>0 → 车身净转 +90°。
 *   左后方库位反之, 净转 −90°。
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_park.h"
#include "control_kconfig.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define PARK_HALF_PI  1.57079632679f

/* =========================================================================
 * 1. 默认参数
 * ========================================================================= */

void park_get_default_config(park_config_t* cfg)
{
    if (!cfg) return;

    cfg->turn_radius   = PARK_TURN_RADIUS_M;
    cfg->backup_before = PARK_BACKUP_BEFORE_M;
    cfg->slot_depth    = PARK_SLOT_DEPTH_M;
    cfg->step          = PARK_WAYPOINT_STEP_M;
    cfg->speed         = PARK_SPEED_MS;
}

/* -------------------------------------------------------------------------
 * 参数消毒: 半径不得小于机械最小转弯半径, 步长不得为 0
 * ------------------------------------------------------------------------- */
static void park_sanitize(park_config_t* c)
{
    if (c->turn_radius < ACK_MIN_TURN_RADIUS_M)
        c->turn_radius = ACK_MIN_TURN_RADIUS_M;

    if (c->backup_before < 0.0f) c->backup_before = 0.0f;
    if (c->slot_depth    < 0.0f) c->slot_depth    = 0.0f;

    if (c->step < 0.01f) c->step = 0.01f;   /* 1cm 下限, 免得点数爆掉 */

    if (c->speed <= 0.0f) c->speed = PARK_SPEED_MS;
}

/* =========================================================================
 * 2. 点数预估
 * ========================================================================= */

uint16_t park_required_points(const park_config_t* cfg)
{
    park_config_t c;
    float arc_len;
    uint32_t n1, n2, n3;

    if (!cfg) { park_get_default_config(&c); }
    else      { c = *cfg; }
    park_sanitize(&c);

    arc_len = c.turn_radius * PARK_HALF_PI;      /* 90° 弧长 = R·π/2 */

    /* 每段至少 1 个点 (段长为 0 时只留段末端点) */
    n1 = (uint32_t)(c.backup_before / c.step) + 1u;
    n2 = (uint32_t)(arc_len         / c.step) + 1u;
    n3 = (uint32_t)(c.slot_depth    / c.step) + 1u;

    if (n1 + n2 + n3 > 0xFFFFu) return 0xFFFFu;
    return (uint16_t)(n1 + n2 + n3);
}

/* =========================================================================
 * 3. 最终位姿解析解
 * ========================================================================= */

void park_predict_final_pose(float x0, float y0, float theta0,
                             park_side_t side, const park_config_t* cfg,
                             float* x1, float* y1, float* theta1)
{
    park_config_t c;
    float sigma, dxb, dyb, ct, st, th;

    if (!cfg) { park_get_default_config(&c); }
    else      { c = *cfg; }
    park_sanitize(&c);

    sigma = (side == PARK_SIDE_LEFT_REAR) ? 1.0f : -1.0f;

    /* 车身系偏移 (见头文件) */
    dxb = -(c.backup_before + c.turn_radius);
    dyb =  sigma * (c.turn_radius + c.slot_depth);

    ct = cosf(theta0);
    st = sinf(theta0);

    /* 车身系 → 世界系: x_w = x0 + dxb·cosθ − dyb·sinθ ... */
    if (x1) *x1 = x0 + dxb * ct - dyb * st;
    if (y1) *y1 = y0 + dxb * st + dyb * ct;

    th = theta0 + sigma * PARK_HALF_PI;   /* NED yaw: sigma=−1→右後→yaw−90° */
    while (th >  M_PI) th -= 2.0f * M_PI;
    while (th < -M_PI) th += 2.0f * M_PI;
    if (theta1) *theta1 = th;
}

/* =========================================================================
 * 4. 路径生成
 * ========================================================================= */

uint16_t park_generate(waypoint_t* out, uint16_t cap,
                       float x0, float y0, float theta0,
                       park_side_t side, const park_config_t* cfg)
{
    park_config_t c;
    float sigma, v_rev;
    float ct, st;
    float fwd_x, fwd_y;        /* 车头单位向量 */
    float left_x, left_y;      /* 车身左向单位向量 */
    float icr_x, icr_y;        /* 圆弧的转动中心 (世界系) */
    float r0_x, r0_y;          /* 圆弧起点相对 ICR 的向量 */
    float arc_x, arc_y;        /* 圆弧起点 (= 阶段1 终点) */
    float arc_len, dtheta_total;
    uint16_t need, idx = 0;
    uint32_t n1, n2, n3, i;

    if (!out || cap == 0) return 0;

    if (!cfg) { park_get_default_config(&c); }
    else      { c = *cfg; }
    park_sanitize(&c);

    need = park_required_points(&c);
    /* 容量不足就整条不生成 —— 半条倒车路径比没有路径更危险:
     * 车会倒到库外某个点就判 path_complete, 上层以为入库成功了。 */
    if (need == 0 || need > cap) return 0;

    sigma = (side == PARK_SIDE_LEFT_REAR) ? 1.0f : -1.0f;
    v_rev = -c.speed;                       /* 负速度 = 倒车, 见头文件 */

    /* theta0 为 NED yaw (CW 正, 北=0). 内部几何使用 CCW 数学角:
     *   fwd = (cos(-θ), sin(-θ)) = (cosθ, -sinθ)
     *   left = rotate fwd by +90° CCW = (sinθ, cosθ) */
    ct = cosf(theta0);
    st = sinf(theta0);

    fwd_x  =  ct;   fwd_y  = -st;
    left_x =  st;   left_y =  ct;           /* 车身左向 (NED yaw 下) */

    arc_len      = c.turn_radius * PARK_HALF_PI;
    dtheta_total = -sigma * PARK_HALF_PI;   /* 内部 CCW 角: 右后→+90°, 左后→−90° */

    n1 = (uint32_t)(c.backup_before / c.step) + 1u;
    n2 = (uint32_t)(arc_len         / c.step) + 1u;
    n3 = (uint32_t)(c.slot_depth    / c.step) + 1u;

    /* ---------------------------------------------------------------
     * 阶段 1: 沿车身轴线直线倒车 d1
     * --------------------------------------------------------------- */
    for (i = 1; i <= n1; i++) {
        float s = c.backup_before * (float)i / (float)n1;
        out[idx].x            = x0 - fwd_x * s;     /* 倒车 = 沿 −车头 方向 */
        out[idx].y            = y0 - fwd_y * s;
        out[idx].target_speed = v_rev;
        out[idx].lookahead    = 0.0f;               /* 0 = 用全局前视距离 */
        idx++;
    }

    arc_x = x0 - fwd_x * c.backup_before;
    arc_y = y0 - fwd_y * c.backup_before;

    /* ---------------------------------------------------------------
     * 阶段 2: 90° 圆弧倒车
     *
     * ICR 在车身 *−σ* 侧 (右后方库位 σ=−1 → ICR 在车身左?? 不是):
     *   头文件的推导给出倒车时 ω 与 ICR 侧向偏移 c 异号。
     *   ω 的符号 = dtheta_total 的符号 = −σ。
     *   所以 c 的符号 = +σ ... 反过来说 ICR = arc点 + σ·R·(车身左向)?
     *
     * 直接用最终位姿反推更不容易错, 也和 park_predict_final_pose 自洽:
     *   车身系里 ICR 在 (0, c), 且阶段2 的净位移必须是
     *       Δx_b = −R,  Δy_b = σ·R
     *   取 c = σ·R 代入旋转可验证 (见 test_park_geometry.c 的数值检查)。
     * --------------------------------------------------------------- */
    icr_x = arc_x + left_x * (sigma * c.turn_radius);
    icr_y = arc_y + left_y * (sigma * c.turn_radius);

    r0_x = arc_x - icr_x;
    r0_y = arc_y - icr_y;

    for (i = 1; i <= n2; i++) {
        float phi = dtheta_total * (float)i / (float)n2;
        float cp  = cosf(phi), sp = sinf(phi);
        out[idx].x            = icr_x + r0_x * cp - r0_y * sp;
        out[idx].y            = icr_y + r0_x * sp + r0_y * cp;
        out[idx].target_speed = v_rev;
        out[idx].lookahead    = 0.0f;
        idx++;
    }

    /* ---------------------------------------------------------------
     * 阶段 3: 沿库位轴线直线倒入库内 d2
     * --------------------------------------------------------------- */
    {
        float th1 = theta0 + sigma * PARK_HALF_PI;  /* NED yaw: sigma=−1→右后→CCW→yaw−90° */
        float f1x = cosf(th1), f1y = sinf(th1);
        float sx  = out[idx - 1].x, sy = out[idx - 1].y;

        for (i = 1; i <= n3; i++) {
            float s = c.slot_depth * (float)i / (float)n3;
            out[idx].x            = sx - f1x * s;
            out[idx].y            = sy - f1y * s;
            out[idx].target_speed = v_rev;
            out[idx].lookahead    = 0.0f;
            idx++;
        }
    }

    return idx;
}
