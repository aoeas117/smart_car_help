/**********************************************************************************************************************
 * \file control_path.c
 * \brief Path planner — Pure Pursuit waypoint tracker + speed profiler.
 *
 * Pure Pursuit algorithm:
 *   1. Find the waypoint on the path that is closest to the lookahead distance
 *      ahead of the vehicle (advance current index as waypoints are reached).
 *   2. Compute the bearing α from vehicle to that lookahead point.
 *   3. Curvature κ = 2·sin(α) / Ld  →  ω_cmd = v · κ.
 *   4. Speed profile: ramp toward target_speed of the active segment with
 *      deceleration preview based on curvature ahead.
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_path.h"
#include "control_kconfig.h"    /* PATH_MAX_LAT_ACCEL_MS2 / PATH_REVERSE_LD_SCALE / PATH_STOP_SPEED_MS */
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* =========================================================================
 * 1. Default Configuration
 * ========================================================================= */

static const path_config_t kDefaultConfig = {
    .mode             = PATH_MODE_DIRECT,
    .lookahead_min    = 0.5f,
    .lookahead_gain   = 0.3f,
    .max_speed        = 2.0f,
    .max_accel        = 1.0f,
    .max_decel        = 1.5f,
    .max_omega        = 3.0f,
    .goal_tolerance   = 0.2f,
    .stanley_k        = 0.5f,
    .stanley_k_soft   = 1.0f,
};

/* =========================================================================
 * 2. Static Helpers
 * ========================================================================= */

/** Euclidean distance between two 2-D points */
static inline float dist2d(float x1, float y1, float x2, float y2)
{
    float dx = x2 - x1, dy = y2 - y1;
    return sqrtf(dx * dx + dy * dy);
}

/** Angle of vector (dx, dy) in world frame, [-π, π] */
static inline float vec_angle(float dx, float dy)
{
    return atan2f(dy, dx);
}

/** Wrap angle to [-π, π] */
static inline float wrap_pi(float a)
{
    while (a >  M_PI) a -= 2.0f * M_PI;
    while (a < -M_PI) a += 2.0f * M_PI;
    return a;
}

/**
 * @brief 求前视点 —— 前视圆与路径折线的交点 (不是最近的航点)。
 *
 * 原来的实现只在 *航点* 里挑第一个距离 ≥ Ld 的, 于是当 Ld 落在两个航点
 * 之间时, 目标点会在两点间来回跳, 方向盘跟着抖。航点越稀这个问题越明显。
 *
 * 现在解线段与圆 |p1 + t·(p2−p1) − pos| = Ld:
 *     a·t² + b·t + c = 0,  a=|d|², b=2(f·d), c=|f|²−Ld²   (d=p2−p1, f=p1−pos)
 * 取较大根 (更靠路径前方的那个交点), t 必须落在 [0,1] 内。
 * 从当前段开始往前扫, 找到第一个有交点的段即返回。
 *
 * @param  lx, ly [out] 前视点坐标
 * @return false = 路径为空
 */
static bool lookahead_point(const path_planner_t* planner,
                            float px, float py, float Ld,
                            float* lx, float* ly)
{
    const path_t* p = &planner->path;
    uint16_t n = p->count;
    uint16_t k, start;

    if (n == 0) return false;
    if (n == 1) { *lx = p->points[0].x; *ly = p->points[0].y; return true; }

    /* 扫描起点提前一段 —— 从 (current−1 → current) 开始, 而不是从 current 开始。
     *
     * 为什么 (KI-003): 航点推进发生在本函数 *之前*。如果车辆位姿恰好落在
     * 某个航点的到达半径内 (最典型的是 RCP "location" 把位姿复位成 (0,0),
     * 而路径首点也在 (0,0)), 那个航点会在第一拍就被判"已通过", current 从
     * 0 跳到 1。此时若只从 current=1 开始扫, 段 (1→2) 可能离车好几米,
     * 前视圆够不着, 于是一路扫到最后命中了 *回程* 的某一段 —— 前视点指向
     * 完全相反的方向, 车立刻朝反方向冲出去。
     *
     * 提前一段之后, 刚刚被跳过的那一段 (0→1) 仍在候选里, 前视圆能正常
     * 命中它, 得到方向正确的前视点。
     *
     * 代价: 多扫一段。车辆已经真正走过 (current−1) 那一段时, 前视圆通常
     * 与它不相交 (圆心已经走过去了), 所以不会把车往回拽; 即使相交, 取的也是
     * 较大根 (段上更靠前的交点), 方向仍然沿路径前进。 */
    if (p->current > 0)      start = (uint16_t)(p->current - 1);
    else if (p->cyclic)      start = (uint16_t)(n - 1);   /* 循环路径回绕到末段 */
    else                     start = 0;                   /* 已经是首段, 无更早的段 */

    /* 扫 n+1 段: 起点提前了一段, 所以比原来多一段才能覆盖完整条路径。
     *   非循环: 段为 (0,1)...(n-2,n-1), 走到 i1 回绕成 0 就说明没段了
     *   循环:   段为 (i,(i+1)%n), 最多绕一圈 */
    for (k = 0; k <= n; k++) {
        uint16_t i0, i1;
        float x1, y1, x2, y2, dx, dy, fx, fy, a, b, c, disc, t;

        i0 = (uint16_t)((start + k) % n);
        i1 = (uint16_t)((i0 + 1) % n);
        if (!p->cyclic && i1 == 0) break;        /* 非循环路径的末尾 */

        x1 = p->points[i0].x;  y1 = p->points[i0].y;
        x2 = p->points[i1].x;  y2 = p->points[i1].y;
        dx = x2 - x1;          dy = y2 - y1;
        fx = x1 - px;          fy = y1 - py;

        a = dx * dx + dy * dy;
        if (a < 1e-9f) continue;                 /* 重合点, 跳过 */

        b = 2.0f * (fx * dx + fy * dy);
        c = fx * fx + fy * fy - Ld * Ld;

        disc = b * b - 4.0f * a * c;
        if (disc < 0.0f) continue;               /* 该段与前视圆不相交 */

        disc = sqrtf(disc);
        t = (-b + disc) / (2.0f * a);            /* 较大根 = 更靠前 */
        if (t >= 0.0f && t <= 1.0f) {
            *lx = x1 + t * dx;
            *ly = y1 + t * dy;
            return true;
        }
    }

    /* 没有交点 = 前视圆比剩余路径还远 (接近终点) → 直接瞄准终点 */
    *lx = p->points[n - 1].x;
    *ly = p->points[n - 1].y;
    return true;
}

/**
 * @brief 判断某个航点是否已经通过。
 *
 * 原来只看"距离 < goal_tolerance"。切弯时车会从内侧抄过去, 始终进不了那个
 * 圆, 于是卡在同一个航点上打转。这里补上过线判据: 以该点处的路径切向做
 * 垂线, 车越过垂线就算通过。
 */
static bool waypoint_passed(const path_t* p, uint16_t idx,
                            float px, float py, float tol)
{
    const waypoint_t* wp;
    float dx, dy, tx, ty;

    if (idx >= p->count) return true;
    wp = &p->points[idx];

    dx = px - wp->x;
    dy = py - wp->y;
    if ((dx * dx + dy * dy) < (tol * tol)) return true;   /* 进了到达半径 */

    /* ---- 过线判据的切向必须取 *入边* (上一点 → 本点), 不能取出边 ----
     *
     * 原来取的是 *出边* (本点 → 下一点), 那在拐角处量的是完全错误的轴, 结果是
     * 航点被成片提前判"已通过":
     *
     *   以 kTestPath 为例, waypoint[1]=(北5,东0), 它的出边指向正东 (去 (5,5))。
     *   于是 dot = (车−该点)·(0,5) 只反映车的 *东向* 分量, 完全不看车在北向上
     *   还差 4.5 m。车只要有 1 cm 的东向偏差就判"已通过" —— 而实车的 EKF 位姿
     *   横向噪声远大于 1 cm。
     *
     *   实测/仿真后果: 车刚走出 0.4 m, current 就从 0 跳到 5 (progress 83%),
     *   之后随噪声正负在 5→3→2 之间来回跳, progress 甚至 *倒退*。
     *   目标航点每拍乱换 → 前视点乱跳 → 轨迹乱走; 非循环路径下 current 一路
     *   march 到 count 就置 path_complete, 车原地停死且不可恢复
     *   ("走不完一条直线就停"、"prog 卡在中间某个值")。
     *
     * 取入边就对了: 判据变成"车在 *接近这个点的那个方向* 上是否已经越过它",
     * 这才是"通过航点"的物理含义。
     *   waypoint[1] 入边 = (5,0)−(0.3,0) = 正北 → 车必须真的开过北 5 m 才算通过 ✓
     *
     * 原本引入过线判据要解决的问题 (切弯时车从内侧抄过去, 进不了到达半径,
     * 卡在同一个航点上打转) 依然解决 —— 车从内侧抄过拐角时, 它同样会越过
     * "入边在该点处的垂线", 而且触发得比用出边更早更稳。 */
    if (idx > 0) {
        tx = wp->x - p->points[idx - 1].x;                /* 入边 */
        ty = wp->y - p->points[idx - 1].y;
    } else if (p->cyclic && p->count > 1) {
        tx = wp->x - p->points[p->count - 1].x;           /* 循环路径: 首点的入边来自末点 */
        ty = wp->y - p->points[p->count - 1].y;
    } else if (p->count > 1) {
        /* 非循环路径的首点没有入边, 只能用出边。
         * 语义是"车已经开过起点了", 配合 lookahead_point() 提前一段的扫描
         * (见那里 KI-003 的说明) 是安全的。 */
        tx = p->points[1].x - wp->x;
        ty = p->points[1].y - wp->y;
    } else {
        return false;                                     /* 单点路径, 只看半径 */
    }

    return (dx * tx + dy * ty) > 0.0f;                    /* 已越过垂线 */
}

/**
 * @brief 路径剩余长度 (从当前航点起沿折线累加), 用于终点减速。
 *
 * @param cap 累加超过这个距离就提前返回 —— 这个函数跑在 250Hz 控制中断里,
 *            而录制路径可能有几百个点, 每拍全量遍历是浪费。终点减速约束
 *            只在剩余距离 < v_max²/(2·decel) 时才起作用 (默认几何下约
 *            1.3 m), 超出部分算不算都不影响结果。
 */
static float remaining_distance(const path_t* p, float px, float py, float cap)
{
    float d;
    uint16_t i;

    if (p->count == 0 || p->current >= p->count) return 0.0f;

    d = dist2d(px, py, p->points[p->current].x, p->points[p->current].y);
    for (i = p->current; i + 1 < p->count; i++) {
        if (d >= cap) return d;              /* 够远了, 约束不起作用 */
        d += dist2d(p->points[i].x,     p->points[i].y,
                    p->points[i + 1].x, p->points[i + 1].y);
    }
    return d;
}

/**
 * @brief Speed ramp: accelerate or decelerate toward target with limits.
 */
static float ramp_speed(float current, float target, float accel, float decel, float dt)
{
    float delta = target - current;
    float max_delta;

    if (delta > 0.0f) {
        max_delta = accel * dt;
    } else {
        max_delta = decel * dt;
    }

    if (delta >  max_delta) delta =  max_delta;
    if (delta < -max_delta) delta = -max_delta;

    return current + delta;
}

/* =========================================================================
 * 3. API Implementation
 * ========================================================================= */

bool path_init(path_planner_t* planner, const path_config_t* config)
{
    if (!planner) return false;

    if (config) planner->config = *config;
    else        planner->config = kDefaultConfig;

    memset(&planner->path, 0, sizeof(planner->path));
    planner->current_speed  = 0.0f;
    planner->v_cmd          = 0.0f;
    planner->omega_cmd      = 0.0f;
    planner->path_progress  = 0.0f;
    planner->path_complete  = true;
    planner->direct_v       = 0.0f;
    planner->direct_omega   = 0.0f;
    planner->ramp_target_v  = 0.0f;
    planner->ramp_current_v = 0.0f;

    return true;
}

bool path_load(path_planner_t* planner, const waypoint_t* points,
               uint16_t count, bool cyclic)
{
    if (!planner || !points || count == 0) return false;

    /* 载入路径即意味着要跟踪它。
     * planner 的默认模式是 PATH_MODE_DIRECT (透传 direct_v/direct_omega,
     * 二者恒为 0), 不在这里切过来的话 CHASSIS_MODE_AUTO 下 path_update()
     * 只会输出 (0,0) —— 自动模式等于空跑, 这是原来的行为。
     * 已经显式选了 STANLEY 的调用方保持不变。 */
    if (planner->config.mode == PATH_MODE_DIRECT) {
        planner->config.mode = PATH_MODE_PURSUIT;
    }

    /* 注意: 这里只存指针, 不是深拷贝 (见 control_path.h 的说明)。
     * points 必须是 static / 全局存储, 不能是调用方栈上的局部数组。 */
    planner->path.points   = points;
    planner->path.count    = count;
    planner->path.current  = 0;
    planner->path.cyclic   = cyclic;
    planner->path_complete  = false;
    planner->path_progress  = 0.0f;
    planner->ramp_target_v  = points[0].target_speed;
    planner->ramp_current_v = 0.0f;

    return true;
}

void path_set_direct(path_planner_t* planner, float v_ms, float omega_rads)
{
    if (!planner) return;
    planner->direct_v     = v_ms;
    planner->direct_omega = omega_rads;
}

/* =========================================================================
 * path_update — main entry point
 * ========================================================================= */

void path_update(path_planner_t* planner, const bicycle_odom_t* pose,
                 float current_speed_ms, float dt)
{
    float Ld, px, py, theta, lx, ly, alpha, kappa;
    float target_v;
    const waypoint_t* wp;

    if (!planner || !pose || dt <= 0.0f) return;

    planner->current_speed = current_speed_ms;
    px    = pose->x;
    py    = pose->y;
    theta = pose->theta;

    /* =================================================================
     * DIRECT mode — pass-through
     * ================================================================= */
    if (planner->config.mode == PATH_MODE_DIRECT) {
        planner->v_cmd     = planner->direct_v;
        planner->omega_cmd = planner->direct_omega;
        return;
    }

    /* =================================================================
     * No path loaded
     * ================================================================= */
    if (planner->path.count == 0 || planner->path_complete) {
        planner->v_cmd     = 0.0f;
        planner->omega_cmd = 0.0f;
        return;
    }

    /* =================================================================
     * 航点推进 —— 到达半径 或 已越过垂线 (见 waypoint_passed 的说明)
     * ================================================================= */
    /* 一帧内可能跨过多个密集航点 (录制路径点距只有几厘米), 所以连续推进,
     * 否则跟踪会滞后一大截。
     *
     * 但必须有上界: 循环路径下, 若车辆偏离到所有航点都判"已通过"
     * (过线判据对远处的点很容易成立), current 会 0→n-1→0 无限绕,
     * 而这段代码跑在 250Hz 控制中断里 —— 死循环 = 直接死机。
     * 物理上限: 2 m/s × 4ms = 8mm 位移, 点距按 5cm 算一帧连一个都跨不过,
     * 所以 PATH_MAX_ADVANCE_PER_TICK 取 16 已经极宽松。 */
    {
        int advanced = 0;
        while (advanced < PATH_MAX_ADVANCE_PER_TICK
               && waypoint_passed(&planner->path, planner->path.current,
                                  px, py, planner->config.goal_tolerance)) {

            planner->path.current++;
            advanced++;
            planner->path_progress = (float)planner->path.current
                                   / (float)planner->path.count;

            if (planner->path.current >= planner->path.count) {
                if (planner->path.cyclic) {
                    planner->path.current = 0;
                    planner->path_progress = 0.0f;
                } else {
                    planner->path_complete = true;
                    planner->path_progress = 1.0f;
                    planner->v_cmd          = 0.0f;
                    planner->omega_cmd      = 0.0f;
                    planner->ramp_current_v = 0.0f;
                    return;
                }
            }
        }
    }
    wp = &planner->path.points[planner->path.current];
    planner->ramp_target_v = wp->target_speed;

    /* =================================================================
     * Pure Pursuit
     * ================================================================= */
    if (planner->config.mode == PATH_MODE_PURSUIT) {

        bool  reverse   = (wp->target_speed < 0.0f);
        float ref_theta = theta;
        float v_track;                    /* 用于算 ω 的速度 (带符号) */

        /* ---- 前视距离 ----
         * 用 *指令* 速度而不是实测速度: 实测速度在起步/打滑时不可靠,
         * 会让前视距离跟着抖。倒车时轨迹半径小, 前视距离要按比例缩短。 */
        Ld = planner->config.lookahead_min
           + planner->config.lookahead_gain * fabsf(planner->ramp_current_v);
        if (Ld < planner->config.lookahead_min)
            Ld = planner->config.lookahead_min;
        if (reverse)
            Ld *= PATH_REVERSE_LD_SCALE;

        /* ---- 前视点 (线段插值, 不是取航点) ---- */
        if (!lookahead_point(planner, px, py, Ld, &lx, &ly)) {
            planner->v_cmd     = 0.0f;
            planner->omega_cmd = 0.0f;
            return;
        }

        /* ---- 方位角 α ----
         * 倒车 = "车头朝后的前向跟踪": 参考朝向取 θ+π, 之后的公式不变,
         * ω = v·κ 里的 v 带负号, 符号自然正确。
         * (bicycle_inverse 的 δ = atan(ω·L/v) 对 v<0 也自动翻转符号) */
        if (reverse) ref_theta = wrap_pi(theta + M_PI);
        alpha = wrap_pi(vec_angle(lx - px, ly - py) - ref_theta);

        /* ---- 曲率 κ = 2·sin(α)/Ld ---- */
        kappa = 2.0f * sinf(alpha) / Ld;

        /* ---- 曲率钳位: |κ| ≤ 1/R_min ----
         *
         * 为什么钳曲率而不是只钳 ω:
         *   下面确实有 max_omega 的钳位, 但 ω = v·κ, 所以那个钳位的严格程度
         *   随速度变化 —— 低速时再大的曲率都过得去。而车辆真正的约束是
         *   *几何* 的 (转向机构的最小半径、后轮差速不能让内侧轮反转),
         *   与速度无关。钳 ω 是错的形状。
         *
         * 具体数字 (本车 L=0.59 W=0.60):
         *   κ 的上界本来是 2/Ld (α=±90° 时), Ld=0.6 → κ=3.33 → R=0.30 m
         *   而 ACK_MIN_TURN_RADIUS_M 至少是 W/2×1.2 = 0.36 m
         *   所以在拐角或位姿受扰、α 很大的那些拍, 规划器会要求做不到的半径:
         *   舵角饱和 → 实际轨迹与规划不符 → 偏差进一步变大 (正反馈)。
         *   钳掉之后规划器只会要求车辆能做到的曲率, 剩下的偏差靠后续几拍消化。
         *
         * 注意这 *不能* 替代把 lookahead_min 取够大 —— 钳位只保证"不要求做不到
         * 的动作", 前视太小仍然会让跟踪振荡。两者都要。 */
        {
            float kappa_max = 1.0f / ACK_MIN_TURN_RADIUS_M;
            if (kappa >  kappa_max) kappa =  kappa_max;
            if (kappa < -kappa_max) kappa = -kappa_max;
        }

        /* ---- 速度规划 ----
         *  三个上限取最小: 航点目标速度 / 全局上限 / 弯道侧向加速度上限,
         *  再叠加终点减速。 */
        target_v = wp->target_speed;
        if (fabsf(target_v) > planner->config.max_speed)
            target_v = (target_v < 0.0f) ? -planner->config.max_speed
                                         :  planner->config.max_speed;

        /* 弯道限速: v = sqrt(a_lat / |κ|)。
         * 前视点在前方 Ld 处, 所以这个 κ 天然是预览量 —— 比原来
         * "等 |ω| 超过 1 rad/s 再减速" 早得多, 那时候已经冲出去了。 */
        {
            float k_abs = fabsf(kappa);
            if (k_abs > 1e-3f) {
                float v_lat = sqrtf(PATH_MAX_LAT_ACCEL_MS2 / k_abs);
                if (fabsf(target_v) > v_lat)
                    target_v = (target_v < 0.0f) ? -v_lat : v_lat;
            }
        }

        /* 终点减速: v ≤ sqrt(2·decel·剩余距离), 保证停得住。
         * 只有剩余距离小于 v_max²/(2·decel) 时这个约束才可能生效, 所以
         * 遍历到那个距离就够了 (见 remaining_distance 的 cap 参数)。 */
        if (!planner->path.cyclic) {
            float brake_dist = (planner->config.max_speed * planner->config.max_speed)
                             / (2.0f * planner->config.max_decel);
            float dist_left  = remaining_distance(&planner->path, px, py, brake_dist);
            {
                float v_stop = sqrtf(2.0f * planner->config.max_decel
                                          * (dist_left > 0.0f ? dist_left : 0.0f));
                if (fabsf(target_v) > v_stop)
                    target_v = (target_v < 0.0f) ? -v_stop : v_stop;
            }
        }

        planner->ramp_current_v = ramp_speed(planner->ramp_current_v, target_v,
                                             planner->config.max_accel,
                                             planner->config.max_decel, dt);
        planner->v_cmd = planner->ramp_current_v;

        /* ---- ω = v·κ ----
         * 这里用 *指令* 速度 v_cmd 而不是实测速度。原因不是转向角
         * (δ = atan(ω·L/v) = atan(κ·L), v 会约掉, 与用哪个速度无关),
         * 而是 bicycle_inverse 里的后轮差速:
         *     v_l = v_cmd − W/2·ω,   v_r = v_cmd + W/2·ω
         * 这里的 v 是指令速度。若 ω 用实测速度算, 实测滞后于指令时差速量
         * 会偏小, 左右轮目标和转向角对不上。 */
        v_track = planner->v_cmd;
        if (fabsf(v_track) < PATH_STOP_SPEED_MS) {
            /* 几乎停住时不产生角速度指令, 免得原地拧方向 */
            planner->omega_cmd = 0.0f;
        } else {
            /* 倒车时必须用 |v| 而不是 v。
             *
             * 推导: 倒车按"车头朝后的虚拟前向车"处理, 虚拟航向 θ' = θ+π。
             * kappa 是相对 θ' 算出来的, 即 κ' = dθ/ds', 而 s' 是沿 *实际行进
             * 方向* 的弧长, 所以 ds' = |v|·dt (不是 v·dt)。于是
             *     ω = dθ/dt = κ'·ds'/dt = κ'·|v| = −v·κ'
             *
             * ---- 这里 *不能* 再对 NED 取反 (曾经取过, 是实车转向反打的原因) ----
             *
             * 迁移 ENU→NED 时这里加过一句 omega_cmd = −omega_geo, 理由写的是
             * "几何 CCW → NED CW"。那是重复取反:
             *
             *   NED 水平面取 (x=北, y=东), yaw 从北量向东, 于是
             *       fwd = (cosθ, sinθ)               θ=0→北 ✓  θ=90°→东 ✓
             *       转 φ 的矩阵 = [[cosφ,−sinφ],[sinφ,cosφ]]   ← 标准矩阵
             *   也就是说这套 NED 约定与"标准数学系 + CCW 正"在 *代数上完全等价*,
             *   只是轴换了名字。本函数用到的 atan2 / κ=2sinα/Ld / ω=v·κ 全部是
             *   这套代数下的恒等式, 一个符号都不用改。
             *
             *   真正随坐标系变的是 ω>0 的 *物理含义*:
             *       ENU (CCW 正)          ω>0 = 左转
             *       NED (yaw 北→东)       ω>0 = yaw 增大 = 右转
             *   所以只有"ω 接到轮子上"的地方要翻 —— 那是 bicycle_forward/inverse
             *   的 ω=(v_L−v_R)/W 和 v_L,R = v ± W/2·ω, 已经翻好了。
             *   在这里再翻一次 = 双重取反 = 转向反打。
             *
             * 实车实测 (台账 5.3): 车在路径左侧却往左打舵, 右侧往右打舵 ——
             * 正反馈, 横向偏差只会越来越大。
             *
             * 自检 (朝北, 车在路径西侧 = 左侧): 前视点在东北 → ΔN>0, ΔE>0
             * → 方位角 atan2(ΔE,ΔN) > 0 → α>0 → κ>0 → ω>0 = NED 右转 ✓
             * 车在路径左边就该往右打, 符号对。 */
            planner->omega_cmd = (reverse ? fabsf(v_track) : v_track) * kappa;
            if (planner->omega_cmd >  planner->config.max_omega)
                planner->omega_cmd =  planner->config.max_omega;
            if (planner->omega_cmd < -planner->config.max_omega)
                planner->omega_cmd = -planner->config.max_omega;
        }
    }

    /* =================================================================
     * Stanley (reserved)
     * ================================================================= */
    if (planner->config.mode == PATH_MODE_STANLEY) {
        /* TODO: Stanley cross-track controller */
        planner->v_cmd     = 0.0f;
        planner->omega_cmd = 0.0f;
    }
}

/* =========================================================================
 * Query
 * ========================================================================= */

void path_get_command(const path_planner_t* planner, float* v_ms, float* omega_rads)
{
    if (!planner) return;
    if (v_ms)       *v_ms       = planner->v_cmd;
    if (omega_rads) *omega_rads = planner->omega_cmd;
}

bool path_is_complete(const path_planner_t* planner)
{
    if (!planner) return true;
    return planner->path_complete;
}

float path_get_progress(const path_planner_t* planner)
{
    if (!planner) return 0.0f;
    return planner->path_progress;
}

uint16_t path_get_current_index(const path_planner_t* planner)
{
    if (!planner) return 0;
    return planner->path.current;
}

void path_advance_waypoint(path_planner_t* planner)
{
    if (!planner || planner->path.count == 0) return;

    planner->path.current++;
    if (planner->path.current >= planner->path.count) {
        if (planner->path.cyclic)
            planner->path.current = 0;
        else
            planner->path_complete = true;
    }
}

void path_restart(path_planner_t* planner)
{
    if (!planner) return;
    if (planner->path.count == 0 || planner->path.points == NULL) return;

    /* 从头重跟当前这条路径。用途 (KI-003): RCP "location" 把位姿复位成 (0,0)
     * 之后, 路径坐标的含义整体变了, 但 path.current 还停在复位前的位置 ——
     * 如果之前已经跑完 (path_complete=true), AUTO 模式会一直输出零速度,
     * 表现是"复位之后车再也不动了"。
     *
     * 只重置进度, 不动 config, 也不重新 path_load —— 航点数组和 cyclic 标志
     * 都保持原样。 */
    planner->path.current   = 0;
    planner->path_complete  = false;
    planner->path_progress  = 0.0f;
    planner->ramp_current_v = 0.0f;
    planner->ramp_target_v  = planner->path.points[0].target_speed;
    planner->v_cmd          = 0.0f;
    planner->omega_cmd      = 0.0f;

    /* 载入过路径但当前是 DIRECT (被 path_clear 切回去过) 时, 恢复跟踪模式,
     * 否则 restart 之后 AUTO 仍然只透传恒为 0 的 direct_v/omega。 */
    if (planner->config.mode == PATH_MODE_DIRECT) {
        planner->config.mode = PATH_MODE_PURSUIT;
    }
}

void path_clear(path_planner_t* planner)
{
    if (!planner) return;
    memset(&planner->path, 0, sizeof(planner->path));
    planner->path_complete = true;
    planner->path_progress = 0.0f;
    planner->v_cmd         = 0.0f;
    planner->omega_cmd     = 0.0f;

    /* 回到 DIRECT (与 path_load 的切换对称, 也与头文件的说明一致):
     * 没有路径时 AUTO 模式应该退化成 (v,ω) 直通而不是跟踪一片空路径。 */
    planner->config.mode   = PATH_MODE_DIRECT;
    planner->direct_v      = 0.0f;
    planner->direct_omega  = 0.0f;
}
