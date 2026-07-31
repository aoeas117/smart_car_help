/**********************************************************************************************************************
 * \file control_mission.c
 * \brief 任务状态机 + 路径录制/回放 + 倒车入库编排
 *
 * 归核: 全部运行在 CPU0 (250Hz 控制中断 + 主循环的 RCP 回调)。
 *       两个航点缓冲区显式放在 cpu0_dsram, 否则默认段在 dsram1 (CPU1 本地),
 *       250Hz 中断每拍访问都要走 SRI 跨核。
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_mission.h"
#include "control_chassis.h"
#include "control_kconfig.h"
#include <math.h>
#include <string.h>

/* g_chassis 声明在 control_user.h 里。刻意在这里包含而不是在各函数体内写
 * `extern chassis_t g_chassis;` —— 函数体内的 extern 不与定义处做跨翻译单元的
 * 类型检查, 类型改了编译器不会报错 (isr.c 的 remote_flag 就踩过这个坑)。
 * control_user.h 不反向包含本文件, 无循环。 */
#include "control_user.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* =========================================================================
 * 1. 状态 (CPU0 本地)
 * ========================================================================= */

#pragma section all "cpu0_dsram"

/* 录制缓冲区。必须是静态存储 —— path_load() 只存指针不拷贝
 * (见 control_path.h), 传栈上数组等于让 AUTO 模式跟踪一片失效内存。 */
static waypoint_t g_record_buf[RECORD_MAX_POINTS];
static uint16_t   g_record_count    = 0;
static bool       g_record_overflow = false;
static float      g_record_last_x   = 0.0f;
static float      g_record_last_y   = 0.0f;
static bool        g_record_has_last = false;

/* 入库路径缓冲区 (独立于录制缓冲区: 允许"回放进场 → 再入库"而不覆盖录制) */
static waypoint_t g_park_buf[PARK_PATH_MAX_POINTS];
static uint16_t   g_park_count = 0;

static mission_state_t g_state        = MISSION_IDLE;
static mission_abort_t g_abort_reason = MISSION_ABORT_NONE;
static park_side_t     g_park_side    = PARK_SIDE_RIGHT_REAR;
static park_config_t   g_park_cfg;
static bool            g_park_cfg_init = false;

/* ABORT 判定的去抖计数 */
static uint16_t g_nav_bad_ticks  = 0;
static uint16_t g_xtrack_ticks   = 0;
static float    g_stage_time_s   = 0.0f;
static float    g_cross_track_m  = 0.0f;
static uint16_t g_active_count   = 0;

#pragma section all restore

/* =========================================================================
 * 2. 小工具
 * ========================================================================= */

static inline float sq(float a) { return a * a; }

/**
 * @brief 车辆到当前路径段的横向距离 (点到线段距离)。
 *
 * 只算 current 前后各一段 —— 全路径最近点搜索是 O(n), 这段代码跑在 250Hz
 * 中断里, 而我们只需要知道"是不是已经偏离到该中止了", 不需要精确的最近点。
 */
static float cross_track_error(const path_planner_t* pl, float px, float py)
{
    const path_t* p = &pl->path;
    uint16_t i0, i1, k;
    float best = 1e9f;

    if (p->count == 0 || p->points == NULL) return 0.0f;
    if (p->count == 1)
        return sqrtf(sq(px - p->points[0].x) + sq(py - p->points[0].y));

    /* 取 current-1 .. current+1 三个候选段 */
    i0 = (p->current == 0) ? 0 : (uint16_t)(p->current - 1);

    for (k = 0; k < 3; k++) {
        float ax, ay, bx, by, dx, dy, len2, t, cx, cy, d;

        i1 = (uint16_t)(i0 + k);
        if ((uint16_t)(i1 + 1) >= p->count) break;

        ax = p->points[i1].x;      ay = p->points[i1].y;
        bx = p->points[i1 + 1].x;  by = p->points[i1 + 1].y;
        dx = bx - ax;              dy = by - ay;

        len2 = dx * dx + dy * dy;
        if (len2 < 1e-9f) continue;

        t = ((px - ax) * dx + (py - ay) * dy) / len2;
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;

        cx = ax + t * dx;
        cy = ay + t * dy;
        d  = sqrtf(sq(px - cx) + sq(py - cy));
        if (d < best) best = d;
    }

    return (best > 1e8f) ? 0.0f : best;
}

static void stage_enter(void)
{
    g_stage_time_s  = 0.0f;
    g_nav_bad_ticks = 0;
    g_xtrack_ticks  = 0;
    g_cross_track_m = 0.0f;
}

static void do_abort(chassis_t* ch, mission_abort_t reason)
{
    chassis_t* c = ch;

    /* ABORT 先停车再改状态: 反过来的话中间那一拍 chassis_control() 会拿着
     * 上一拍的 (v,ω) 继续输出。 */
    if (c) {
        chassis_set_velocity(c, 0.0f, 0.0f);
        path_clear(&c->path);           /* 切回 DIRECT + 清零直通量 */
    }

    g_state        = MISSION_ABORT;
    g_abort_reason = reason;
    g_active_count = 0;
}

/* =========================================================================
 * 3. 初始化
 * ========================================================================= */

void mission_init(void)
{
    g_record_count    = 0;
    g_record_overflow = false;
    g_record_has_last = false;
    g_park_count      = 0;
    g_state           = MISSION_IDLE;
    g_abort_reason    = MISSION_ABORT_NONE;
    g_active_count    = 0;
    g_park_side       = PARK_SIDE_RIGHT_REAR;

    park_get_default_config(&g_park_cfg);
    g_park_cfg_init = true;

    stage_enter();
}

/* =========================================================================
 * 4. 阶段 3: 录制 / 回放
 * ========================================================================= */

bool mission_record_start(void)
{
    /* 只允许从 IDLE/DONE 进录制。正在跟踪路径时开录制会把正在被
     * path_load 引用的缓冲区从头改写 —— 那是在改一条正在跟的路径。 */
    if (g_state != MISSION_IDLE && g_state != MISSION_DONE)
        return false;

    g_record_count    = 0;
    g_record_overflow = false;
    g_record_has_last = false;
    g_state           = MISSION_RECORDING;
    stage_enter();
    return true;
}

uint16_t mission_record_stop(void)
{
    if (g_state == MISSION_RECORDING) {
        g_state = MISSION_IDLE;
        stage_enter();
    }
    return g_record_count;
}

uint16_t mission_record_count(void)
{
    return g_record_count;
}

bool mission_replay_start(chassis_t* ch, bool cyclic)
{
    chassis_t* c = ch;

    if (!c) return false;
    if (g_state == MISSION_RECORDING) return false;   /* 先停录制 */
    if (g_record_count < 2) return false;             /* 两点以下谈不上路径 */

    if (!chassis_load_path(c, g_record_buf, g_record_count, cyclic))
        return false;

    /* 恢复巡线用的到达半径。
     * mission_park_start() 会把它收紧到 PARK_GOAL_TOLERANCE_M (0.025m),
     * 而那是运行期写进 planner->config 的, 不会自己恢复 —— 入库之后再回放,
     * 就会带着 0.025m 的到达半径去跟一条 0.1m 点距的录制路径, 航点推进
     * 只能靠"越过切向垂线"那一条判据, 行为和标定时不一样。 */
    c->path.config.goal_tolerance = PATH_GOAL_TOLERANCE_M;

    g_active_count = g_record_count;
    g_state        = MISSION_REPLAY;
    g_abort_reason = MISSION_ABORT_NONE;
    stage_enter();
    return true;
}

/* -------------------------------------------------------------------------
 * 录制采样: 按 *位移* 而不是按时间
 *
 * 按时间采样的话, 车停着不动也会把缓冲区灌满同一个点 —— 400 个点在 250Hz
 * 下 1.6 秒就满了, 而且回放时这一串重合点会让前视圆求交退化 (a<1e-9 被跳过)。
 * ------------------------------------------------------------------------- */
static void record_sample(float x, float y)
{
    if (g_record_count >= RECORD_MAX_POINTS) {
        g_record_overflow = true;
        return;
    }

    if (g_record_has_last) {
        float d2 = sq(x - g_record_last_x) + sq(y - g_record_last_y);
        if (d2 < sq(RECORD_STEP_M)) return;           /* 还没走够一个步长 */
    }

    g_record_buf[g_record_count].x            = x;
    g_record_buf[g_record_count].y            = y;
    g_record_buf[g_record_count].target_speed = RECORD_REPLAY_SPEED_MS;
    g_record_buf[g_record_count].lookahead    = 0.0f;
    g_record_count++;

    g_record_last_x   = x;
    g_record_last_y   = y;
    g_record_has_last = true;
}

/* =========================================================================
 * 5. 阶段 4: 倒车入库
 * ========================================================================= */

void mission_set_park_config(const park_config_t* cfg)
{
    if (cfg) g_park_cfg = *cfg;
}

void mission_get_park_config(park_config_t* cfg)
{
    if (!g_park_cfg_init) { park_get_default_config(&g_park_cfg); g_park_cfg_init = true; }
    if (cfg) *cfg = g_park_cfg;
}

bool mission_park_start(chassis_t* ch, park_side_t side,
                        const park_config_t* cfg)
{
    chassis_t* c = ch;
    uint16_t   n;

    if (!c) return false;
    if (g_state == MISSION_RECORDING) return false;

    /* 没有有效位姿就不能生成路径: 入库路径是以当前位姿为基准算出来的,
     * 基准错了整条路径都错。 */
    if (!c->nav_valid) {
        do_abort(ch, MISSION_ABORT_NAV_INVALID);
        return false;
    }

    if (cfg) g_park_cfg = *cfg;
    if (!g_park_cfg_init) { park_get_default_config(&g_park_cfg); g_park_cfg_init = true; }

    n = park_generate(g_park_buf, PARK_PATH_MAX_POINTS,
                      c->nav_x, c->nav_y, c->nav_theta, side, &g_park_cfg);
    if (n == 0) {
        do_abort(ch, MISSION_ABORT_BUFFER);
        return false;
    }

    if (!chassis_load_path(c, g_park_buf, n, false)) {   /* 入库路径绝不循环 */
        do_abort(ch, MISSION_ABORT_NO_PATH);
        return false;
    }

    /* 入库要求比巡线更紧的到达判据, 否则会在库口就判"到了" */
    c->path.config.goal_tolerance = PARK_GOAL_TOLERANCE_M;

    g_park_count   = n;
    g_active_count = n;
    g_park_side    = side;
    g_state        = MISSION_PARKING;
    g_abort_reason = MISSION_ABORT_NONE;
    stage_enter();
    return true;
}

/* =========================================================================
 * 6. 阶段 5: 状态机一拍
 * ========================================================================= */

void mission_update(chassis_t* ch, bool nav_valid,
                    float x, float y, float theta, bool estop, float dt)
{
    chassis_t* c = ch;
    (void)theta;

    if (!c) return;
    if (dt <= 0.0f) dt = 1.0f / (float)CONTROL_CTRL_RATE_HZ;

    g_stage_time_s += dt;

    /* ---- ABORT / DONE 是终态, 不再做任何判定 ---- */
    if (g_state == MISSION_ABORT || g_state == MISSION_DONE)
        return;

    /* ---- 录制: 不参与 ABORT 判定 (人在开车, 不该被自动中止) ---- */
    if (g_state == MISSION_RECORDING) {
        if (nav_valid) record_sample(x, y);
        return;
    }

    if (g_state == MISSION_IDLE)
        return;

    /* ================= 以下是 REPLAY / PARKING 的共同逻辑 ================= */

    /* ---- ABORT 1: 急停 ----
     * 急停本身已经让底盘停了, 但任务状态必须跟着中止 —— 否则解除急停的
     * 那一拍, 任务会从中断的地方接着跑, 而车辆位姿早就不在路径上了。 */
    if (estop) {
        do_abort(ch, MISSION_ABORT_ESTOP);
        return;
    }

    /* ---- ABORT 2: 位姿无效 (去抖) ---- */
    if (!nav_valid) {
        if (++g_nav_bad_ticks >= ABORT_NAV_INVALID_TICKS) {
            do_abort(ch, MISSION_ABORT_NAV_INVALID);
            return;
        }
        /* 位姿无效期间不做几何判定, 但也不中止 —— 等去抖窗口。
         * chassis_control() 的 AUTO 分支自己会因为 nav_valid=false 输出零速。 */
        return;
    }
    g_nav_bad_ticks = 0;

    /* ---- ABORT 3: 没有路径 ---- */
    if (c->path.path.count == 0 || c->path.path.points == NULL) {
        do_abort(ch, MISSION_ABORT_NO_PATH);
        return;
    }

    /* ---- ABORT 4: 横向偏差 (去抖) ----
     * 单拍超限不中止: EKF 位姿本身会有跳变, 一次跳变就中止任务太脆。 */
    g_cross_track_m = cross_track_error(&c->path, x, y);
    if (g_cross_track_m > ABORT_CROSS_TRACK_M) {
        if (++g_xtrack_ticks >= ABORT_CROSS_TRACK_TICKS) {
            do_abort(ch, MISSION_ABORT_CROSS_TRACK);
            return;
        }
    } else {
        g_xtrack_ticks = 0;
    }

    /* ---- ABORT 5: 阶段超时 ----
     * 抓的是"跟踪卡住但没有任何错误信号"的静默失败。 */
    if (g_stage_time_s > ABORT_STAGE_TIMEOUT_S) {
        do_abort(ch, MISSION_ABORT_TIMEOUT);
        return;
    }

    /* ---- 完成判定 ---- */
    if (path_is_complete(&c->path)) {
        chassis_set_velocity(c, 0.0f, 0.0f);
        g_state = MISSION_DONE;
        stage_enter();
    }
}

void mission_abort_now(mission_abort_t reason)
{
    /* 这个入口来自主循环的 RCP 回调, 调用方不传 chassis 指针, 所以直接用全局
     * 实例。不留一拍的输出窗口: do_abort() 里已经置零速度并清路径。 */
    do_abort(&g_chassis, reason);
}

void mission_reset(chassis_t* ch)
{
    chassis_t* c = ch;

    if (c) {
        chassis_set_velocity(c, 0.0f, 0.0f);
        path_clear(&c->path);
    }

    g_state        = MISSION_IDLE;
    g_abort_reason = MISSION_ABORT_NONE;
    g_active_count = 0;
    stage_enter();
}

bool mission_is_tracking(void)
{
    return (g_state == MISSION_REPLAY || g_state == MISSION_PARKING);
}

void mission_get_status(mission_status_t* st)
{
    if (!st) return;

    st->state           = g_state;
    st->abort_reason    = g_abort_reason;
    st->record_count    = g_record_count;
    st->active_count    = g_active_count;
    st->progress        = path_get_progress(&g_chassis.path);
    st->cross_track_m   = g_cross_track_m;
    st->stage_time_s    = g_stage_time_s;
    st->park_side       = g_park_side;
    st->record_overflow = g_record_overflow;
}

/* =========================================================================
 * 7. 可读名字
 * ========================================================================= */

const char* mission_state_name(mission_state_t s)
{
    switch (s) {
        case MISSION_IDLE:      return "IDLE";
        case MISSION_RECORDING: return "RECORDING";
        case MISSION_REPLAY:    return "REPLAY";
        case MISSION_PARKING:   return "PARKING";
        case MISSION_DONE:      return "DONE";
        case MISSION_ABORT:     return "ABORT";
        default:                return "?";
    }
}

const char* mission_abort_name(mission_abort_t a)
{
    switch (a) {
        case MISSION_ABORT_NONE:        return "-";
        case MISSION_ABORT_NAV_INVALID: return "NAV_INVALID";
        case MISSION_ABORT_ESTOP:       return "ESTOP";
        case MISSION_ABORT_CROSS_TRACK: return "CROSS_TRACK";
        case MISSION_ABORT_TIMEOUT:     return "TIMEOUT";
        case MISSION_ABORT_NO_PATH:     return "NO_PATH";
        case MISSION_ABORT_BUFFER:      return "BUFFER";
        case MISSION_ABORT_USER:        return "USER";
        default:                        return "?";
    }
}
