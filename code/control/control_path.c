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
 * @brief Find the lookahead point on the path.
 *
 * Starting from the current waypoint index, advance until we find the first
 * waypoint whose distance from the vehicle ≥ lookahead distance.
 * If no such point exists beyond the current index, return the last waypoint.
 *
 * @param planner   Path planner handle
 * @param px, py    Vehicle position [m]
 * @param Ld        Lookahead distance [m]
 * @return Index of the lookahead waypoint
 */
static uint16_t find_lookahead(const path_planner_t* planner,
                               float px, float py, float Ld)
{
    const path_t* p = &planner->path;
    uint16_t i;
    uint16_t best = p->current;

    if (p->count == 0) return 0;

    /* Try each waypoint starting from current */
    for (i = p->current; i < p->count; i++) {
        float d = dist2d(px, py, p->points[i].x, p->points[i].y);
        if (d >= Ld) return i;
        best = i;
    }

    /* If cyclic and we haven't found one yet, wrap around */
    if (p->cyclic) {
        for (i = 0; i < p->current; i++) {
            float d = dist2d(px, py, p->points[i].x, p->points[i].y);
            if (d >= Ld) return i;
            best = i;
        }
    }

    /* Fallback: return the furthest one we saw */
    return best;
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
    uint16_t la_idx;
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
     * Advance waypoint if current one is reached
     * ================================================================= */
    wp = &planner->path.points[planner->path.current];
    if (dist2d(px, py, wp->x, wp->y) < planner->config.goal_tolerance) {
        planner->path.current++;

        /* Update progress */
        planner->path_progress = (float)planner->path.current
                               / (float)planner->path.count;

        if (planner->path.current >= planner->path.count) {
            if (planner->path.cyclic) {
                planner->path.current = 0;
                planner->path_progress = 0.0f;
            } else {
                planner->path_complete = true;
                planner->path_progress = 1.0f;
                planner->v_cmd     = 0.0f;
                planner->omega_cmd = 0.0f;
                return;
            }
        }

        /* Ramp target toward next waypoint's speed */
        wp = &planner->path.points[planner->path.current];
        planner->ramp_target_v = wp->target_speed;
    }

    /* =================================================================
     * Pure Pursuit
     * ================================================================= */
    if (planner->config.mode == PATH_MODE_PURSUIT) {

        /* ---- Lookahead distance: Ld = Ld_min + Ld_gain * |v| ---- */
        Ld = planner->config.lookahead_min
           + planner->config.lookahead_gain * fabsf(current_speed_ms);
        if (Ld < planner->config.lookahead_min)
            Ld = planner->config.lookahead_min;

        /* ---- Find lookahead point ---- */
        la_idx = find_lookahead(planner, px, py, Ld);
        wp = &planner->path.points[la_idx];
        lx = wp->x;
        ly = wp->y;

        /* ---- Bearing α from vehicle to lookahead point ---- */
        alpha = wrap_pi(vec_angle(lx - px, ly - py) - theta);

        /* ---- Curvature κ = 2·sin(α) / Ld,  ω = v·κ ---- */
        kappa = 2.0f * sinf(alpha) / Ld;
        planner->omega_cmd = current_speed_ms * kappa;

        /* Clamp angular rate */
        if (planner->omega_cmd >  planner->config.max_omega)
            planner->omega_cmd =  planner->config.max_omega;
        if (planner->omega_cmd < -planner->config.max_omega)
            planner->omega_cmd = -planner->config.max_omega;

        /* ---- Speed ramp toward target ---- */
        target_v = wp->target_speed;
        if (target_v > planner->config.max_speed)
            target_v = planner->config.max_speed;

        /* Preview deceleration: if sharp turn ahead, slow down */
        if (fabsf(planner->omega_cmd) > 1.0f) {
            float speed_from_curvature = planner->config.max_omega
                                       / fabsf(kappa + 1e-6f);
            if (target_v > speed_from_curvature)
                target_v = speed_from_curvature;
        }

        planner->ramp_current_v = ramp_speed(planner->ramp_current_v, target_v,
                                             planner->config.max_accel,
                                             planner->config.max_decel, dt);
        planner->v_cmd = planner->ramp_current_v;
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
