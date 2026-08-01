/**********************************************************************************************************************
 * \file control_path.h
 * \brief Path planner — waypoint management + Pure Pursuit trajectory tracker.
 *
 * Three operating modes:
 *   PATH_MODE_DIRECT    — pass-through (v, ω) from external source (RC, debug)
 *   PATH_MODE_PURSUIT   — Pure Pursuit tracking of discrete waypoints
 *   PATH_MODE_STANLEY   — Stanley controller (reserved for future)
 *
 * Speed profile:  trapezoidal (accel → cruise → decel) with look-ahead.
 *
 * Dependencies:
 *   - control_ackermann.h  (bicycle_odom_t, bicycle_cmd_t)
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_PATH_H_
#define CONTROL_PATH_H_

#include <stdint.h>
#include <stdbool.h>
#include "control_bicycle.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Waypoint
 * ========================================================================= */

typedef struct {
    float x, y;                     /* NED: x=北 [m], y=东 [m]              */
    float target_speed;             /* Desired cruise speed       [m/s]    */
    float lookahead;                /* Per-point lookahead (0=use default) [m] */
} waypoint_t;

/* =========================================================================
 * 2. Path
 * ========================================================================= */

typedef struct {
    const waypoint_t* points;       /* Waypoint array (caller-owned)       */
    uint16_t          count;        /* Number of waypoints                 */
    uint16_t          current;      /* Index of active target waypoint     */
    bool              cyclic;       /* Loop back to [0] after last point   */
} path_t;

/* =========================================================================
 * 3. Path Mode
 * ========================================================================= */

typedef enum {
    PATH_MODE_DIRECT    = 0,        /* Direct (v,ω) pass-through           */
    PATH_MODE_PURSUIT   = 1,        /* Pure Pursuit tracking               */
    PATH_MODE_STANLEY   = 2,        /* Stanley controller (reserved)       */
} path_mode_t;

/* =========================================================================
 * 4. Configuration
 * ========================================================================= */

typedef struct {
    path_mode_t mode;
    float   lookahead_min;          /* Min lookahead distance      [m]     */
    float   lookahead_gain;         /* Speed-dependent gain       [s]      */
    float   max_speed;              /* Max forward speed          [m/s]    */
    float   max_accel;              /* Max acceleration           [m/s²]   */
    float   max_decel;              /* Max deceleration           [m/s²]   */
    float   max_omega;              /* Max angular rate           [rad/s]  */
    float   goal_tolerance;         /* Waypoint arrival radius    [m]      */
    float   stanley_k;              /* Stanley cross-track gain   [1/s]    */
    float   stanley_k_soft;         /* Stanley softening speed    [m/s]    */
} path_config_t;

/* =========================================================================
 * 5. Device Handle
 * ========================================================================= */

typedef struct {
    path_config_t   config;
    path_t          path;                   /* Loaded waypoint path         */
    float           current_speed;          /* Latest measured speed [m/s]  */
    float           v_cmd, omega_cmd;       /* Computed velocity command    */
    float           path_progress;          /* [0, 1] completion ratio      */
    bool            path_complete;          /* All waypoints visited        */

    /* ---- direct-mode setpoint ---- */
    float           direct_v, direct_omega;

    /* ---- speed ramp state ---- */
    float           ramp_target_v;          /* Speed ramping target  [m/s]  */
    float           ramp_current_v;         /* Speed ramping current [m/s]  */
} path_planner_t;

/* =========================================================================
 * 6. API
 * ========================================================================= */

/**
 * @brief  Initialise path planner.
 * @param  planner  Device handle (caller-allocated)
 * @param  config   Configuration (NULL = use defaults)
 * @return true on success
 */
bool path_init(path_planner_t* planner, const path_config_t* config);

/**
 * @brief  Load a path.
 *
 * !! 只保存指针, 不做拷贝 !!
 *    (原注释写的是 "deep-copies waypoint array", 与实现不符, 已更正。)
 *    points 指向的数组必须在整条路径跟踪完成之前一直有效, 因此必须是
 *    static / 全局存储。传调用方栈上的局部数组 = AUTO 模式去跟踪一片
 *    已经失效的栈内存。
 *
 *    副作用: 若当前是 PATH_MODE_DIRECT, 会自动切到 PATH_MODE_PURSUIT
 *    (载入路径即意味着要跟踪它)。path_clear() 会切回 DIRECT。
 *
 * @param  planner  Device handle
 * @param  points   Waypoint array — 调用方保有所有权, 必须持续有效
 * @param  count    Number of waypoints
 * @param  cyclic   Loop from last back to first
 * @return true on success
 */
bool path_load(path_planner_t* planner, const waypoint_t* points,
               uint16_t count, bool cyclic);

/**
 * @brief  Set direct (v, ω) command (PATH_MODE_DIRECT).
 */
void path_set_direct(path_planner_t* planner, float v_ms, float omega_rads);

/**
 * @brief  Run one planner iteration.
 *
 * @param  planner       Device handle
 * @param  pose          Current odometry pose in world frame
 * @param  current_speed_ms  Current measured forward speed [m/s]
 * @param  dt            Time delta [s]
 *
 * After calling, use path_get_command() to retrieve (v_cmd, ω_cmd).
 */
void path_update(path_planner_t* planner, const bicycle_odom_t* pose,
                 float current_speed_ms, float dt);

/**
 * @brief  Get the latest velocity command.
 */
void path_get_command(const path_planner_t* planner, float* v_ms, float* omega_rads);

/**
 * @brief  Query whether the path is complete.
 */
bool path_is_complete(const path_planner_t* planner);

/**
 * @brief  Get path completion ratio [0, 1].
 */
float path_get_progress(const path_planner_t* planner);

/**
 * @brief  Get index of current target waypoint.
 */
uint16_t path_get_current_index(const path_planner_t* planner);

/**
 * @brief  Skip to the next waypoint (force advance).
 */
void path_advance_waypoint(path_planner_t* planner);

/**
 * @brief  从头重跟当前已载入的路径 (不重新载入, 不改配置)。
 *
 * 把 path.current 归零、清掉 path_complete 和速度斜坡状态。
 *
 * 用途: RCP "location" 把位姿复位成 (0,0) 之后, 路径坐标的含义整体变了,
 * 但 path.current 还停在复位前的进度上; 若之前已经跑完 (path_complete),
 * AUTO 模式会一直输出零速度 —— 表现是"复位之后车再也不动了"。
 *
 * 没有载入过路径时什么都不做。
 */
void path_restart(path_planner_t* planner);

/**
 * @brief  Clear the path and return to DIRECT mode.
 */
void path_clear(path_planner_t* planner);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_PATH_H_ */
