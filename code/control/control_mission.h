/**********************************************************************************************************************
 * \file control_mission.h
 * \brief 任务状态机 (阶段 5) + 路径录制/回放 (阶段 3) + 倒车入库编排 (阶段 4)
 *
 * 这一层是 AUTO 模式的"大脑": 它决定当前该跟踪哪条路径, 什么时候算完成,
 * 什么时候必须中止。底层的 Pure Pursuit (control_path) 只管"跟住给它的路径",
 * 不知道任务的存在。
 *
 * ─────────────────────────── 状态机 ───────────────────────────
 *
 *              mission_record_start()
 *      IDLE ──────────────────────────→ RECORDING
 *       ↑ ↑                                 │ mission_record_stop()
 *       │ └─────────────────────────────────┘
 *       │
 *       │  mission_replay_start()
 *       ├──────────────────────────────→ REPLAY ──路径跟完──→ DONE
 *       │                                   │                  │
 *       │  mission_park_start(side)         │                  │
 *       ├──────────────────────────────→ PARKING ──倒完──────→ DONE
 *       │                                   │
 *       │                              任一 ABORT 条件
 *       │                                   ↓
 *       └───── mission_reset() ────────── ABORT
 *
 * REPLAY 结束后可以直接接 PARKING (先回放一段进场路径, 再倒车入库),
 * 由上位机/遥控器按需依次下发两条指令, 本模块不写死这个顺序。
 *
 * ─────────────────────────── ABORT 条件 ───────────────────────────
 *
 *   NAV_INVALID   连续 ABORT_NAV_INVALID_TICKS 拍位姿无效 (EKF 未对准 /
 *                 seqlock 重试超限)。自主模式下没有位姿就不能动。
 *   ESTOP         急停闩锁生效 (手动或链路超时)
 *   CROSS_TRACK   横向偏差连续超过 ABORT_CROSS_TRACK_M
 *                 —— 跟踪已经失效, 继续跑只会越跑越偏
 *   TIMEOUT       单阶段超过 ABORT_STAGE_TIMEOUT_S 还没完成
 *                 —— 抓的是"卡住但不报错"的静默失败
 *   NO_PATH       要跟踪时发现没有有效路径
 *   BUFFER        录制缓冲区满 / 入库路径生成失败
 *   USER          上位机主动中止
 *
 *  ABORT 是 *闩锁*: 必须显式 mission_reset() 才能回到 IDLE。不这样做的话,
 *  触发中止的条件一消失任务就自己接着跑, 那等于没有中止。
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_MISSION_H_
#define CONTROL_MISSION_H_

#include <stdint.h>
#include <stdbool.h>
#include "control_path.h"
#include "control_park.h"
#include "control_chassis.h"

/* control_chassis.h 不反向包含本文件, 所以直接包含即可, 无循环。
 * (chassis_t 是匿名 struct 的 typedef, 没法前置声明。) */

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. 状态与中止原因
 * ========================================================================= */

typedef enum {
    MISSION_IDLE      = 0,
    MISSION_RECORDING = 1,
    MISSION_REPLAY    = 2,
    MISSION_PARKING   = 3,
    MISSION_DONE      = 4,
    MISSION_ABORT     = 5,
} mission_state_t;

typedef enum {
    MISSION_ABORT_NONE        = 0,
    MISSION_ABORT_NAV_INVALID = 1,
    MISSION_ABORT_ESTOP       = 2,
    MISSION_ABORT_CROSS_TRACK = 3,
    MISSION_ABORT_TIMEOUT     = 4,
    MISSION_ABORT_NO_PATH     = 5,
    MISSION_ABORT_BUFFER      = 6,
    MISSION_ABORT_USER        = 7,
} mission_abort_t;

/* =========================================================================
 * 2. 对外可读状态 (给遥测用)
 * ========================================================================= */

typedef struct {
    mission_state_t state;
    mission_abort_t abort_reason;
    uint16_t        record_count;     /* 已录制的航点数                    */
    uint16_t        active_count;     /* 当前跟踪路径的航点数              */
    float           progress;         /* 当前路径完成度 [0,1]              */
    float           cross_track_m;    /* 当前横向偏差 [m]                  */
    float           stage_time_s;     /* 当前阶段已耗时 [s]                */
    park_side_t     park_side;        /* 最近一次入库的方位                */
    bool            record_overflow;  /* 录制缓冲区曾溢出                  */
} mission_status_t;

/* =========================================================================
 * 3. API
 * ========================================================================= */

/** 初始化 (control_init 里调一次)。清空录制缓冲区, 状态回 IDLE。 */
void mission_init(void);

/* ---- 阶段 3: 录制 / 回放 ---- */

/** 开始录制。会清空之前录到的点。手动驾驶模式下调用。 */
bool mission_record_start(void);

/** 结束录制。返回录到的点数 (< 2 视为无效路径, 不可回放)。 */
uint16_t mission_record_stop(void);

/** 开始回放录制的路径。cyclic=true 则循环跑。 */
bool mission_replay_start(chassis_t* ch, bool cyclic);

/** 已录制的航点数 */
uint16_t mission_record_count(void);

/* ---- 阶段 4: 倒车入库 ---- */

/**
 * @brief 以 *当前位姿* 为基准生成倒车入库路径并开始执行。
 *
 * @param side  库位在车辆左后方还是右后方 —— 这是遥控端必须指定的参数,
 *              本模块不猜 (没有任何传感器能看到库位, 见 control_park.h)。
 * @param cfg   入库参数, 传 NULL 用 kconfig 默认值
 *
 * @return false = 位姿无效 / 路径生成失败 (缓冲区不足)。此时不会进入 PARKING。
 */
bool mission_park_start(chassis_t* ch, park_side_t side,
                        const park_config_t* cfg);

/** 运行期覆盖入库参数 (供上位机调参)。仅影响下一次 mission_park_start()。 */
void mission_set_park_config(const park_config_t* cfg);
void mission_get_park_config(park_config_t* cfg);

/* ---- 阶段 5: 状态机 ---- */

/**
 * @brief 状态机一拍。在 250Hz 控制中断里, chassis_control() *之前* 调用。
 *
 * 负责: 录制采样 / ABORT 条件判定 / 完成判定。
 * 它 *不* 直接算控制量 —— 路径跟踪仍然由 chassis_control() 里的
 * path_update() 完成, 本函数只决定"还该不该跟"。
 *
 * @param nav_valid 本拍位姿是否有效 (来自 nav_pose_get 的返回值)
 * @param x,y,theta 本拍位姿 (平面 ENU)
 * @param estop     急停闩锁是否生效
 * @param dt        时间步长 [s]
 */
void mission_update(chassis_t* ch, bool nav_valid,
                    float x, float y, float theta, bool estop, float dt);

/** 主动中止 (上位机 "abort" 信号)。 */
void mission_abort_now(mission_abort_t reason);

/** 从 ABORT/DONE 回到 IDLE。ABORT 是闩锁, 只能靠这个清。 */
void mission_reset(chassis_t* ch);

/** 当前是否正在跟踪一条任务路径 (REPLAY 或 PARKING)。 */
bool mission_is_tracking(void);

void mission_get_status(mission_status_t* st);

/** 状态/中止原因的可读名字 (给串口日志和遥测用) */
const char* mission_state_name(mission_state_t s);
const char* mission_abort_name(mission_abort_t a);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_MISSION_H_ */
