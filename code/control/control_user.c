/**********************************************************************************************************************
 * \file control_user.c
 * \brief Top-level application loop — uses ins_middleware directly.
 *
 * 调度 (中断归核见 user/isr.c 顶部说明):
 *
 *   CPU0  CCU60_CH0 ISR  250Hz  control_isr_ctrl()
 *                               chassis_measure() → 发布轮速 → 模式分发
 *                               → chassis_control()
 *   CPU0  主循环         自由跑 control_loop_telemetry()  RCP + 遥测
 *
 *   CPU1  CCU60_CH1 ISR  500Hz  sensor_tick_isr()   仅 g_sensor_tick++
 *   CPU1  主循环         消费节拍 sensor_solution()
 *                               500Hz ins_mw_predict()
 *                                25Hz ins_mw_vehicle_fuse()   (相位 tick%20==3)
 *                                50Hz ins_mw_odom_fuse()      (相位 tick%10==7)
 *                                20Hz ins_mw_gps_fuse()       (相位 tick%25==11)
 *                               100Hz nav_pose_publish()      (相位 tick%5 ==0)
 *
 *   CPU1 的节拍循环里一律不 printf —— 115200 下每字节 86.8us, 一条 74 字节
 *   的诊断行就是 6.4ms, 而节拍周期只有 2ms。要观测就记快照, 由 CPU0 取走。
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_user.h"

#include "zf_driver_delay.h"
#include "zf_driver_timer.h"    /* system_getval_us — 仅用于耗时统计 */

#include <string.h>
#include <stdio.h>


/* =========================================================================
 * 1. Globals
 *
 *  变量按 *执行核* 分段放置。本工程 LSL 的 LCF_DEFAULT_HOST = LCF_CPU1,
 *  即默认 .data/.bss 落在 dsram1 (CPU1 的本地 DSPR)。底盘数据由 CPU0 在
 *  250Hz 中断里高频读写, 放在默认段就要每次走 SRI 总线跨核访问, 所以显式
 *  搬到 cpu0_dsram。EKF (ins_c_api.cpp 的 g_ins) 用默认段, 正好在 CPU1 本地。
 * ========================================================================= */

/* ---- CPU0 独占 ---- */
#pragma section all "cpu0_dsram"

chassis_t   g_chassis;
app_mode_t  g_app_mode = APP_MODE_INIT;

static uint16_t g_telemetry_seq = 0;

/* ---- 急停 / 失控保护状态 ----
 *  两条独立闩锁, 任一生效即急停:
 *    g_estop_manual   —— 上位机 RCP "estop" 信号触发, 只能由 RCP "arm"
 *                        信号 (control_set_estop(false)) 显式解除
 *    g_estop_linkloss —— 遥控链路超时自动触发。上电即置位 (未收到任何
 *                        遥控帧前不允许输出), 链路恢复且油门回中后自动解除
 *
 *  这些变量在 UART2 RX 中断 (prio 17)、250Hz 控制中断 (prio 30) 和
 *  主循环的 RCP 回调三处被访问, 同属 CPU0 但互相抢占, 故加 volatile。 */
static volatile bool     g_estop_manual    = false;
static volatile bool     g_estop_linkloss  = true;
static volatile bool     g_rc_link_seen    = false;

/* 时基: control_isr_ctrl() 每次进入 +1 (250Hz)。见 kconfig 中
 * RC_LINK_TIMEOUT_TICKS 的注释, 说明为什么不用 system_getval_us()。 */
static volatile uint32_t g_ctrl_tick       = 0;
static volatile uint32_t g_rc_last_rx_tick = 0;

#pragma section all restore

/* ---- CPU1 独占 (默认段 = dsram1) ----
 *  g_sensor_tick:  CPU1 的 500Hz ISR 写, CPU1 主循环读 → 必须 volatile,
 *                  否则编译器会把它缓存进寄存器, 主循环永远看不到变化。 */
static volatile uint32_t g_sensor_tick    = 0;   /* ISR 递增的节拍         */
static uint32_t          g_sensor_served  = 0;   /* 主循环已处理到的节拍   */
static volatile uint32_t g_sensor_overrun = 0;   /* 累计丢失的节拍数       */
static volatile uint32_t g_sensor_max_us  = 0;   /* 单次解算耗时峰值 [us]  */

/* =========================================================================
 *  跨核数据 (只有这两组, 见 user/isr.c 顶部的核独占资源清单)
 * ========================================================================= */

/* ---- (1) 轮速: CPU0 写 / CPU1 读 ----
 *  单个 32-bit 自然对齐访问在 TriCore 上是原子的, 读到的一定是某一拍的
 *  完整值 (可能旧一拍), 对 1D 速度融合足够, 无需加锁。 */
static volatile float    g_wheel_speed_pub = 0.0f;

/* ---- (2) 导航位姿: CPU1 写 / CPU0 读 ----
 *
 *  和轮速不同, 位姿是 3 个 *必须互相一致* 的浮点: 把旧的 x 和新的 theta
 *  混在一起会让路径跟踪瞬间打错方向。所以用 seqlock:
 *      写前 seq++ (变奇数) → 写数据 → 写后 seq++ (变偶数)
 *      读方读到奇数或前后 seq 不等就重试
 *
 *  正确性依赖两点, 都成立:
 *    - volatile 阻止编译器把 seq 的读写与数据的读写互相重排
 *    - TriCore 是顺序执行核, 不会乱序提交访存; CPU0 经 SRI 读 CPU1 的
 *      DSPR 也保持这个顺序
 *  读方带重试上限, 保证 250Hz 中断不会被卡住 (超限就当位姿无效 → 停车)。 */
static volatile uint32_t g_nav_seq   = 0;
static volatile float    g_nav_x     = 0.0f;   /* ENU 东向 [m] */
static volatile float    g_nav_y     = 0.0f;   /* ENU 北向 [m] */
static volatile float    g_nav_theta = 0.0f;   /* 数学角, CCW 正 [rad] */
static volatile bool     g_nav_valid = false;

/* =========================================================================
 * 2. control_init  —  BLOCKING
 * ========================================================================= */

void control_init(void)
{

    // 上电延迟1s
    printf("wait system start...");
    system_delay_ms(1000);

    // 初始化底盘
    printf("chassis init is going... [0/5]\r\n");
    if (!chassis_init(&g_chassis, NULL)) {
        return;
    }
    printf("chassis init is finished ![5/5]\r\n");


    /* ---- 2c. Remote ---- */
    printf("remote init is going... [0/5]\r\n");
    remote_init();
    printf("remore init is finished ![5/5]\r\n");

    /* ---- 默认: 初始模式, 等待传感器就绪后由外部切换 ---- */
    g_app_mode = APP_MODE_INIT;
    chassis_set_mode(&g_chassis, CHASSIS_MODE_DISABLED);

    /* ---- 失控保护初值 ----
     *  手动急停清除; 链路视为丢失, 直到真的收到第一帧遥控数据。
     *  这样上电/复位后即使 g_app_mode 被切到遥控模式, 在遥控端连上
     *  之前也不会有任何输出。 */
    g_estop_manual    = false;
    g_estop_linkloss  = true;
    g_rc_link_seen    = false;
    g_rc_last_rx_tick = g_ctrl_tick;
}

/* =========================================================================
 * 2b. 急停闩锁 + 遥控链路失控保护
 * ========================================================================= */

void control_rc_link_alive(void)
{
    /* 在 UART2 RX 中断 (prio 17) 中调用, g_ctrl_tick 由 250Hz 中断
     * (prio 30) 写。32 位对齐访问原子, 无需临界区。 */
    g_rc_last_rx_tick = g_ctrl_tick;
    g_rc_link_seen    = true;
}

bool control_rc_link_ok(void)
{
    return !g_estop_linkloss;
}

void control_set_estop(bool on)
{
    g_estop_manual = on;

    if (on) {
        chassis_estop(&g_chassis);
    } else if (!g_estop_linkloss) {
        /* 两条闩锁都清了才真正解除底盘的 state.estop */
        chassis_clear_estop(&g_chassis);
    }
}

bool control_get_estop(void)
{
    return g_estop_manual || g_estop_linkloss;
}

/**
 * failsafe_update  —  250Hz, 在 control_isr_ctrl() 开头调用
 *
 * 链路判活依据: ano_get_control_frames() 由 remote_callback() 转成
 * control_rc_link_alive() 的时间戳 (见 control_remote.c)。
 *
 * 恢复策略: 链路回来 *不* 立即放行, 必须等油门回中。否则断链前的旧油门
 * 值还留在 remote.rc_throttle 里, 一解除急停车辆会带着它突然窜出去。
 */
static void failsafe_update(void)
{
#if RC_FAILSAFE_ENABLE
    uint32_t age_ticks;

    if (!g_rc_link_seen) {
        g_estop_linkloss = true;        /* 上电后还没收到过任何遥控帧 */
        return;
    }

    /* 无符号相减, 跨 uint32 回绕结果正确 (198 天才回绕一次) */
    age_ticks = g_ctrl_tick - g_rc_last_rx_tick;

    if (age_ticks > RC_LINK_TIMEOUT_TICKS) {
        g_estop_linkloss = true;
    } else if (g_estop_linkloss) {
        int16_t thr = remote.rc_throttle;
        if (thr <= RC_THROTTLE_NEUTRAL && thr >= -RC_THROTTLE_NEUTRAL) {
            g_estop_linkloss = false;
            if (!g_estop_manual) {
                chassis_clear_estop(&g_chassis);
            }
        }
    }
#else
    g_estop_linkloss = false;
#endif
}

/* =========================================================================
 * 3. 定位子系统  —  全部运行在 CPU1
 * ========================================================================= */

void sensor_init(void)
{
    printf("=== Control Subsystem Init ===\r\n");

    /* ---- 2a. INS middleware (BLOCKING: IMU+GPS hw → align → NAV) ---- */
    if (!ins_mw_init()) {
        printf("[CTRL] FATAL: ins_mw_init failed! (check IMU, keep STILL)\r\n");
    }

    /* ---- 2b. 节拍对齐 ----
     *  CCU60_CH1 在 Core-0 初始化定时器时就开始触发了, 对准这十几秒里
     *  g_sensor_tick 已经涨了上万拍。这里把已处理位置拉到当前值, 否则
     *  第一次 sensor_solution() 会把这些拍全记成 overrun。 */
    g_sensor_served = g_sensor_tick;

    // GPS初始化
}

/* -------------------------------------------------------------------------
 *  sensor_tick_isr  —  CCU60_CH1, 2ms (500Hz), 由 CPU1 执行
 *
 *  只递增节拍。不能在这里读 IMU / 动 EKF: 它会抢占正在做融合的主循环,
 *  在协方差更新中途插入一次预测。对准阶段 (sensor_init 阻塞轮询 IMU) 本
 *  ISR 也已经在跑, 只做自增所以完全无害。
 * ------------------------------------------------------------------------- */
void sensor_tick_isr(void)
{
    g_sensor_tick++;
}

// 前向声明nav_pose_publish函数，使sensor_solution可编译
static void nav_pose_publish(void);

/* -------------------------------------------------------------------------
 *  sensor_solution  —  CPU1 主循环, 消费 500Hz 节拍
 *
 *  每个节拍处理一次, 分频派发各路融合。500Hz 基准下 (= INS_IMU_ODR_HZ):
 *      ÷20 →  25Hz  车辆运动约束 (静止检测 + 重力 + ZUPT + ZARU)
 *      ÷10 →  50Hz  轮速前向速度融合
 *      ÷25 →  20Hz  GPS 位置 + 速度 + 航向融合
 *      ÷5  → 100Hz  位姿发布给 CPU0
 *
 *  车辆约束为什么从 100Hz 降到 25Hz —— 两条独立的理由:
 *
 *    a) 它是这里最贵的一步。ZUPT(3轴速度) + ZARU(3轴角速度) + 重力(2自由度)
 *       每次要做 6~8 个标量量测更新, 每个 Joseph 型协方差更新是 O(n²)~O(n³),
 *       n=15。实测占了整个解算一半以上的时间 (关约束后 6000us → 3000us)。
 *
 *    b) 100Hz 融合它在统计上就是错的。ZUPT 的"量测"是"车没动", 相邻两次之间
 *       信息几乎完全相关, 而 EKF 把每次都当独立观测处理 —— 100Hz 等于把同一
 *       条信息重复用 100 次, 协方差被人为压小, 滤波器过度自信, 之后真出现
 *       运动时反而不肯相信 IMU。降频既省时间又更接近正确的信息量。
 *
 *  ins_feed_vehicle_constraints() 内部按 *累计 dt* 推进静止检测器 (见
 *  ins_c_api.cpp 的 g_accum_dt_v), 所以降低调用频率不会让静止计时变慢,
 *  只是检测运动起始的延迟从 10ms 变成 40ms —— 对车辆完全够用。
 *
 *  刻意 *不* 做补帧: IMU 每个 ODR 周期只有一个新样本, 落后时连续多次
 *  ins_mw_predict() 会把同一个样本重复积分, 姿态直接飘掉。所以落后就
 *  丢弃并记账到 g_sensor_overrun, 由 sensor_get_overrun() 观测。
 * ------------------------------------------------------------------------- */
void sensor_solution(void)
{
    uint32_t tick = g_sensor_tick;      /* 快照: 全程用同一个值判分频 */
    uint32_t behind;

    if (tick == g_sensor_served) {
        return;                         /* 这一拍的活已经干完 */
    }

    behind = tick - g_sensor_served;    /* 无符号回绕安全 */
    if (behind > 1u) {
        g_sensor_overrun += behind - 1u;
    }
    g_sensor_served = tick;

    {
        uint32_t t0 = system_getval_us();
        uint32_t dur;

        /* ---- 500 Hz: IMU 读取 → EKF 预测 ---- */
        ins_mw_predict();

        /* ---- 各路融合刻意错开相位 ----
         * 决定 overrun 的是 *单拍峰值* 耗时, 不是平均耗时。全部对齐到
         * tick%N==0 时, 每 50 拍就有一拍要同时干 predict+轮速+GPS+发布 四件事,
         * 那一拍必然超时。取互不相交的余数后, 100 拍的周期内任意一拍最多
         * 只有 predict + 一路融合 (已用脚本穷举验证 100 拍内两两无交集)。
         *      vehicle  tick%20==3   →  3,23,43,63,83
         *      odom     tick%10==7   →  7,17,27,...
         *      gps      tick%25==11  →  11,36,61,86
         *      nav      tick%5 ==0   →  0,5,10,...
         * 改任何一个模数都要重新验一遍无交集。 */

        /* ---- 25 Hz: 静止检测 + 重力 + ZUPT + ZARU (最贵的一步, 见上方说明) ---- */
        if ((tick % 20u) == 3u) {
            ins_mw_vehicle_fuse();
        }

        /* ---- 50 Hz: 轮速融合 (轮速由 CPU0 的 250Hz 控制中断发布) ---- */
        if ((tick % 10u) == 7u) {
            ins_mw_odom_fuse(g_wheel_speed_pub);
        }

        /* ---- 20 Hz: GPS 位置 + 速度 + 航向融合 (与 NAV-PVT 输出率一致) ---- */
        if ((tick % 25u) == 11u) {
            ins_mw_gps_fuse();
        }

        /* ---- 100 Hz: 发布位姿给 CPU0 的路径跟踪 ----
         * 和 vehicle_fuse 同拍: 那一拍刚做完姿态约束, 位姿是最新的。
         * 100Hz 对 250Hz 的控制环足够 (每个控制周期最多用到旧 1 拍 = 10ms,
         * 2 m/s 下对应 2 cm 位置滞后)。 */
        if ((tick % 5u) == 0u) {
            nav_pose_publish();
        }

        /* ---- 耗时峰值统计 ----
         * 只记录不打印。printf 是全阻塞的 (见 ins_c_api.cpp 中限频那段的说明),
         * 在这里打一条就等于丢 2~3 个节拍, 测量会污染被测对象。
         * 由 CPU0 通过 sensor_get_stats() 低频取走并输出。
         *
         * system_getval_us() 的回绕点不在 2^32 上 (见 kconfig 里
         * RC_LINK_TIMEOUT_TICKS 的注释), 跨回绕会得到巨大的假差值 ——
         * 这里加 100ms 上限把这种样本丢掉, 只影响极偶然的一次统计。 */
        dur = system_getval_us() - t0;
        if (dur < 100000u && dur > g_sensor_max_us) {
            g_sensor_max_us = dur;
        }
    }
}

/* -------------------------------------------------------------------------
 *  nav_pose_publish  —  CPU1 侧: EKF 的 NED 输出 → 平面 ENU 位姿
 *
 *  坐标系转换 (这是路径跟踪最容易搞错的一步, 写死在这里, 别在别处再转一次):
 *
 *    EKF 输出       NED: pn=北, pe=东, pd=下
 *                   yaw: 北为 0, 顺时针为正 (航海约定)
 *    路径/自行车模型 平面直角: x=东, y=北, theta 为数学角 (CCW 为正)
 *                   bicycle_forward() 用的就是 Δx=Δs·cosθ, Δy=Δs·sinθ
 *
 *    x     = pe
 *    y     = pn
 *    theta = π/2 − yaw
 *
 *  验算:
 *    yaw=0   (朝北) → theta=π/2 → 方向 (cos90°,sin90°)=(0,1)=+y=北  ✓
 *    yaw=π/2 (朝东) → theta=0   → 方向 (1,0)=+x=东                  ✓
 *    yaw 增大 (顺时针) → theta 减小 ✓ (数学系里顺时针就是负向)
 * ------------------------------------------------------------------------- */
static void nav_pose_publish(void)
{
    ins_mw_output_t nav;
    float theta;

    ins_mw_get_output(&nav);

    /* 归一化到 [-π, π], 避免下游做角度差时跨越 ±π 出错 */
    theta = 1.5707963f - nav.euler[2];
    while (theta >  3.14159265f) theta -= 6.28318531f;
    while (theta < -3.14159265f) theta += 6.28318531f;

    g_nav_seq++;                    /* 奇数: 写入中 */
    g_nav_x     = nav.pe;
    g_nav_y     = nav.pn;
    g_nav_theta = theta;
    g_nav_valid = nav.ready;
    g_nav_seq++;                    /* 偶数: 稳定 */
}

bool nav_pose_get(float* x, float* y, float* theta)
{
    uint32_t s1, s2;
    float    lx, ly, lt;
    bool     lv;
    int      retry = 0;

    do {
        s1 = g_nav_seq;
        if (s1 & 1u) { continue; }      /* 写入中, 重试 */
        lx = g_nav_x;  ly = g_nav_y;  lt = g_nav_theta;  lv = g_nav_valid;
        s2 = g_nav_seq;
        if (s1 == s2) {                 /* 读到了一致的一组 */
            if (x)     *x     = lx;
            if (y)     *y     = ly;
            if (theta) *theta = lt;
            return lv;
        }
    } while (++retry < 8);

    return false;   /* 重试超限: 当作位姿无效, 上层会停车而不是用脏数据 */
}

uint32_t sensor_get_overrun(void)
{
    return g_sensor_overrun;
}

void sensor_get_stats(uint32_t* overrun, uint32_t* max_us)
{
    if (overrun) *overrun = g_sensor_overrun;
    if (max_us) {
        *max_us = g_sensor_max_us;
        g_sensor_max_us = 0;    /* 读后清零: 每次取到的是上一个观测窗口的峰值 */
    }
}

/* =========================================================================
 * 4. control_isr_ctrl  —  CCU60_CH0, 4ms / 250 Hz, 由 CPU0 执行
 *
 *  测量和控制放在同一个中断里, 顺序是 measure → dispatch → control:
 *    - 编码器 (TIM4/TIM5 增量 + SPI0 绝对) 和 g_chassis 都只被 CPU0 访问
 *    - 同一帧内先测后控, 没有跨帧相位滞后
 *    - 250Hz 读增量编码器比原来的 1kHz 分辨率更好: 1m/s 时每周期约 24 个
 *      计数 (1kHz 只有 6 个), 速度量化误差从 ~0.17m/s 降到 ~0.04m/s
 * ========================================================================= */

void control_isr_ctrl(void)
{
    /* ---- 4a. 失控保护时基 (250Hz 递增, 供链路超时判定) ---- */
    g_ctrl_tick++;

    /* ---- 4b. 传感器测量: 编码器 → 里程计 ---- */
    chassis_measure(&g_chassis);

    /* ---- 4c. 发布轮速给 CPU1 的 EKF 轮速融合 (跨核 CPU0→CPU1) ---- */
    {
        bicycle_wheel_odom_t wheel_odom;
        chassis_get_wheel_odom(&g_chassis, &wheel_odom);
        g_wheel_speed_pub = wheel_odom.speed_ms;
    }

    /* ---- 4d. 取 CPU1 的导航位姿喂给底盘 (跨核 CPU1→CPU0) ----
     *  必须在 chassis_control() 之前, AUTO 模式的 path_update() 要用。
     *  取不到就以 valid=false 喂入, AUTO 模式会输出零速度。 */
    {
        float nx = 0.0f, ny = 0.0f, nth = 0.0f;
        bool  ok = nav_pose_get(&nx, &ny, &nth);
        chassis_set_nav_pose(&g_chassis, nx, ny, nth, ok);
    }

    /* ---- 4d. 失控保护: 链路超时判定 ---- */
    failsafe_update();

    /* ---- 4e. 急停优先于一切模式指令 ----
     *  放在模式分发之前统一处理, 而不是在每个 case 里重复判断:
     *  AUTO / FOLLOW 等非遥控模式同样受保护 —— 链路断了就意味着失去了
     *  人工干预手段, 自主模式更应该停下。
     *
     *  chassis_estop() 是幂等的, 每 4ms 重复调用只是重写零输出;
     *  它置的 state.estop 闩锁会让 chassis_set_mode() 拒绝离开 DISABLED,
     *  所以即使这里漏掉 return 也不会误输出, 但显式 return 更清晰。 */
    if (g_estop_manual || g_estop_linkloss) {
        chassis_estop(&g_chassis);
        return;
    }

    /* ---- 4f. Mode dispatch (控制量由 remote_callback() 预计算, 此处直接使用) ---- */
    switch (g_app_mode) {

    case APP_MODE_INIT:
        break;

    case APP_MODE_RAW_REMOTE:
        chassis_set_mode(&g_chassis, CHASSIS_MODE_DIRECT);
        chassis_set_duty(&g_chassis, remote.duty_l, remote.duty_r, remote.duty_s);
        break;

    case APP_MODE_CLOSE_REMOTE:
        chassis_set_mode(&g_chassis, CHASSIS_MODE_CLOSED_LOOP);
        chassis_set_wheel_targets(&g_chassis, remote.speed_ms, remote.steer_deg);
        break;

    case APP_MODE_STATE_REMOTE:
        chassis_set_mode(&g_chassis, CHASSIS_MODE_VELOCITY);
        chassis_set_velocity(&g_chassis, remote.v_cmd, remote.omega_cmd);
        break;

    case APP_MODE_AUTO:
        chassis_set_mode(&g_chassis, CHASSIS_MODE_AUTO);
        break;

    case APP_MODE_FOLLOW:
        chassis_set_mode(&g_chassis, CHASSIS_MODE_DISABLED);
        break;

    default:
        break;
    }

    /* ---- 4g. Chassis control (4ms @ 250Hz) ---- */
    chassis_control(&g_chassis);

}

/* =========================================================================
 * 5. control_loop_telemetry  —  20 Hz
 * ========================================================================= */

void control_loop_telemetry(void)
{
    remote_task();

    chassis_state_t  ch_state;
     ins_mw_output_t  nav;

     chassis_get_state(&g_chassis, &ch_state);
     ins_mw_get_output(&nav);

     g_telemetry_seq++;

    /* ---- 定位解算性能监视 (~1Hz, 在 CPU0 上打印) ----
     *
     *  刻意放在 CPU0: printf 是全阻塞的, 在 CPU1 里打一条就丢 2~3 个节拍,
     *  测出来的是被测量本身破坏过的数。这里只是跨核读两个 32 位计数器。
     *
     *  判读:
     *    max=xxx us   应远小于节拍周期 2000us (500Hz)。938us 左右属正常
     *                 (那是 vehicle_fuse 的 3 次 15 维 Joseph 更新)
     *    overrun      应保持不变。持续增长说明 CPU1 跟不上节拍
     *
     *  本函数在 CPU0 主循环里自由跑, 节拍由 250Hz 的 g_ctrl_tick 提供。 */
    {
        static uint32_t last_report_tick = 0;
        if ((uint32_t)(g_ctrl_tick - last_report_tick) >= CONTROL_CTRL_RATE_HZ) {
            uint32_t ovr, max_us;
            last_report_tick = g_ctrl_tick;
            sensor_get_stats(&ovr, &max_us);
            printf("[INS] max=%luus overrun=%lu\r\n",
                   (unsigned long)max_us, (unsigned long)ovr);

            /* ---- 航位推算符号诊断 ----
             *
             *  轮速融合的噪声是 0.05 + 0.05|v| m/s, 比纯 IMU 积分紧得多 ——
             *  它说车往哪走, EKF 就往哪走。所以"位置方向反了"有三种成因,
             *  必须先分开, 否则查 IMU 是白费力气:
             *
             *    wheel_v 为负 (推车前进时)
             *        -> 编码器方向反。EKF 被喂了"在倒车", 位置当然反。
             *           查 MOTOR_ENC_L_CH1/CH2 接线或对调, 与 IMU 无关。
             *    wheel_v ≈ 0 (推车时轮子没转 / 被电机阻尼卡住)
             *        -> EKF 收到"速度为零"的强观测, 会把 IMU 积分出来的速度
             *           一直往零拽, 剩下的位移全是漂移, 方向随机。
             *           这种情况下讨论"符号"没有意义。
             *    wheel_v 为正而 vb 为负
             *        -> 才轮到查 EKF 内部 (比力→导航系变换)。
             *
             *  vb = 机体前向速度 = R^T·v_ned 的第 0 行, 与轮速直接可比。
             *  平面上 vb = vn·cos(yaw) + ve·sin(yaw)。 */
            {
                ins_mw_output_t o;
                float yaw, vb;

                ins_mw_get_output(&o);
                yaw = o.euler[2];
                vb  = o.vn * cosf(yaw) + o.ve * sinf(yaw);

                printf("[ODO] wheel_v=%+.3f  ekf_vb=%+.3f  "
                       "vn=%+.3f ve=%+.3f  yaw=%+.1fdeg  p=(%+.2f,%+.2f)\r\n",
                       (double)g_wheel_speed_pub, (double)vb,
                       (double)o.vn, (double)o.ve,
                       (double)(yaw * 57.29578f),
                       (double)o.pn, (double)o.pe);
            }

            /* GPS 诊断 —— 由 CPU1 写快照, 在这里 (CPU0) 打印。
             * 这些内容原来是 ins_feed_gps() 直接 printf 的, 而那是 CPU1 的
             * 节拍循环: 一条 74 字节的行 = 6.4ms 阻塞, 节拍周期只有 2ms,
             * 打一条丢 3 拍 (实测 max 从 1348us 跳到 6787us, overrun +2)。
             * CPU0 是自由主循环, 阻塞 6ms 只是让遥测晚一点, 不丢数据。 */
            {
                ins_gps_diag_t gd;
                ins_get_gps_diag(&gd);
                if (gd.seq != 0u && (gd.accept + gd.reject) != 0u) {
                    printf("[GPS] acc=%lu rej=%lu(gate=%lu) grade=%d "
                           "noise_h=%.2f v=%.2f vel=%.2f\r\n",
                           (unsigned long)gd.accept,
                           (unsigned long)gd.reject,
                           (unsigned long)gd.gate_reject,
                           gd.last_grade,
                           (double)gd.noise_h, (double)gd.noise_v,
                           (double)gd.noise_vel);
                    if (gd.reject != 0u) {
                        printf("      last rej: fix=%d sv=%d hacc=%.1f "
                               "vacc=%.1f pdop=%.1f | pos=%d vel=%d yaw=%d\r\n",
                               gd.last_fix, gd.last_sats,
                               (double)gd.last_hacc, (double)gd.last_vacc,
                               (double)gd.last_pdop,
                               gd.last_ok_pos, gd.last_ok_vel, gd.last_ok_yaw);
                    }
                }
            }
        }
    }
}

/* =========================================================================
 * 6. Mode Control
 * ========================================================================= */

void control_set_mode(app_mode_t mode)
{
    if (mode > APP_MODE_FOLLOW) return;

    speed_reset_all(&g_chassis.speed_ctrl);
    g_app_mode = mode;
}

app_mode_t control_get_mode(void)
{
    return g_app_mode;
}
