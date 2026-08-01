/**********************************************************************************************************************
 * \file control_remote.c
 * \brief 遥控接收 + 控制量映射 + 遥测上行
 *
 * 报文清单和遥控端需要实现的功能见 doc/REMOTE_PROTOCOL.md。
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_remote.h"

#include "control_user.h"
#include "control_mission.h"
#include "control_park.h"

#include "ano_receive.h"
#include "ano_send.h"
#include "rcp_user.h"
#include "rcp_Category.h"
#include "zf_driver_uart.h"
#include <stdio.h>
#include <math.h>

remote_s remote;

/* PID push 挂起标志: "push" 信号回调置位, pid_push_if_changed() 消费。
 * HMI 发 push 信号 → 再发 data 消息, 两者可能在同一批 UART 帧里,
 * 也可能分两批。信号回调置标志位, pid_push_if_changed() 在下一次
 * remote_task() 无条件强制下发并清标志 — 保证所有 data 都已被处理。 */
static bool g_pending_push = false;

/* 遥测节拍: CCU61_CH0 中断置位, 主循环消费。
 * 必须 volatile —— 中断写、主循环读, 否则编译器会把它缓存进寄存器。
 * (原来是非 volatile 的 uint8_t, 而且 extern 声明藏在 isr.c 的函数体里,
 *  两边根本没做类型检查。) */
volatile uint8_t remote_flag = 0;

/* =========================================================================
 *  RCP signal 回调
 *
 *  全部只做"置状态"这一件事, 不在回调里做阻塞操作 —— 这些回调运行在
 *  rcp_task_handler() 里, 也就是 CPU0 主循环, 和遥测发送共享同一个循环。
 * ========================================================================= */

/* ---- 急停 / 解锁 ---- */

static void rcp_estop(void* arg)
{
    (void)arg;
    /* 走应用层闩锁, 不要直接调 chassis_estop():
     * 闩锁才能被 control_isr_ctrl() 每周期看到, 并且能被 "arm" 解除。 */
    control_set_estop(true);
    /* 急停同时中止任务 —— 否则解除急停那一拍任务会从中断处接着跑,
     * 而车辆位姿早就不在路径上了。 */
    mission_abort_now(MISSION_ABORT_ESTOP);
}

static void rcp_arm(void* arg)
{
    (void)arg;
    control_set_estop(false);
}

/* ---- 复位 ----
 *
 * 原来这里调 control_init(), 那会:
 *   a) 重新执行 remote_init() → rcp_init() → 重新 malloc 整个 RCP 管理结构,
 *      旧的全部泄漏 —— 而我们此刻正运行在旧结构的回调里, 返回后
 *      rcp_task_handler() 还要用旧队列的 Message 指针去 rcp_delete_Message()
 *   b) 内含 system_delay_ms(1000) 并重新 chassis_init(&g_chassis),
 *      而 250Hz 控制中断还在访问同一个结构体
 * 也就是说"复位"这个按钮本身就是一次内存破坏 + 竞态。
 *
 * 现在改成真正轻量的复位: 只清任务状态和急停闩锁, 不重建任何东西。
 * 需要彻底重启就按硬件复位键 —— 那才是干净的。
 */
static void rcp_reset(void* arg)
{
    (void)arg;
    mission_reset(&g_chassis);
    chassis_reset(&g_chassis);       /* 清里程计 + PID 状态, 不重新 init */
    control_set_estop(false);
}

static void rcp_flash_store(void* arg)
{
    (void)arg;
    /* 本工程没有实现参数掉电保存 (没有 flash 抽象层)。
     * 保留这个信号是为了让遥控端的按钮有应答, 但必须明确告知未生效 ——
     * 原来是个空函数体, 遥控端会以为参数已经存进去了。 */
    printf("[RCP] 'store' not implemented: params are volatile, "
           "re-send after power cycle\r\n");
}

/* ---- 模式 ---- */
static void rcp_mode_change(void* arg)
{
    (void)arg;
    app_mode_t next = (app_mode_t)((int)control_get_mode() + 1);
    if (next > APP_MODE_FOLLOW) {
        next = APP_MODE_INIT;
    }
    control_set_mode(next);
}

/* 显式设定模式 (带参数)。递增式切换在 6 个模式里找目标很别扭,
 * 而且遥控端无法确认自己切到了哪一个。 */
static double g_rcp_mode_arg = 0.0;
static void rcp_mode_set(void* arg)
{
    double v = (arg != NULL) ? *(double*)arg : 0.0;
    int    m = (int)(v + 0.5);
    if (m < (int)APP_MODE_INIT || m > (int)APP_MODE_FOLLOW) {
        printf("[RCP] setmode: %d out of range 0..%d\r\n", m, (int)APP_MODE_FOLLOW);
        return;
    }
    control_set_mode((app_mode_t)m);
}

/* ---- 阶段 3: 路径录制 / 回放 ---- */
static void rcp_rec_start(void* arg)
{
    (void)arg;
    if (mission_record_start()) printf("[RCP] record started\r\n");
    else                        printf("[RCP] record start REJECTED (busy)\r\n");
}

static void rcp_rec_stop(void* arg)
{
    (void)arg;
    printf("[RCP] record stopped: %u points\r\n",
           (unsigned)mission_record_stop());
}

static void rcp_replay(void* arg)
{
    (void)arg;
    if (mission_replay_start(&g_chassis, false)) printf("[RCP] replay started\r\n");
    else printf("[RCP] replay REJECTED (need >=2 recorded points, not recording)\r\n");
}

static void rcp_replay_loop(void* arg)
{
    (void)arg;
    if (mission_replay_start(&g_chassis, true)) printf("[RCP] replay(loop) started\r\n");
    else printf("[RCP] replay REJECTED\r\n");
}

/* ---- 阶段 4: 倒车入库 ---- */

/* 把遥控端写进 remote 的入库参数收集成 park_config_t。
 * <=0 的字段表示"用默认值" —— 遥控端不必每次都把 4 个参数全发一遍。 */
static void park_cfg_from_remote(park_config_t* cfg)
{
    park_get_default_config(cfg);

    if (remote.park_radius_m > 0.0f) cfg->turn_radius   = remote.park_radius_m;
    if (remote.park_backup_m > 0.0f) cfg->backup_before = remote.park_backup_m;
    if (remote.park_depth_m  > 0.0f) cfg->slot_depth    = remote.park_depth_m;
    if (remote.park_speed_ms > 0.0f) cfg->speed         = remote.park_speed_ms;
}

static void park_start(park_side_t side)
{
    park_config_t cfg;
    const char* name = (side == PARK_SIDE_LEFT_REAR) ? "LEFT-REAR" : "RIGHT-REAR";

    park_cfg_from_remote(&cfg);

    /* 入库必须在 AUTO 模式下才有意义: 路径跟踪只在 CHASSIS_MODE_AUTO 里跑。
     * 这里主动切过去, 免得遥控端按了入库却因为还在遥控模式而毫无反应。 */
    control_set_mode(APP_MODE_AUTO);

    if (mission_park_start(&g_chassis, side, &cfg)) {
        float fx, fy, fth;
        park_predict_final_pose(g_chassis.nav_x, g_chassis.nav_y, g_chassis.nav_theta,
                                side, &cfg, &fx, &fy, &fth);
        printf("[RCP] park %s started: R=%.2f d1=%.2f d2=%.2f v=%.2f "
               "-> target (%.2f, %.2f, %.0fdeg)\r\n",
               name, (double)cfg.turn_radius, (double)cfg.backup_before,
               (double)cfg.slot_depth, (double)cfg.speed,
               (double)fx, (double)fy, (double)(fth * 57.29578f));
    } else {
        printf("[RCP] park %s REJECTED (nav pose invalid or buffer too small)\r\n",
               name);
    }
}

static void rcp_park_left(void* arg)  { (void)arg; park_start(PARK_SIDE_LEFT_REAR);  }
static void rcp_park_right(void* arg) { (void)arg; park_start(PARK_SIDE_RIGHT_REAR); }

/* 带参数的入库信号: stuff.double = 0 → 左后方, 1 → 右后方。
 * 和上面两个无参信号并存 —— 物理遥控器按键适合用无参信号 (一键一信号),
 * 上位机 GUI 适合用带参信号 (一个下拉框)。 */
static double g_rcp_park_arg = 1.0;
static void rcp_park(void* arg)
{
    double v = (arg != NULL) ? *(double*)arg : 1.0;
    park_start((v < 0.5) ? PARK_SIDE_LEFT_REAR : PARK_SIDE_RIGHT_REAR);
}

/* ---- 阶段 5: 任务中止 / 复位 ---- */

static void rcp_abort(void* arg)
{
    (void)arg;
    mission_abort_now(MISSION_ABORT_USER);
    printf("[RCP] mission ABORT (user)\r\n");
}

static void rcp_mission_reset(void* arg)
{
    (void)arg;
    mission_reset(&g_chassis);
    printf("[RCP] mission reset -> IDLE\r\n");
}

/* ---- 位置复位: 强制当前位置为 (0,0,0) ---- */
static void rcp_location(void* arg)
{
    (void)arg;
    nav_pose_reset();

    /* 位姿复位之后必须把路径进度也归零 (FIX_LOG KI-003)。
     *
     * 原因: 复位把车辆位姿改成 (0,0,~0), 路径坐标的含义整体变了, 但
     * path.current 还停在复位前的进度上。两种坏结果:
     *   a) 之前已经跑完 → path_complete=true → AUTO 一直输出零速,
     *      表现是"复位之后车再也不动了"
     *   b) 停在中间某个航点 → 车以为自己在路径中段, 而实际位姿已经回到原点,
     *      前视点方向完全错
     *
     * 注: 这里只改 *行为*, 没有改协议 —— "location" 信号本身、帧格式、
     * 注册表都没动。 */
    path_restart(&g_chassis.path);

    printf("[RCP] location reset -> (0,0,0), path progress reset\r\n");
}

/* ---- PID 参数 pull / push ---- */

/**
 * @brief "pull" 信号回调: 从底盘读回当前生效的 PID 增益并写入 remote 字段。
 *
 * 协议序列: HMI → 车辆: signal "pull" → request data "speed_kp" / "speed_ki" /
 *           "steer_kp" / "steer_kd" / "pid_now" / ...
 * 回调在 signal 帧到达时触发, 此时后续的 request 帧可能尚未被处理。
 * 因此回调负责把 remote.* 字段刷新为底盘当前真实值, 确保 request 应答
 * 返回的是刚拉回的新值而非上一拍的旧值。
 *
 * 轮询路径 (pid_push_if_changed) 的 last_* 不在此处更新:
 * pull 后 remote.* == 底盘真值, 不会再被检测为"变化", 不会误触发下发。
 */
static void rcp_pull(void* arg)
{
    (void)arg;

    chassis_get_pid_gains(&g_chassis,
                          &remote.speed_kp, &remote.speed_ki,
                          &remote.steer_kp, &remote.steer_kd);

    printf("[RCP] pull: PID synced from chassis "
           "(spd_kp=%.1f spd_ki=%.1f steer_kp=%.1f steer_kd=%.1f)\r\n",
           (double)remote.speed_kp, (double)remote.speed_ki,
           (double)remote.steer_kp, (double)remote.steer_kd);
}

/**
 * @brief "push" 信号回调: 通知车辆遥控端即将/已发送新 PID 参数。
 *
 * 协议序列: HMI → 车辆: signal "push" → data "speed_kp" / "speed_ki" / ...
 * signal 帧 *先于* data 帧发送, 所以此回调触发时 remote.* 可能还未被
 * 后续的 data 帧更新。因此回调只置 pending 标志, 由 remote_task() 末尾的
 * pid_push_if_changed() 在 rcp_task_handler() 排空消息队列之后消费:
 *   - 如果 data 帧已全部入队: 本轮 remote_task() 即生效
 *   - 如果 data 帧尚未到齐: 下一轮 remote_task() 强制生效
 */
static void rcp_push(void* arg)
{
    (void)arg;
    g_pending_push = true;
    printf("[RCP] push signal received, pending apply...\r\n");
}

/* =========================================================================
 *  遥测: 车辆状态镜像到 RCP data 分类
 *
 *  这些变量由 remote_task() 每个遥测周期刷新, 遥控端用 request 分类按名字
 *  拉取 (rcp_Category_Request_ParseHandler → rcp_unparse)。
 *  注册成 data 而不是自己发 JSON, 是为了复用 RCP 已有的请求/应答机制。
 * ========================================================================= */

static float g_tm_pose[3];       /* NED: x=北[m], y=东[m], theta=yaw[rad]        */
static float g_tm_euler[3];      /* roll, pitch, yaw [rad]                   */
static float g_tm_vel[3];        /* NED: vn, ve, vd [m/s]                    */
static float g_tm_wheel[3];      /* speed_left, speed_right [m/s], steer[deg]*/
static float g_tm_pid[4];        /* 当前 *生效* 的 speed_kp/ki, steer_kp/kd  */
static float g_tm_mission[6];    /* state, abort, progress, xtrack, rec_n, side */
static float g_tm_health[4];     /* nav_valid, estop, rc_link, filter_mode   */

/* =========================================================================
 *  remote_init
 * ========================================================================= */

void remote_init(void)
{
    printf("[remote 0/4] >>> uart init is going... \r\n");
    uart_init(UART_2, 115200, UART2_TX_P33_9, UART2_RX_P33_8);
    uart_rx_interrupt(UART_2, 1);
    printf("[remote 1/4] <<< uart init is ok !\r\n");

    /* ---- ANO 遥控通道 ----
     * 只注册 CH0/CH1。CH2..CH9 在本协议里是 *上行* 通道 (车→遥控端),
     * 不注册就不会被下行帧写入。 */
    printf("[remote 1/4] >>> ano init is going... \r\n");
    ano_set_control_ch(&remote.rc_throttle, 0);
    ano_set_control_ch(&remote.rc_steer,    1);
    printf("[remote 2/4] <<< ano init is ok !\r\n");

    /* ---- 入库参数默认值 (0 = 用 kconfig 默认, 见 park_cfg_from_remote) ---- */
    remote.park_radius_m = 0.0f;
    remote.park_backup_m = 0.0f;
    remote.park_depth_m  = 0.0f;
    remote.park_speed_ms = 0.0f;

    /* PID 字段初值取当前生效值, 这样遥控端一上来 request 回读到的就是真值,
     * 而不是 0 (0 会让人以为增益是 0)。 */
    chassis_get_pid_gains(&g_chassis, &remote.speed_kp, &remote.speed_ki,
                          &remote.steer_kp, &remote.steer_kd);

    /* ---- RCP 信号通道 ---- */
    printf("[remote 2/4] >>> rcp init is going... \r\n");
    rcp_init();

    /* 安全 / 模式 */
    rcp_Category_Signal_Register_Signal("estop",   "void", NULL, rcp_estop);
    rcp_Category_Signal_Register_Signal("arm",     "void", NULL, rcp_arm);
    rcp_Category_Signal_Register_Signal("reset",   "void", NULL, rcp_reset);
    rcp_Category_Signal_Register_Signal("store",   "void", NULL, rcp_flash_store);
    rcp_Category_Signal_Register_Signal("mode",    "void", NULL, rcp_mode_change);
    rcp_Category_Signal_Register_Signal("setmode", "double", &g_rcp_mode_arg, rcp_mode_set);

    /* 阶段 3: 录制 / 回放 */
    rcp_Category_Signal_Register_Signal("rec_start",   "void", NULL, rcp_rec_start);
    rcp_Category_Signal_Register_Signal("rec_stop",    "void", NULL, rcp_rec_stop);
    rcp_Category_Signal_Register_Signal("replay",      "void", NULL, rcp_replay);
    rcp_Category_Signal_Register_Signal("replay_loop", "void", NULL, rcp_replay_loop);

    /* 阶段 4: 倒车入库 —— 左后方 / 右后方必须由遥控端指定 */
    rcp_Category_Signal_Register_Signal("park_l", "void",   NULL, rcp_park_left);
    rcp_Category_Signal_Register_Signal("park_r", "void",   NULL, rcp_park_right);
    rcp_Category_Signal_Register_Signal("park",   "double", &g_rcp_park_arg, rcp_park);

    /* 阶段 5: 任务中止 */
    rcp_Category_Signal_Register_Signal("abort",    "void", NULL, rcp_abort);
    rcp_Category_Signal_Register_Signal("m_reset",  "void", NULL, rcp_mission_reset);

    /* 位置复位: 强制当前导航位姿为原点 */
    rcp_Category_Signal_Register_Signal("location", "void", NULL, rcp_location);

    /* PID 参数 pull / push: 配合遥控端 Page_parameter 的 Pull/Push 按钮 */
    rcp_Category_Signal_Register_Signal("pull",     "void", NULL, rcp_pull);
    rcp_Category_Signal_Register_Signal("push",     "void", NULL, rcp_push);

    printf("[remote 3/4] <<< rcp init is ok !\r\n");

    /* ---- RCP 参数通道 (可读可写) ---- */
    printf("[remote 3/4] >>> rcp param init is going... \r\n");
    rcp_Category_Data_Register_Data("speed_kp", "float", &remote.speed_kp, 1);
    rcp_Category_Data_Register_Data("speed_ki", "float", &remote.speed_ki, 1);
    rcp_Category_Data_Register_Data("steer_kp", "float", &remote.steer_kp, 1);
    rcp_Category_Data_Register_Data("steer_kd", "float", &remote.steer_kd, 1);

    rcp_Category_Data_Register_Data("park_r_m", "float", &remote.park_radius_m, 1);
    rcp_Category_Data_Register_Data("park_d1",  "float", &remote.park_backup_m, 1);
    rcp_Category_Data_Register_Data("park_d2",  "float", &remote.park_depth_m,  1);
    rcp_Category_Data_Register_Data("park_v",   "float", &remote.park_speed_ms, 1);

    /* ---- RCP 遥测通道 (只读: 车辆每周期刷新, 遥控端 request 拉取) ---- */
    rcp_Category_Data_Register_Data("pose",    "float", g_tm_pose,    3);
    rcp_Category_Data_Register_Data("euler",   "float", g_tm_euler,   3);
    rcp_Category_Data_Register_Data("vel_ned", "float", g_tm_vel,     3);
    rcp_Category_Data_Register_Data("wheel",   "float", g_tm_wheel,   3);
    rcp_Category_Data_Register_Data("pid_now", "float", g_tm_pid,     4);
    rcp_Category_Data_Register_Data("mission", "float", g_tm_mission, 6);
    rcp_Category_Data_Register_Data("health",  "float", g_tm_health,  4);
    printf("[remote 4/4] <<< rcp param init is ok !\r\n");
}

/* =========================================================================
 *  remote_callback  —  UART2 RX 中断 (prio 17)
 *
 *  这里 *只* 做两件事: 把字节喂进协议栈, 刷新链路判活时间戳。
 *  控制量映射搬到 remote_update() (250Hz 中断) 了 —— 见头文件说明。
 * ========================================================================= */

void remote_callback(void)
{
    uint8_t byte;

    while (uart_query_byte(UART_2, &byte)) {
        uart_receive_8bit(rcp_administrator->uart_port_ad, byte);
    }

    /* ---- 链路判活: 有新的校验通过的 0x40 帧就刷新时间戳 ----
     * ano_get_control_frames() 只在 Fletcher-8 校验通过、且帧里真的带了
     * 油门通道时才递增, 所以线路噪声凑出的假帧头和空帧都骗不过失控保护。 */
    {
        static uint32_t last_frames = 0;
        uint32_t frames = ano_get_control_frames();
        if (frames != last_frames) {
            last_frames = frames;
            control_rc_link_alive();
        }
    }
}

/* =========================================================================
 *  remote_update  —  250Hz 控制中断
 *
 *  RC 原始值 → 各模式的控制量。
 *
 *  为什么不再做"变化才重算"的优化: 那个优化需要 static 的 last_throttle /
 *  last_steer, 而模式切换时 RC 值可能没变, 于是新模式的控制量字段一直是
 *  上一个模式留下的旧值 (甚至是 0)。每拍无条件重算只是十几条浮点指令,
 *  在 4ms 的预算里完全不值得为它引入这种状态。
 * ========================================================================= */

void remote_update(void)
{
    /* 取一次快照: rc_throttle/rc_steer 由 UART RX 中断 (prio 17) 写入,
     * 本函数在 250Hz 中断 (prio 30) 里跑, 优先级更高不会被它抢占,
     * 但两个 int16 分开读仍可能跨越一次 RX 中断。快照保证同一拍用同一组值。 */
    int16_t thr   = remote.rc_throttle;
    int16_t steer = remote.rc_steer;

    switch (g_app_mode) {

    /* rc_throttle: -100..100    rc_steer: -80..80 */
    case APP_MODE_RAW_REMOTE:
        remote.duty_l = (int32_t)thr   * 20;
        remote.duty_r = (int32_t)thr   * 20;
        remote.duty_s = (int32_t)steer * 20;
        break;

    case APP_MODE_CLOSE_REMOTE:
        remote.speed_ms  = (float)thr * 0.03f;      /* ±3 m/s 满量程 */
        remote.steer_deg = (float)steer;
        break;

    case APP_MODE_STATE_REMOTE:
        remote.v_cmd     = (float)thr   * 0.05f;    /* ±3 m/s   */
        remote.omega_cmd = (float)steer * 0.01745f;  /* ±1.4 rad/s */
        break;

    default:
        /* AUTO / FOLLOW / INIT: 遥控摇杆不参与控制。
         * 清零是刻意的 —— 万一后面又切回遥控模式, 不该带着旧值起步。 */
        remote.duty_l = remote.duty_r = remote.duty_s = 0;
        remote.speed_ms = remote.steer_deg = 0.0f;
        remote.v_cmd = remote.omega_cmd = 0.0f;
        break;
    }
}

/* =========================================================================
 *  PID 参数下发
 *
 *  RCP 的 data 分类会把遥控端发来的值直接写进 remote.speed_kp 等字段, 但
 *  没有任何回调通知我们"变了"。所以这里轮询比对: 值变了才下发。
 *  (原来完全没有这一步, 遥控端调参有应答但底盘一直用编译进去的默认增益。)
 * ========================================================================= */

static void pid_push_if_changed(void)
{
    static float last_skp = -1.0f, last_ski = -1.0f;
    static float last_tkp = -1.0f, last_tkd = -1.0f;

    bool changed = (remote.speed_kp != last_skp || remote.speed_ki != last_ski ||
                    remote.steer_kp != last_tkp || remote.steer_kd != last_tkd);

    if (g_pending_push || changed) {
        g_pending_push = false;

        last_skp = remote.speed_kp;  last_ski = remote.speed_ki;
        last_tkp = remote.steer_kp;  last_tkd = remote.steer_kd;

        chassis_set_pid_gains(&g_chassis,
                              remote.speed_kp, remote.speed_ki,
                              remote.steer_kp, remote.steer_kd);

        printf("[RCP] PID applied: spd(kp=%.1f ki=%.1f) steer(kp=%.1f kd=%.1f)%s\r\n",
               (double)remote.speed_kp, (double)remote.speed_ki,
               (double)remote.steer_kp, (double)remote.steer_kd,
               changed ? "" : " (force-push)");
    }
}

/* =========================================================================
 *  遥测刷新 + 推送
 * ========================================================================= */

static void telemetry_refresh(void)
{
    chassis_state_t  st;
    mission_status_t ms;
    ins_mw_output_t  nav;
    float nx = 0.0f, ny = 0.0f, nth = 0.0f;
    bool  nav_ok;

    chassis_get_state(&g_chassis, &st);         // 获取底盘状态
    mission_get_status(&ms);                    // 获取任务状态
    ins_mw_get_output(&nav);                    // 获取惯导状态
    nav_ok = nav_pose_get(&nx, &ny, &nth);      // 获取nav信息

    g_tm_pose[0] = nx;   g_tm_pose[1] = ny;   g_tm_pose[2] = nth;

    g_tm_euler[0] = nav.euler[0];
    g_tm_euler[1] = nav.euler[1];
    g_tm_euler[2] = nav.euler[2];

    g_tm_vel[0] = nav.vn;  g_tm_vel[1] = nav.ve;  g_tm_vel[2] = nav.vd;

    g_tm_wheel[0] = st.speed_left;
    g_tm_wheel[1] = st.speed_right;
    g_tm_wheel[2] = st.steer_angle * 57.29578f;

    chassis_get_pid_gains(&g_chassis, &g_tm_pid[0], &g_tm_pid[1],
                          &g_tm_pid[2], &g_tm_pid[3]);

    g_tm_mission[0] = (float)ms.state;
    g_tm_mission[1] = (float)ms.abort_reason;
    g_tm_mission[2] = ms.progress;
    g_tm_mission[3] = ms.cross_track_m;
    g_tm_mission[4] = (float)ms.record_count;
    g_tm_mission[5] = (float)ms.park_side;

    g_tm_health[0] = nav_ok ? 1.0f : 0.0f;
    g_tm_health[1] = control_get_estop()   ? 1.0f : 0.0f;
    g_tm_health[2] = control_rc_link_ok()  ? 1.0f : 0.0f;
    g_tm_health[3] = (float)nav.filter_mode;
}

/**
 * 二进制遥测推送 —— 每个遥测周期只发 *一* 种报文, 轮转。
 *
 * uart_write_buffer() 底层的 IfxAsclin_write8() 是逐字节全阻塞的
 * (115200 下每字节 86.8us)。一帧 ANO 报文含帧头校验约 20~40 字节 = 1.7~3.5ms。
 * 一次把四种报文全发出去就是 10ms 以上, 而这个函数跑在 CPU0 主循环里,
 * 和 RCP 指令处理抢同一个循环 —— 会明显推迟指令响应。
 * 所以轮转: 遥测周期 20Hz 时每种报文 5Hz, 单次占用只有一帧的时间。
 */
static void telemetry_push(void)
{
    static uint8_t slot = 0;
    ins_mw_output_t nav;
    chassis_state_t st;
    mission_status_t ms;

    switch (slot) {

    case 0:   /* 姿态 (deg, ANO 约定) */
        ins_mw_get_output(&nav);
        send_ANO_att(nav.euler[1] * 57.29578f,
                     nav.euler[0] * 57.29578f,
                     nav.euler[2] * 57.29578f,
                     (char)nav.filter_mode);
        break;

    case 1:   /* NED 位置 */
        ins_mw_get_output(&nav);
        send_ANO_pos(nav.pn, nav.pe, nav.pd);
        break;

    case 2:   /* NED 速度 */
        ins_mw_get_output(&nav);
        send_ANO_vel(nav.vn, nav.ve, nav.vd);
        break;

    default: {/* 底盘 + 任务状态: 10 个 int16 通道 */
        int16_t d[10] = {0};
        float   nx = 0.0f, ny = 0.0f, nth = 0.0f;
        bool    ok;

        chassis_get_state(&g_chassis, &st);
        mission_get_status(&ms);
        ok = nav_pose_get(&nx, &ny, &nth);

        /* CH0/CH1 保持 0: 它们是 *下行* 的油门/转角通道, 上行不占用,
         * 否则一旦链路被回环就等于自己给自己发遥控指令。 */
        d[2] = (int16_t)(st.speed_left  * 1000.0f);   /* mm/s      */
        d[3] = (int16_t)(st.speed_right * 1000.0f);   /* mm/s      */
        d[4] = (int16_t)(st.steer_angle * 5729.578f); /* 0.01 deg  */
        d[5] = (int16_t)(nx * 100.0f);                /* cm        */
        d[6] = (int16_t)(ny * 100.0f);                /* cm        */
        d[7] = (int16_t)(nth * 5729.578f);            /* 0.01 deg  */
        d[8] = (int16_t)((int)ms.state | ((int)ms.abort_reason << 4)
                         | ((int)g_app_mode << 8));
        d[9] = (int16_t)((ok ? 1 : 0)
                         | (control_get_estop()  ? 2 : 0)
                         | (control_rc_link_ok() ? 4 : 0)
                         | ((int)ms.record_count << 4));
        send_ANO_control(d);
        break;
    }
    }

    slot = (uint8_t)((slot + 1u) & 3u);
}

/* =========================================================================
 *  remote_print_diag  —  ~1Hz 串口诊断
 * ========================================================================= */

void remote_print_diag(void)
{
    mission_status_t ms;
    mission_get_status(&ms);

    printf("[RC] thr=%d steer=%d | duty=(%ld,%ld,%ld) | spd=%.2f s_deg=%.1f | "
           "v=%.2f w=%.2f | mode=%d\r\n",
           (int)remote.rc_throttle, (int)remote.rc_steer,
           (long)remote.duty_l, (long)remote.duty_r, (long)remote.duty_s,
           (double)remote.speed_ms, (double)remote.steer_deg,
           (double)remote.v_cmd, (double)remote.omega_cmd,
           (int)g_app_mode);

    printf("[MISSION] %s abort=%s prog=%.2f xtrack=%.2fm rec=%u%s park=%s\r\n",
           mission_state_name(ms.state), mission_abort_name(ms.abort_reason),
           (double)ms.progress, (double)ms.cross_track_m,
           (unsigned)ms.record_count, ms.record_overflow ? "(OVF)" : "",
           (ms.park_side == PARK_SIDE_LEFT_REAR) ? "L" : "R");
}

/* =========================================================================
 *  remote_task  —  CPU0 主循环
 * ========================================================================= */

void remote_task(void)
{
    /* 1. 处理遥控端发来的 RCP 指令 (内部会排空消息队列) */
    rcp_task_handler();

    /* 2. PID 参数变化则下发到底盘 */
    pid_push_if_changed();

    /* 3. 遥测: 由 CCU61_CH0 定时中断定节拍 */
    if (remote_flag != 0) {
        remote_flag = 0;
//        ins_mw_print();
        telemetry_refresh();   /* 刷新 RCP 可拉取的遥测变量 (纯内存操作) */
        telemetry_push();      /* 推一帧二进制遥测 (阻塞串口约 2~4ms) */
    }
}
