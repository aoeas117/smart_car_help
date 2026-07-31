/* 任务状态机自检 —— 不需要实车。
 *
 * 重点验证 ABORT 逻辑, 因为这是安全相关的、且上板测试代价最高的部分:
 *   - 去抖: 单拍异常不该中止, 连续异常必须中止
 *   - 闩锁: 中止后条件恢复也不能自己接着跑
 *   - 录制: 按位移采样, 停车不灌缓冲区, 溢出有标志
 */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "control_mission.h"
#include "control_kconfig.h"

static int failures = 0;
static void chk(const char* name, int cond)
{
    if (!cond) failures++;
    printf("  %-58s %s\n", name, cond ? "ok" : "*** FAIL ***");
}
static void chk_state(const char* name, mission_state_t got, mission_state_t want)
{
    int ok = (got == want);
    if (!ok) failures++;
    printf("  %-58s %-9s (want %s) %s\n", name,
           mission_state_name(got), mission_state_name(want), ok ? "ok" : "*** FAIL ***");
}

/* 被测代码引用的全局底盘实例 */
chassis_t g_chassis;

static const float DT = 1.0f / (float)CONTROL_CTRL_RATE_HZ;

static void chassis_stub_init(void)
{
    memset(&g_chassis, 0, sizeof(g_chassis));
    g_chassis.config.loop_rate_hz = (float)CONTROL_CTRL_RATE_HZ;
    g_chassis.config.bike_cfg.wheelbase       = ACK_WHEELBASE_M;
    g_chassis.config.bike_cfg.track_width     = ACK_TRACK_WIDTH_M;
    g_chassis.config.bike_cfg.max_steer_angle = ACK_MAX_STEER_ANGLE_RAD;
    g_chassis.bike.config = g_chassis.config.bike_cfg;

    {
        path_config_t pc;
        memset(&pc, 0, sizeof(pc));
        pc.mode           = PATH_MODE_DIRECT;
        pc.lookahead_min  = PATH_LOOKAHEAD_MIN_M;
        pc.lookahead_gain = PATH_LOOKAHEAD_GAIN_S;
        pc.max_speed      = PATH_MAX_SPEED_MS;
        pc.max_accel      = PATH_MAX_ACCEL_MS2;
        pc.max_decel      = PATH_MAX_DECEL_MS2;
        pc.max_omega      = PATH_MAX_OMEGA_RADS;
        pc.goal_tolerance = PATH_GOAL_TOLERANCE_M;
        path_init(&g_chassis.path, &pc);
    }
}

/* 喂 n 拍, 位姿固定 */
static void tick_n(int n, bool nav_ok, float x, float y, float th, bool estop)
{
    int i;
    for (i = 0; i < n; i++)
        mission_update(&g_chassis, nav_ok, x, y, th, estop, DT);
}

/* ------------------------------------------------------------------ */
static void test_record(void)
{
    mission_status_t st;
    int i;

    printf("\n== 阶段3: 录制按位移采样 ==\n");
    chassis_stub_init();
    mission_init();

    chk("初始状态 IDLE", 1);
    chk_state("mission_init 后", (mission_get_status(&st), st.state), MISSION_IDLE);

    chk("record_start 成功", mission_record_start());
    mission_get_status(&st);
    chk_state("录制中", st.state, MISSION_RECORDING);

    /* 车停在原地喂 1000 拍 —— 按位移采样应该只记到第 1 个点 */
    tick_n(1000, true, 0.0f, 0.0f, 0.0f, false);
    mission_get_status(&st);
    printf("  静止 1000 拍后录到 %u 个点\n", st.record_count);
    chk("静止不会灌满缓冲区 (<=1 点)", st.record_count <= 1);

    /* 沿 x 前进, 每拍走 1cm。RECORD_STEP_M=0.10 → 每 10 拍记一个点 */
    for (i = 1; i <= 500; i++)
        mission_update(&g_chassis, true, 0.01f * (float)i, 0.0f, 0.0f, false, DT);

    mission_get_status(&st);
    printf("  前进 5.00 m 后录到 %u 个点 (理论 ~%d)\n",
           st.record_count, (int)(5.0f / RECORD_STEP_M));
    /* 理论 50 点, 实测 47: 判据是 d >= step, 而 x = 0.01f*i 的浮点累积让
     * 每次实际跨过阈值的位移略大于 step (~0.106 m), 所以点数略少于 5.0/step。
     * 这是采样判据的正常行为, 不是缺陷 —— 只要点距 <= 前视距离就够用。
     * 放宽到 44..52 只验证"按位移采样在工作", 不锁死一个精确点数。 */
    chk("按位移采样点数合理", st.record_count >= 44 && st.record_count <= 52);

    chk("record_stop 返回点数", mission_record_stop() == st.record_count);
    mission_get_status(&st);
    chk_state("停止录制后回 IDLE", st.state, MISSION_IDLE);

    /* 位姿无效时不该记点 */
    {
        uint16_t before;
        mission_record_start();
        mission_get_status(&st); before = st.record_count;
        tick_n(500, false, 99.0f, 99.0f, 0.0f, false);
        mission_get_status(&st);
        chk("位姿无效时不记点", st.record_count == before);
        mission_record_stop();
    }
}

static void test_record_overflow(void)
{
    mission_status_t st;
    int i;

    printf("\n== 阶段3: 录制缓冲区溢出 ==\n");
    chassis_stub_init();
    mission_init();
    mission_record_start();

    /* 走远到必然超过 RECORD_MAX_POINTS */
    for (i = 1; i <= (RECORD_MAX_POINTS + 100) * 12; i++)
        mission_update(&g_chassis, true, 0.01f * (float)i, 0.0f, 0.0f, false, DT);

    mission_get_status(&st);
    printf("  录到 %u 点 (上限 %d), overflow=%d\n",
           st.record_count, RECORD_MAX_POINTS, (int)st.record_overflow);
    chk("点数不超过缓冲区上限", st.record_count <= RECORD_MAX_POINTS);
    chk("溢出被标记", st.record_overflow);
    mission_record_stop();
}

static void test_replay_and_done(void)
{
    mission_status_t st;
    int i;

    printf("\n== 阶段3/5: 回放 → DONE ==\n");
    chassis_stub_init();
    mission_init();

    chk("点数不足时拒绝回放", !mission_replay_start(&g_chassis, false));

    /* 录一条直线 */
    mission_record_start();
    for (i = 1; i <= 300; i++)
        mission_update(&g_chassis, true, 0.01f * (float)i, 0.0f, 0.0f, false, DT);
    mission_record_stop();

    chk("回放启动成功", mission_replay_start(&g_chassis, false));
    mission_get_status(&st);
    chk_state("回放中", st.state, MISSION_REPLAY);
    chk("mission_is_tracking 为真", mission_is_tracking());

    /* 沿路径走到底 —— path_update 由 chassis_control 调, 这里手动推进 */
    for (i = 1; i <= 400 && st.state == MISSION_REPLAY; i++) {
        float x = 0.01f * (float)i;
        bicycle_odom_t od = {0};
        od.x = x; od.y = 0.0f; od.theta = 0.0f; od.v = 0.5f;
        path_update(&g_chassis.path, &od, 0.5f, DT);
        mission_update(&g_chassis, true, x, 0.0f, 0.0f, false, DT);
        mission_get_status(&st);
    }
    mission_get_status(&st);
    chk_state("跟完路径后 DONE", st.state, MISSION_DONE);
    chk("DONE 后 is_tracking 为假", !mission_is_tracking());
}

static void test_abort_nav(void)
{
    mission_status_t st;
    int i;

    printf("\n== 阶段5: ABORT — 位姿无效 (去抖) ==\n");
    chassis_stub_init();
    mission_init();
    mission_record_start();
    for (i = 1; i <= 300; i++)
        mission_update(&g_chassis, true, 0.01f * (float)i, 0.0f, 0.0f, false, DT);
    mission_record_stop();
    mission_replay_start(&g_chassis, false);

    /* 单拍无效 → 不该中止 */
    tick_n(1, false, 0.0f, 0.0f, 0.0f, false);
    mission_get_status(&st);
    chk_state("单拍位姿无效不中止", st.state, MISSION_REPLAY);

    /* 恢复有效, 去抖计数应清零 */
    tick_n(1, true, 0.0f, 0.0f, 0.0f, false);
    /* 再来 ABORT_NAV_INVALID_TICKS-1 拍无效 → 仍不中止 */
    tick_n(ABORT_NAV_INVALID_TICKS - 1, false, 0.0f, 0.0f, 0.0f, false);
    mission_get_status(&st);
    chk_state("连续无效但未到阈值仍不中止", st.state, MISSION_REPLAY);

    /* 再一拍 → 中止 */
    tick_n(1, false, 0.0f, 0.0f, 0.0f, false);
    mission_get_status(&st);
    chk_state("达到阈值后中止", st.state, MISSION_ABORT);
    chk("中止原因 = NAV_INVALID", st.abort_reason == MISSION_ABORT_NAV_INVALID);

    /* 闩锁: 位姿恢复正常也不能自己接着跑 */
    tick_n(500, true, 0.0f, 0.0f, 0.0f, false);
    mission_get_status(&st);
    chk_state("ABORT 是闩锁, 条件恢复后仍停在 ABORT", st.state, MISSION_ABORT);

    mission_reset(&g_chassis);
    mission_get_status(&st);
    chk_state("mission_reset 后回 IDLE", st.state, MISSION_IDLE);
    chk("reset 清掉中止原因", st.abort_reason == MISSION_ABORT_NONE);
}

static void test_abort_estop(void)
{
    mission_status_t st;
    int i;

    printf("\n== 阶段5: ABORT — 急停 (立即, 不去抖) ==\n");
    chassis_stub_init();
    mission_init();
    mission_record_start();
    for (i = 1; i <= 300; i++)
        mission_update(&g_chassis, true, 0.01f * (float)i, 0.0f, 0.0f, false, DT);
    mission_record_stop();
    mission_replay_start(&g_chassis, false);

    tick_n(1, true, 0.0f, 0.0f, 0.0f, true);
    mission_get_status(&st);
    chk_state("急停单拍即中止 (安全项不去抖)", st.state, MISSION_ABORT);
    chk("中止原因 = ESTOP", st.abort_reason == MISSION_ABORT_ESTOP);

    /* 解除急停不该自动恢复任务 */
    tick_n(500, true, 0.0f, 0.0f, 0.0f, false);
    mission_get_status(&st);
    chk_state("解除急停后不自动恢复", st.state, MISSION_ABORT);
}

static void test_abort_cross_track(void)
{
    mission_status_t st;
    int i;

    printf("\n== 阶段5: ABORT — 横向偏差 (去抖) ==\n");
    chassis_stub_init();
    mission_init();
    mission_record_start();
    for (i = 1; i <= 300; i++)
        mission_update(&g_chassis, true, 0.01f * (float)i, 0.0f, 0.0f, false, DT);
    mission_record_stop();
    mission_replay_start(&g_chassis, false);

    /* 偏出去一大截, 但只 1 拍 */
    tick_n(1, true, 0.5f, 5.0f, 0.0f, false);
    mission_get_status(&st);
    printf("  单拍偏差 %.2f m\n", (double)st.cross_track_m);
    chk("横向偏差被算出来了", st.cross_track_m > ABORT_CROSS_TRACK_M);
    chk_state("单拍超限不中止", st.state, MISSION_REPLAY);

    /* 判据是 ++count >= ABORT_CROSS_TRACK_TICKS, 上面那 1 拍已经让 count=1,
     * 所以再喂 TICKS-2 拍 count 到 TICKS-1, 恰好还差一拍。 */
    tick_n(ABORT_CROSS_TRACK_TICKS - 2, true, 0.5f, 5.0f, 0.0f, false);
    mission_get_status(&st);
    chk_state("差一拍到阈值仍不中止", st.state, MISSION_REPLAY);

    tick_n(1, true, 0.5f, 5.0f, 0.0f, false);
    mission_get_status(&st);
    chk_state("达到阈值后中止", st.state, MISSION_ABORT);
    chk("中止原因 = CROSS_TRACK", st.abort_reason == MISSION_ABORT_CROSS_TRACK);
}

static void test_abort_timeout(void)
{
    mission_status_t st;
    int i;
    long need;

    printf("\n== 阶段5: ABORT — 阶段超时 ==\n");
    chassis_stub_init();
    mission_init();
    mission_record_start();
    for (i = 1; i <= 300; i++)
        mission_update(&g_chassis, true, 0.01f * (float)i, 0.0f, 0.0f, false, DT);
    mission_record_stop();
    mission_replay_start(&g_chassis, false);

    /* 车原地不动 (在路径上, 偏差为 0), 只让时间流逝 */
    need = (long)(ABORT_STAGE_TIMEOUT_S * CONTROL_CTRL_RATE_HZ) + 10;
    for (i = 0; i < need; i++) {
        mission_update(&g_chassis, true, 0.0f, 0.0f, 0.0f, false, DT);
        mission_get_status(&st);
        if (st.state == MISSION_ABORT) break;
    }
    mission_get_status(&st);
    printf("  %.1f s 后中止 (阈值 %.1f s)\n",
           (double)st.stage_time_s, (double)ABORT_STAGE_TIMEOUT_S);
    chk_state("超时后中止", st.state, MISSION_ABORT);
    chk("中止原因 = TIMEOUT", st.abort_reason == MISSION_ABORT_TIMEOUT);
}

static void test_park_flow(void)
{
    mission_status_t st;
    park_config_t cfg;

    printf("\n== 阶段4: 入库编排 ==\n");
    chassis_stub_init();
    mission_init();

    /* 位姿无效时必须拒绝 —— 入库路径是以当前位姿为基准生成的 */
    g_chassis.nav_valid = false;
    chk("位姿无效时拒绝入库", !mission_park_start(&g_chassis, PARK_SIDE_RIGHT_REAR, NULL));
    mission_get_status(&st);
    chk("拒绝时进 ABORT/NAV_INVALID", st.abort_reason == MISSION_ABORT_NAV_INVALID);

    mission_reset(&g_chassis);

    /* 位姿有效 → 两个方向都要能启动 */
    g_chassis.nav_valid = true;
    g_chassis.nav_x = 1.0f; g_chassis.nav_y = 2.0f; g_chassis.nav_theta = 0.3f;

    chk("右后方入库启动", mission_park_start(&g_chassis, PARK_SIDE_RIGHT_REAR, NULL));
    mission_get_status(&st);
    chk_state("进入 PARKING", st.state, MISSION_PARKING);
    chk("记录的方位 = 右后方", st.park_side == PARK_SIDE_RIGHT_REAR);
    chk("入库路径不循环", !g_chassis.path.path.cyclic);
    chk("入库到达半径被收紧",
        fabsf(g_chassis.path.config.goal_tolerance - PARK_GOAL_TOLERANCE_M) < 1e-6f);
    chk("入库航点全为倒车 (速度<0)",
        g_chassis.path.path.points[0].target_speed < 0.0f);

    mission_reset(&g_chassis);
    chk("左后方入库启动", mission_park_start(&g_chassis, PARK_SIDE_LEFT_REAR, NULL));
    mission_get_status(&st);
    chk("记录的方位 = 左后方", st.park_side == PARK_SIDE_LEFT_REAR);

    /* 半径大到装不下 → 必须拒绝, 不能生成半条路径 */
    mission_reset(&g_chassis);
    park_get_default_config(&cfg);
    cfg.turn_radius = 50.0f;      /* 弧长 78m / 步长 0.05 → 远超 128 点 */
    chk("缓冲区装不下时拒绝入库",
        !mission_park_start(&g_chassis, PARK_SIDE_RIGHT_REAR, &cfg));
    mission_get_status(&st);
    chk("拒绝原因 = BUFFER", st.abort_reason == MISSION_ABORT_BUFFER);

    /* 回归: 入库把 goal_tolerance 收紧到 0.025, 之后回放必须恢复成 0.2。
     * 不恢复的话, 入库过一次以后所有回放的航点推进行为都变了。 */
    {
        int i;
        mission_reset(&g_chassis);
        g_chassis.nav_valid = true;
        mission_park_start(&g_chassis, PARK_SIDE_RIGHT_REAR, NULL);
        chk("入库期间到达半径是收紧的",
            fabsf(g_chassis.path.config.goal_tolerance - PARK_GOAL_TOLERANCE_M) < 1e-6f);

        mission_reset(&g_chassis);
        mission_record_start();
        for (i = 1; i <= 300; i++)
            mission_update(&g_chassis, true, 0.01f * (float)i, 0.0f, 0.0f, false, DT);
        mission_record_stop();
        mission_replay_start(&g_chassis, false);
        chk("入库之后回放, 到达半径恢复成巡线值",
            fabsf(g_chassis.path.config.goal_tolerance - PATH_GOAL_TOLERANCE_M) < 1e-6f);
    }
}

static void test_user_abort_and_guards(void)
{
    mission_status_t st;
    int i;

    printf("\n== 阶段5: 主动中止与状态守卫 ==\n");
    chassis_stub_init();
    mission_init();
    mission_record_start();
    for (i = 1; i <= 300; i++)
        mission_update(&g_chassis, true, 0.01f * (float)i, 0.0f, 0.0f, false, DT);

    /* 录制中不允许开回放 */
    chk("录制中拒绝回放", !mission_replay_start(&g_chassis, false));
    /* 录制中不允许再开录制 */
    chk("录制中拒绝重复开录制", !mission_record_start());
    mission_record_stop();

    mission_replay_start(&g_chassis, false);
    /* 跟踪中不允许开录制 (会改写正在被引用的缓冲区) */
    chk("跟踪中拒绝开录制", !mission_record_start());

    mission_abort_now(MISSION_ABORT_USER);
    mission_get_status(&st);
    chk_state("主动中止生效", st.state, MISSION_ABORT);
    chk("中止原因 = USER", st.abort_reason == MISSION_ABORT_USER);
    chk("中止后路径被清空", g_chassis.path.path.count == 0);
}

int main(void)
{
    printf("CONTROL_CTRL_RATE_HZ=%d  RECORD_STEP_M=%.2f  RECORD_MAX_POINTS=%d\n",
           CONTROL_CTRL_RATE_HZ, (double)RECORD_STEP_M, RECORD_MAX_POINTS);
    printf("ABORT: xtrack=%.2fm/%dticks nav=%dticks timeout=%.0fs\n",
           (double)ABORT_CROSS_TRACK_M, ABORT_CROSS_TRACK_TICKS,
           ABORT_NAV_INVALID_TICKS, (double)ABORT_STAGE_TIMEOUT_S);

    test_record();
    test_record_overflow();
    test_replay_and_done();
    test_abort_nav();
    test_abort_estop();
    test_abort_cross_track();
    test_abort_timeout();
    test_park_flow();
    test_user_abort_and_guards();

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
           failures, failures == 1 ? "" : "s");
    return failures != 0;
}
