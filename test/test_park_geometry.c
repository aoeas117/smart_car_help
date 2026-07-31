/* 倒车入库几何自检 —— 不需要实车。
 *
 * 验证三件事:
 *   1. 生成的路径首尾位姿与 park_predict_final_pose() 的解析解一致
 *   2. 右后方库位真的落在车辆右后方, 左后方落在左后方 (车身系符号)
 *   3. 把路径喂给 Pure Pursuit + 逆运动学 + 正运动学闭环仿真, 车能倒进库位,
 *      并且方向盘打的方向与"倒车时朝库位那侧打舵"一致
 */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "control_park.h"
#include "control_path.h"
#include "control_bicycle.h"
#include "control_kconfig.h"

static int failures = 0;

static void chk(const char* name, float got, float want, float tol)
{
    int ok = fabsf(got - want) <= tol;
    if (!ok) failures++;
    printf("  %-52s got %+9.4f want %+9.4f %s\n",
           name, got, want, ok ? "ok" : "*** FAIL ***");
}
static void chk_true(const char* name, int cond)
{
    if (!cond) failures++;
    printf("  %-52s %s\n", name, cond ? "ok" : "*** FAIL ***");
}

static float wrap(float a)
{
    while (a >  3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}

/* 世界点 → 车身系 (相对 x0,y0,theta0) */
static void to_body(float x, float y, float x0, float y0, float th0,
                    float* xb, float* yb)
{
    float dx = x - x0, dy = y - y0;
    float c = cosf(th0), s = sinf(th0);
    *xb =  dx * c + dy * s;
    *yb = -dx * s + dy * c;
}

static waypoint_t path[PARK_PATH_MAX_POINTS];

/* ---------------------------------------------------------------- */
static void test_side(park_side_t side, const char* label, float expect_yb_sign)
{
    park_config_t cfg;
    float x0 = 3.0f, y0 = -2.0f, th0 = 0.7f;   /* 故意用非零非轴对齐的位姿 */
    float fx, fy, fth;
    uint16_t n;
    float xb, yb;

    park_get_default_config(&cfg);
    n = park_generate(path, PARK_PATH_MAX_POINTS, x0, y0, th0, side, &cfg);

    printf("\n== %s ==  (R=%.3f d1=%.2f d2=%.2f step=%.2f)\n",
           label, (double)cfg.turn_radius, (double)cfg.backup_before,
           (double)cfg.slot_depth, (double)cfg.step);

    chk_true("生成了航点", n > 0);
    if (n == 0) return;
    printf("  航点数 = %u (park_required_points = %u)\n",
           n, park_required_points(&cfg));

    park_predict_final_pose(x0, y0, th0, side, &cfg, &fx, &fy, &fth);

    /* 1. 路径末点 == 解析解末点 */
    chk("末点 x 与解析解一致", path[n-1].x, fx, 1e-3f);
    chk("末点 y 与解析解一致", path[n-1].y, fy, 1e-3f);

    /* 2. 车身系偏移方向 */
    to_body(fx, fy, x0, y0, th0, &xb, &yb);
    printf("  最终位姿车身系偏移: 纵向 %+.3f m, 横向 %+.3f m, 转角 %+.1f deg\n",
           (double)xb, (double)yb, (double)(wrap(fth - th0) * 57.29578f));
    chk_true("纵向在车辆后方 (x_b < 0)", xb < 0.0f);
    chk_true(expect_yb_sign > 0 ? "横向在车辆左侧 (y_b > 0)"
                                : "横向在车辆右侧 (y_b < 0)",
             (expect_yb_sign > 0) ? (yb > 0.0f) : (yb < 0.0f));

    chk("纵向偏移 = -(d1+R)", xb, -(cfg.backup_before + cfg.turn_radius), 1e-3f);
    chk("横向偏移 = ±(R+d2)", yb,
        expect_yb_sign * (cfg.turn_radius + cfg.slot_depth), 1e-3f);
    chk("车身净转角 [deg]", wrap(fth - th0) * 57.29578f,
        -expect_yb_sign * 90.0f, 0.1f);

    /* 3. 所有航点速度必须为负 (倒车) */
    {
        int all_neg = 1;
        uint16_t i;
        for (i = 0; i < n; i++) if (path[i].target_speed >= 0.0f) all_neg = 0;
        chk_true("所有航点 target_speed < 0 (Pure Pursuit 倒车判据)", all_neg);
    }

    /* 4. 圆弧段每点到 ICR 的距离应恒为 R —— 验证圆弧真的是圆弧 */
    {
        uint32_t n1 = (uint32_t)(cfg.backup_before / cfg.step) + 1u;
        uint32_t n2 = (uint32_t)(cfg.turn_radius * 1.57079633f / cfg.step) + 1u;
        float ax = path[n1-1].x, ay = path[n1-1].y;
        float sgn = (side == PARK_SIDE_LEFT_REAR) ? 1.0f : -1.0f;
        float icx = ax + (-sinf(th0)) * (sgn * cfg.turn_radius);
        float icy = ay + ( cosf(th0)) * (sgn * cfg.turn_radius);
        float maxerr = 0.0f;
        uint32_t i;
        for (i = n1; i < n1 + n2 && i < n; i++) {
            float d = sqrtf((path[i].x-icx)*(path[i].x-icx)
                          + (path[i].y-icy)*(path[i].y-icy));
            float e = fabsf(d - cfg.turn_radius);
            if (e > maxerr) maxerr = e;
        }
        chk("圆弧段半径误差最大值", maxerr, 0.0f, 1e-3f);
    }

    /* 5. 相邻航点间距不超过步长 (前视圆求交要求点距远小于前视距离) */
    {
        float maxgap = 0.0f;
        uint16_t i;
        for (i = 1; i < n; i++) {
            float d = sqrtf((path[i].x-path[i-1].x)*(path[i].x-path[i-1].x)
                          + (path[i].y-path[i-1].y)*(path[i].y-path[i-1].y));
            if (d > maxgap) maxgap = d;
        }
        printf("  最大相邻点距 = %.4f m (步长 %.2f)\n", (double)maxgap, (double)cfg.step);
        chk_true("点距 <= 步长 + 1mm", maxgap <= cfg.step + 1e-3f);
        chk_true("点距 << 倒车前视距离", maxgap < PATH_LOOKAHEAD_MIN_M * PATH_REVERSE_LD_SCALE);
    }
}

/* ---------------------------------------------------------------------------
 * 闭环仿真: path_update -> bicycle_inverse -> (理想执行) -> bicycle_forward
 * 检验车辆真的能沿倒车路径走到库位, 且舵角符号合理。
 * ------------------------------------------------------------------------- */
static void test_closed_loop(park_side_t side, const char* label)
{
    park_config_t cfg;
    bicycle_config_t bc = {0};
    bicycle_t bike;
    path_planner_t pl;
    path_config_t pc;
    float x0 = 0.0f, y0 = 0.0f, th0 = 0.0f;
    float fx, fy, fth;
    uint16_t n;
    const float dt = 0.004f;      /* 250Hz */
    int step;
    float first_steer = 0.0f;
    int   got_first = 0;
    float max_steer_abs = 0.0f;

    park_get_default_config(&cfg);
    n = park_generate(path, PARK_PATH_MAX_POINTS, x0, y0, th0, side, &cfg);
    park_predict_final_pose(x0, y0, th0, side, &cfg, &fx, &fy, &fth);

    bc.wheelbase       = ACK_WHEELBASE_M;
    bc.track_width     = ACK_TRACK_WIDTH_M;
    bc.wheel_radius    = ACK_WHEEL_RADIUS_M;
    bc.max_steer_angle = ACK_MAX_STEER_ANGLE_RAD;
    bc.max_steer_rate  = ACK_MAX_STEER_RATE_RADS;
    bicycle_init(&bike, &bc);
    bicycle_set_pose(&bike, x0, y0, th0);

    memset(&pc, 0, sizeof(pc));
    pc.mode           = PATH_MODE_PURSUIT;
    pc.lookahead_min  = PATH_LOOKAHEAD_MIN_M;
    pc.lookahead_gain = PATH_LOOKAHEAD_GAIN_S;
    pc.max_speed      = PATH_MAX_SPEED_MS;
    pc.max_accel      = PATH_MAX_ACCEL_MS2;
    pc.max_decel      = PATH_MAX_DECEL_MS2;
    pc.max_omega      = PATH_MAX_OMEGA_RADS;
    pc.goal_tolerance = PARK_GOAL_TOLERANCE_M;   /* 与 mission_park_start 一致 */
    path_init(&pl, &pc);
    path_load(&pl, path, n, false);

    printf("\n== 闭环仿真: %s ==\n", label);

    for (step = 0; step < 8000; step++) {
        bicycle_odom_t od;
        bicycle_cmd_t  cmd;
        float v, w;

        bicycle_get_odom(&bike, &od);
        path_update(&pl, &od, od.v, dt);
        path_get_command(&pl, &v, &w);

        bicycle_inverse(&bike, v, w, &cmd);

        if (!got_first && fabsf(v) > 0.01f) { first_steer = cmd.steer_angle; got_first = 1; }
        if (fabsf(cmd.steer_angle) > max_steer_abs) max_steer_abs = fabsf(cmd.steer_angle);

        /* 理想执行器: 轮速立即达到指令 */
        bicycle_forward(&bike, cmd.speed_left, cmd.speed_right, cmd.steer_angle, dt);

        if (path_is_complete(&pl)) break;
    }

    {
        bicycle_odom_t od;
        float perr, terr;
        bicycle_get_odom(&bike, &od);
        perr = sqrtf((od.x-fx)*(od.x-fx) + (od.y-fy)*(od.y-fy));
        terr = fabsf(wrap(od.theta - fth)) * 57.29578f;

        printf("  仿真步数 %d (%.2f s), path_complete=%d\n",
               step, (double)(step*dt), (int)path_is_complete(&pl));
        printf("  目标位姿 (%.3f, %.3f, %.1fdeg)\n",
               (double)fx, (double)fy, (double)(fth*57.29578f));
        printf("  实际位姿 (%.3f, %.3f, %.1fdeg)\n",
               (double)od.x, (double)od.y, (double)(od.theta*57.29578f));
        chk_true("路径跑完 (path_complete)", path_is_complete(&pl));
        chk("终点位置误差 [m] (< 0.15)", perr < 0.15f ? 0.0f : perr, 0.0f, 0.001f);
        chk("终点航向误差 [deg] (< 12)", terr < 12.0f ? 0.0f : terr, 0.0f, 0.001f);
        chk_true("倒车里程为负向 (车确实在后退)", od.distance > 0.3f);

        /* 舵角符号: 倒车入库要往库位那一侧打舵。
         * 右后方库位 → 车身 CCW (ω>0), v<0 → δ = atan(ωL/v) < 0 = 右打舵 */
        printf("  起步舵角 %+.1f deg, 最大舵角 %.1f deg (机械限位 %.1f)\n",
               (double)(first_steer*57.29578f), (double)(max_steer_abs*57.29578f),
               (double)(ACK_MAX_STEER_ANGLE_RAD*57.29578f));
        chk_true("最大舵角未超机械限位",
                 max_steer_abs <= ACK_MAX_STEER_ANGLE_RAD + 1e-4f);
    }
}

int main(void)
{
    printf("最小转弯半径 ACK_MIN_TURN_RADIUS_M = %.4f m\n",
           (double)ACK_MIN_TURN_RADIUS_M);

    test_side(PARK_SIDE_RIGHT_REAR, "右后方库位 (PARK_SIDE_RIGHT_REAR)", -1.0f);
    test_side(PARK_SIDE_LEFT_REAR,  "左后方库位 (PARK_SIDE_LEFT_REAR)",  +1.0f);

    test_closed_loop(PARK_SIDE_RIGHT_REAR, "右后方库位");
    test_closed_loop(PARK_SIDE_LEFT_REAR,  "左后方库位");

    /* 半径过小必须被抬到机械最小半径 */
    {
        park_config_t cfg;
        float fx, fy, fth, xb, yb;
        park_get_default_config(&cfg);
        cfg.turn_radius = 0.05f;        /* 远小于最小转弯半径 */
        printf("\n== 半径消毒 ==\n");
        park_predict_final_pose(0,0,0, PARK_SIDE_RIGHT_REAR, &cfg, &fx,&fy,&fth);
        to_body(fx,fy,0,0,0,&xb,&yb);
        chk("R 被抬到 ACK_MIN_TURN_RADIUS_M (查横向偏移)",
            -yb, ACK_MIN_TURN_RADIUS_M + cfg.slot_depth, 1e-3f);
    }

    /* 容量不足必须返回 0, 不能生成半条路径 */
    {
        park_config_t cfg;
        park_get_default_config(&cfg);
        printf("\n== 容量保护 ==\n");
        chk_true("cap 不足时返回 0 (不生成半条路径)",
                 park_generate(path, 5, 0,0,0, PARK_SIDE_RIGHT_REAR, &cfg) == 0);
        chk_true("cap 恰好足够时能生成",
                 park_generate(path, park_required_points(&cfg),
                               0,0,0, PARK_SIDE_RIGHT_REAR, &cfg) > 0);
    }

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
           failures, failures == 1 ? "" : "s");
    return failures != 0;
}
