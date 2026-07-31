/* 只为主机测试提供 control_mission.c 用到的两个底盘 API 的最小实现。
 * 语义与真实实现保持一致 (见 control_chassis.c)。 */
#include "control_chassis.h"

void chassis_set_velocity(chassis_t* ch, float v_ms, float omega_rads)
{
    if (!ch) return;
    ch->cmd_v = v_ms;
    ch->cmd_omega = omega_rads;
}

bool chassis_load_path(chassis_t* ch, const waypoint_t* points,
                       uint16_t count, bool cyclic)
{
    if (!ch) return false;
    return path_load(&ch->path, points, count, cyclic);
}
