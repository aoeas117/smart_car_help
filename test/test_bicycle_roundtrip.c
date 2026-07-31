/* Host-side self-consistency test: bicycle_inverse() -> bicycle_forward()
 * must round-trip omega with the SAME sign, and steer angle must agree in
 * sign with the resulting heading change. No vehicle required. */
#include <stdio.h>
#include <math.h>
#include "control_bicycle.h"

static int failures = 0;

static void check(const char* name, float got, float want, float tol)
{
    int ok = fabsf(got - want) <= tol;
    if (!ok) failures++;
    printf("  %-46s got %+8.4f  want %+8.4f  %s\n",
           name, got, want, ok ? "ok" : "*** FAIL ***");
}

static bicycle_config_t cfg(void)
{
    bicycle_config_t c = {0};
    c.wheelbase       = 0.20f;
    c.track_width     = 0.16f;
    c.wheel_radius    = 0.032f;
    c.max_steer_angle = 0.52f;   /* ~30 deg */
    c.max_steer_rate  = 10.0f;
    return c;
}

/* Feed the inverse-kinematics wheel speeds back through forward kinematics
 * for a number of steps and report the resulting odometry. */
static void roundtrip(float v_cmd, float omega_cmd, bicycle_odom_t* out,
                      bicycle_cmd_t* cmd_out)
{
    bicycle_t b;
    bicycle_config_t c = cfg();
    bicycle_cmd_t cmd;
    const float dt = 0.005f;
    int i;

    bicycle_init(&b, &c);
    bicycle_inverse(&b, v_cmd, omega_cmd, &cmd);

    /* first call only latches prev speeds, so run n+1 steps */
    for (i = 0; i < 201; ++i)
        bicycle_forward(&b, cmd.speed_left, cmd.speed_right, cmd.steer_angle, dt);

    bicycle_get_odom(&b, out);
    *cmd_out = cmd;
}

int main(void)
{
    bicycle_odom_t o;
    bicycle_cmd_t  cmd;

    /* ---- 1. Left turn (CCW, omega > 0) ---------------------------------- */
    printf("Left turn: v=1.0, omega=+1.0 (CCW)\n");
    roundtrip(1.0f, 1.0f, &o, &cmd);
    check("right wheel faster than left", cmd.speed_right - cmd.speed_left, 0.16f, 1e-4f);
    check("steer angle positive (rad)", cmd.steer_angle, 0.1974f, 1e-3f);
    check("odom omega round-trips as +1.0", o.omega, 1.0f, 1e-3f);
    check("heading increased (CCW) after 1.0 s", o.theta, 1.0f, 1e-2f);
    check("y > 0 (curved left)", o.y > 0.0f ? 1.0f : -1.0f, 1.0f, 0.0f);

    /* ---- 2. Right turn (CW, omega < 0) --------------------------------- */
    printf("\nRight turn: v=1.0, omega=-1.0 (CW)\n");
    roundtrip(1.0f, -1.0f, &o, &cmd);
    check("left wheel faster than right", cmd.speed_left - cmd.speed_right, 0.16f, 1e-4f);
    check("steer angle negative (rad)", cmd.steer_angle, -0.1974f, 1e-3f);
    check("odom omega round-trips as -1.0", o.omega, -1.0f, 1e-3f);
    check("heading decreased (CW) after 1.0 s", o.theta, -1.0f, 1e-2f);
    check("y < 0 (curved right)", o.y < 0.0f ? 1.0f : -1.0f, 1.0f, 0.0f);

    /* ---- 3. Straight ---------------------------------------------------- */
    printf("\nStraight: v=1.0, omega=0\n");
    roundtrip(1.0f, 0.0f, &o, &cmd);
    check("steer centred", cmd.steer_angle, 0.0f, 1e-6f);
    check("odom omega zero", o.omega, 0.0f, 1e-6f);
    check("x advanced 1.0 m", o.x, 1.0f, 1e-3f);
    check("y unchanged", o.y, 0.0f, 1e-6f);

    /* ---- 4. Reverse while commanding CCW rotation ----------------------- */
    printf("\nReverse: v=-1.0, omega=+1.0 (CCW body rotation)\n");
    roundtrip(-1.0f, 1.0f, &o, &cmd);
    check("counter-steer (negative) when reversing", cmd.steer_angle, -0.1974f, 1e-3f);
    check("odom omega still +1.0", o.omega, 1.0f, 1e-3f);
    check("heading increased (CCW)", o.theta, 1.0f, 1e-2f);

    /* ---- 5. Direct forward-kinematics sign convention ------------------- */
    printf("\nDirect forward(): right wheel faster => CCW\n");
    {
        bicycle_t b; bicycle_config_t c = cfg(); bicycle_odom_t d;
        bicycle_init(&b, &c);
        bicycle_forward(&b, 0.9f, 1.1f, 0.0f, 0.01f);   /* latch */
        bicycle_forward(&b, 0.9f, 1.1f, 0.0f, 0.01f);
        bicycle_get_odom(&b, &d);
        /* omega = (1.1 - 0.9)/0.16 = 1.25 rad/s */
        check("omega = (v_R - v_L)/W = 1.25", d.omega, 1.25f, 1e-3f);
    }

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
           failures, failures == 1 ? "" : "s");
    return failures != 0;
}
