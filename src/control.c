/* Angle mode: P on the angle error gives a target rate, then a PID per axis on rate. */
#include "config.h"
#include "pid.h"
#include "control.h"

static pid_ctrl_t pid_roll, pid_pitch, pid_yaw;

static float limit(float x, float lim)
{
    if (x > lim)
        return lim;
    if (x < -lim)
        return -lim;
    return x;
}

void control_init(void)
{
    pid_init(&pid_roll, RATE_RP_P, RATE_RP_I, RATE_RP_D, PID_I_LIMIT, PID_OUT_LIMIT);
    pid_init(&pid_pitch, RATE_RP_P, RATE_RP_I, RATE_RP_D, PID_I_LIMIT, PID_OUT_LIMIT);
    pid_init(&pid_yaw, RATE_YAW_P, RATE_YAW_I, RATE_YAW_D, PID_I_LIMIT, PID_OUT_LIMIT);
}

void control_reset(void)
{
    pid_reset(&pid_roll);
    pid_reset(&pid_pitch);
    pid_reset(&pid_yaw);
}

control_out_t control_update(const attitude_t *att, const setpoint_t *sp, float dt)
{
    control_out_t out;
    float roll_rate_sp = limit(ANGLE_P * (sp->roll - att->roll), MAX_RATE_DPS);
    float pitch_rate_sp = limit(ANGLE_P * (sp->pitch - att->pitch), MAX_RATE_DPS);

    out.roll = pid_update(&pid_roll, roll_rate_sp, att->roll_rate, dt);
    out.pitch = pid_update(&pid_pitch, pitch_rate_sp, att->pitch_rate, dt);
    out.yaw = pid_update(&pid_yaw, sp->yaw_rate, att->yaw_rate, dt);
    return out;
}
