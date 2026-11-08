#include "pid.h"

static float clamp(float x, float lim)
{
    if (x > lim)
        return lim;
    if (x < -lim)
        return -lim;
    return x;
}

void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd,
              float i_limit, float out_limit)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->i_limit = i_limit;
    pid->out_limit = out_limit;
    pid_reset(pid);
}

void pid_reset(pid_ctrl_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_meas = 0.0f;
}

/* D acts on the measurement so setpoint steps don't kick the output */
float pid_update(pid_ctrl_t *pid, float setpoint, float meas, float dt)
{
    float err = setpoint - meas;
    float d;

    pid->integral = clamp(pid->integral + pid->ki * err * dt, pid->i_limit);
    d = -pid->kd * (meas - pid->prev_meas) / dt;
    pid->prev_meas = meas;

    return clamp(pid->kp * err + pid->integral + d, pid->out_limit);
}
