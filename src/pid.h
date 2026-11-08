#ifndef PID_H
#define PID_H

typedef struct {
    float kp, ki, kd;
    float i_limit, out_limit;
    float integral;
    float prev_meas;
} pid_ctrl_t;

void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd,
              float i_limit, float out_limit);
void pid_reset(pid_ctrl_t *pid);
float pid_update(pid_ctrl_t *pid, float setpoint, float meas, float dt);

#endif
