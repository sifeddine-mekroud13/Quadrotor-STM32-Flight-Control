#ifndef CONTROL_H
#define CONTROL_H

#include "attitude.h"

typedef struct {
    float roll;         /* deg */
    float pitch;        /* deg */
    float yaw_rate;     /* deg/s */
} setpoint_t;

typedef struct {
    float roll, pitch, yaw;     /* throttle units, goes to the mixer */
} control_out_t;

void control_init(void);
void control_reset(void);
control_out_t control_update(const attitude_t *att, const setpoint_t *sp, float dt);

#endif
