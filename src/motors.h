#ifndef MOTORS_H
#define MOTORS_H

void motors_init(void);
void motors_stop(void);
void motors_mix(float throttle, float roll, float pitch, float yaw);

#endif
