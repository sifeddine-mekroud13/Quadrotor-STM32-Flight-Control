#ifndef ATTITUDE_H
#define ATTITUDE_H

#include "mpu6050.h"

/*
 * Body frame: roll + = right side down, pitch + = nose up, yaw + = nose right.
 * Angles in deg, rates in deg/s.
 */
typedef struct {
    float roll, pitch;
    float roll_rate, pitch_rate, yaw_rate;
} attitude_t;

void attitude_init(attitude_t *att, const imu_data_t *imu);
void attitude_update(attitude_t *att, const imu_data_t *imu, float dt);

#endif
