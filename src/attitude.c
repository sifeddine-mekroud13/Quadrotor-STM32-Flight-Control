/*
 * Complementary filter for roll and pitch.
 * The MPU6050 is mounted with its X arrow pointing forward and Y to the left,
 * chip facing up. Gyro Y and Z are flipped to get nose up / nose right positive.
 */
#include <math.h>
#include "config.h"
#include "attitude.h"

#define RAD2DEG 57.29578f

static void acc_angles(const imu_data_t *imu, float *roll, float *pitch)
{
    float ax = imu->acc[0], ay = imu->acc[1], az = imu->acc[2];

    *roll = atan2f(ay, az) * RAD2DEG;
    *pitch = atan2f(ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
}

void attitude_init(attitude_t *att, const imu_data_t *imu)
{
    acc_angles(imu, &att->roll, &att->pitch);
    att->roll_rate = att->pitch_rate = att->yaw_rate = 0.0f;
}

void attitude_update(attitude_t *att, const imu_data_t *imu, float dt)
{
    float acc_roll, acc_pitch;
    float ax = imu->acc[0], ay = imu->acc[1], az = imu->acc[2];
    float g = sqrtf(ax * ax + ay * ay + az * az);

    att->roll_rate = imu->gyro[0];
    att->pitch_rate = -imu->gyro[1];
    att->yaw_rate = -imu->gyro[2];

    att->roll += att->roll_rate * dt;
    att->pitch += att->pitch_rate * dt;

    /* only trust the accelerometer when it is close to 1 g */
    if (g > 0.85f && g < 1.15f) {
        acc_angles(imu, &acc_roll, &acc_pitch);
        att->roll = COMP_ALPHA * att->roll + (1.0f - COMP_ALPHA) * acc_roll;
        att->pitch = COMP_ALPHA * att->pitch + (1.0f - COMP_ALPHA) * acc_pitch;
    }
}
