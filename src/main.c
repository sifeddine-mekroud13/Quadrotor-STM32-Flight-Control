#include "board.h"
#include "config.h"
#include "mpu6050.h"
#include "attitude.h"
#include "control.h"
#include "rc.h"
#include "motors.h"

#define IMU_MAX_ERRORS  10

static void error_loop(void)
{
    motors_stop();
    for (;;) {
        led_toggle();
        delay_ms(100);
    }
}

int main(void)
{
    imu_data_t imu;
    attitude_t att;
    setpoint_t sp;
    control_out_t out;
    int armed = 0;
    int arm_switch_seen_low = 0;
    int imu_errors = 0;
    uint32_t next, led_ms = 0;

    board_init();
    motors_init();      /* ESCs see 1000 us from the start */
    rc_init();

    if (mpu6050_init())
        error_loop();

    led_set(1);
    mpu6050_calibrate_gyro();
    if (mpu6050_read(&imu))
        error_loop();
    attitude_init(&att, &imu);
    control_init();
    led_set(0);

    next = millis();
    for (;;) {
        /* fixed rate loop driven by the 1 ms tick */
        while ((int32_t)(millis() - next) < 0)
            ;
        next += 1000 / LOOP_HZ;

        if (mpu6050_read(&imu) == 0) {
            imu_errors = 0;
            attitude_update(&att, &imu, LOOP_DT);
        } else {
            imu_errors++;
        }

        int link = rc_ok();
        int arm_sw = rc_get(CH_ARM) > ARM_THRESHOLD;

        if (!arm_sw)
            arm_switch_seen_low = 1;

        if (!link || !arm_sw || imu_errors > IMU_MAX_ERRORS) {
            armed = 0;
        } else if (!armed && arm_switch_seen_low &&
                   rc_get(CH_THROTTLE) < THROTTLE_ARM_MAX) {
            armed = 1;
            control_reset();
        }

        if (!armed) {
            motors_stop();
            /* slow blink with radio, fast blink without */
            if (millis() - led_ms > (link ? 500u : 100u)) {
                led_toggle();
                led_ms = millis();
            }
            continue;
        }
        led_set(1);

        float throttle = rc_throttle();

        /* on the ground: idle and don't let the integrators wind up */
        if (throttle < 0.05f) {
            control_reset();
            motors_mix(0.0f, 0.0f, 0.0f, 0.0f);
            continue;
        }

        sp.roll = rc_stick(CH_ROLL) * MAX_ANGLE_DEG;
        sp.pitch = -rc_stick(CH_PITCH) * MAX_ANGLE_DEG;    /* stick forward = nose down */
        sp.yaw_rate = rc_stick(CH_YAW) * MAX_YAW_RATE_DPS;

        out = control_update(&att, &sp, LOOP_DT);
        motors_mix(throttle, out.roll, out.pitch, out.yaw);
    }
}
