/* Host side tests for the parts of the firmware that don't touch hardware. */
#include <string.h>
#include "check.h"
#include "config.h"
#include "pid.h"
#include "mixer.h"
#include "ppm.h"
#include "attitude.h"

#define DEG2RAD 0.01745329f

static void test_pid(void)
{
    pid_ctrl_t p;

    /* P only */
    pid_init(&p, 2.0f, 0.0f, 0.0f, 1.0f, 10.0f);
    CHECK_NEAR(pid_update(&p, 1.0f, 0.0f, 0.01f), 2.0f, 1e-6);

    /* output limit */
    pid_init(&p, 100.0f, 0.0f, 0.0f, 1.0f, 0.5f);
    CHECK_NEAR(pid_update(&p, 1.0f, 0.0f, 0.01f), 0.5f, 1e-6);
    CHECK_NEAR(pid_update(&p, -1.0f, 0.0f, 0.01f), -0.5f, 1e-6);

    /* integral builds up and stays inside its limit */
    pid_init(&p, 0.0f, 1.0f, 0.0f, 0.2f, 10.0f);
    CHECK_NEAR(pid_update(&p, 1.0f, 0.0f, 0.1f), 0.1f, 1e-6);
    for (int i = 0; i < 100; i++)
        pid_update(&p, 1.0f, 0.0f, 0.1f);
    CHECK_NEAR(p.integral, 0.2f, 1e-6);

    pid_reset(&p);
    CHECK_NEAR(p.integral, 0.0f, 1e-9);

    /* D acts on the measurement only, a setpoint step gives no kick */
    pid_init(&p, 0.0f, 0.0f, 1.0f, 1.0f, 10.0f);
    pid_update(&p, 0.0f, 0.0f, 0.01f);
    CHECK_NEAR(pid_update(&p, 100.0f, 0.0f, 0.01f), 0.0f, 1e-6);
    CHECK(pid_update(&p, 0.0f, 0.5f, 0.01f) < 0.0f);
}

static void test_mixer(void)
{
    float m[4];

    /* pure throttle: all equal */
    mixer_mix(0.5f, 0, 0, 0, m);
    for (int i = 0; i < 4; i++)
        CHECK_NEAR(m[i], 0.5f, 1e-6);

    /* roll right: left motors (M3, M4) up, right motors (M1, M2) down */
    mixer_mix(0.5f, 0.1f, 0, 0, m);
    CHECK(m[2] > 0.5f && m[3] > 0.5f);
    CHECK(m[0] < 0.5f && m[1] < 0.5f);

    /* nose up: front motors (M1, M4) up */
    mixer_mix(0.5f, 0, 0.1f, 0, m);
    CHECK(m[0] > 0.5f && m[3] > 0.5f);
    CHECK(m[1] < 0.5f && m[2] < 0.5f);

    /* yaw right: CCW motors (M1, M3) up */
    mixer_mix(0.5f, 0, 0, 0.1f, m);
    CHECK(m[0] > 0.5f && m[2] > 0.5f);
    CHECK(m[1] < 0.5f && m[3] < 0.5f);

    /* full throttle with a roll command: throttle gives way, roll is kept */
    mixer_mix(1.0f, 0.2f, 0, 0, m);
    CHECK_NEAR(m[3], 1.0f, 1e-6);
    CHECK_NEAR(m[3] - m[0], 0.4f, 1e-6);

    /* outputs always in range */
    mixer_mix(0.0f, -0.4f, 0.4f, 0.4f, m);
    for (int i = 0; i < 4; i++)
        CHECK(m[i] >= 0.0f && m[i] <= 1.0f);
}

static int feed_frame(ppm_decoder_t *d, const uint16_t *ch, int n, uint16_t out[RC_CHANNELS])
{
    int got = 0;

    for (int i = 0; i < n; i++)
        got |= ppm_feed(d, ch[i], out);
    got |= ppm_feed(d, 8000, out);  /* sync gap ends the frame */
    return got;
}

static void test_ppm(void)
{
    ppm_decoder_t d;
    uint16_t out[RC_CHANNELS];
    const uint16_t frame[8] = {1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800};

    ppm_reset(&d);
    memset(out, 0, sizeof(out));

    /* nothing until the first sync gap */
    CHECK(feed_frame(&d, frame, 8, out) == 0);

    CHECK(feed_frame(&d, frame, 8, out) == 1);
    for (int i = 0; i < 8; i++)
        CHECK(out[i] == frame[i]);

    /* a glitch in the middle drops the whole frame and keeps the old values */
    const uint16_t bad[8] = {1000, 1000, 300, 1000, 1000, 1000, 1000, 1000};
    CHECK(feed_frame(&d, bad, 8, out) == 0);
    CHECK(out[0] == 1100);

    /* and it recovers on the next good frame */
    CHECK(feed_frame(&d, frame, 8, out) == 1);

    /* too few channels is not a valid frame */
    CHECK(feed_frame(&d, frame, 4, out) == 0);

    /* receivers with more channels than we use still work */
    const uint16_t twelve[12] = {1500, 1500, 1000, 1500, 2000, 1500,
                                 1500, 1500, 1500, 1500, 1500, 1500};
    CHECK(feed_frame(&d, twelve, 12, out) == 1);
    CHECK(out[CH_ARM] == 2000);
}

static imu_data_t imu_at(float roll_deg, float pitch_deg)
{
    imu_data_t imu;
    float r = roll_deg * DEG2RAD, p = pitch_deg * DEG2RAD;

    imu.acc[0] = sinf(p);
    imu.acc[1] = sinf(r) * cosf(p);
    imu.acc[2] = cosf(r) * cosf(p);
    imu.gyro[0] = imu.gyro[1] = imu.gyro[2] = 0.0f;
    return imu;
}

static void test_attitude(void)
{
    attitude_t att;
    imu_data_t imu;

    /* angles straight from the accelerometer */
    imu = imu_at(20.0f, -10.0f);
    attitude_init(&att, &imu);
    CHECK_NEAR(att.roll, 20.0f, 0.01);
    CHECK_NEAR(att.pitch, -10.0f, 0.01);

    /* gyro sign convention: right side down, nose up, nose right are positive */
    imu = imu_at(0, 0);
    attitude_init(&att, &imu);
    imu.gyro[0] = 10.0f;
    imu.gyro[1] = -20.0f;
    imu.gyro[2] = -30.0f;
    attitude_update(&att, &imu, LOOP_DT);
    CHECK_NEAR(att.roll_rate, 10.0f, 1e-6);
    CHECK_NEAR(att.pitch_rate, 20.0f, 1e-6);
    CHECK_NEAR(att.yaw_rate, 30.0f, 1e-6);

    /* starting from a wrong estimate it converges to the accelerometer */
    imu = imu_at(0, 0);
    attitude_init(&att, &imu);
    imu = imu_at(15.0f, 5.0f);
    for (int i = 0; i < 3 * LOOP_HZ; i++)
        attitude_update(&att, &imu, LOOP_DT);
    CHECK_NEAR(att.roll, 15.0f, 0.1);
    CHECK_NEAR(att.pitch, 5.0f, 0.1);

    /* accelerometer is ignored under strong acceleration */
    imu = imu_at(0, 0);
    attitude_init(&att, &imu);
    imu.acc[0] = 1.0f;
    imu.acc[2] = 1.0f;    /* ~1.4 g */
    for (int i = 0; i < LOOP_HZ; i++)
        attitude_update(&att, &imu, LOOP_DT);
    CHECK_NEAR(att.pitch, 0.0f, 1e-6);
}

int main(void)
{
    test_pid();
    test_mixer();
    test_ppm();
    test_attitude();
    return check_summary("unit tests");
}
