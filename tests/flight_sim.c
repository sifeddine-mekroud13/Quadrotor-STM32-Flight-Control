/*
 * Closed loop test: the firmware's attitude filter, controller and mixer
 * flying a simple quad model. The model is rough (small angles, decoupled
 * axes, first order motors) but good enough to catch sign errors and
 * unstable gains before anything spins on the bench.
 *
 * Run with --csv to dump the trace for plotting.
 */
#include <stdlib.h>
#include <string.h>
#include "check.h"
#include "config.h"
#include "attitude.h"
#include "control.h"
#include "mixer.h"

#define DEG2RAD 0.01745329
#define RAD2DEG 57.29578

/* roughly a 5 inch quad, ~600 g */
#define ARM_M        0.08       /* motor to roll/pitch axis */
#define F_MAX        6.0        /* N per motor at full throttle */
#define K_YAW        0.015      /* N.m of yaw torque per N of thrust */
#define I_RP         0.004      /* kg.m^2 */
#define I_YAW        0.007
#define MOTOR_TAU    0.03       /* s */
#define GYRO_NOISE   0.5        /* deg/s */
#define ACC_NOISE    0.02       /* g */
#define HOVER        0.5

typedef struct {
    double roll, pitch;                     /* deg */
    double rate[3];                         /* deg/s, roll pitch yaw */
    double motor[4];                        /* 0..1, lagged */
} sim_quad_t;

static double noise(double amp)
{
    return amp * (2.0 * rand() / RAND_MAX - 1.0);
}

static imu_data_t sense(const sim_quad_t *q)
{
    imu_data_t imu;
    double r = q->roll * DEG2RAD, p = q->pitch * DEG2RAD;

    imu.acc[0] = (float)(sin(p) + noise(ACC_NOISE));
    imu.acc[1] = (float)(sin(r) * cos(p) + noise(ACC_NOISE));
    imu.acc[2] = (float)(cos(r) * cos(p) + noise(ACC_NOISE));
    /* sensor axes: X forward, Y left, Z up */
    imu.gyro[0] = (float)(q->rate[0] + noise(GYRO_NOISE));
    imu.gyro[1] = (float)(-q->rate[1] + noise(GYRO_NOISE));
    imu.gyro[2] = (float)(-q->rate[2] + noise(GYRO_NOISE));
    return imu;
}

static void step(sim_quad_t *q, const float cmd[4], double dt)
{
    double f[4];

    for (int i = 0; i < 4; i++) {
        q->motor[i] += (cmd[i] - q->motor[i]) * dt / MOTOR_TAU;
        f[i] = q->motor[i] * F_MAX;
    }
    /* M1 FR CCW, M2 RR CW, M3 RL CCW, M4 FL CW */
    double t_roll = ARM_M * ((f[2] + f[3]) - (f[0] + f[1]));
    double t_pitch = ARM_M * ((f[0] + f[3]) - (f[1] + f[2]));
    double t_yaw = K_YAW * ((f[0] + f[2]) - (f[1] + f[3]));

    q->rate[0] += t_roll / I_RP * RAD2DEG * dt;
    q->rate[1] += t_pitch / I_RP * RAD2DEG * dt;
    q->rate[2] += t_yaw / I_YAW * RAD2DEG * dt;
    q->roll += q->rate[0] * dt;
    q->pitch += q->rate[1] * dt;
}

typedef struct {
    double roll_sp, pitch_sp, yaw_rate_sp;
    double start_roll;
    double duration;
} scenario_t;

typedef struct {
    double final_roll, final_pitch, final_yaw_rate;
    double peak_roll, peak_pitch;
    double settle_roll;     /* time to get within 2 deg and stay there */
} result_t;

static result_t fly(const scenario_t *s, FILE *csv)
{
    sim_quad_t q;
    attitude_t att;
    imu_data_t imu;
    setpoint_t sp = {(float)s->roll_sp, (float)s->pitch_sp, (float)s->yaw_rate_sp};
    result_t r = {0};
    float cmd[4];

    memset(&q, 0, sizeof(q));
    q.roll = s->start_roll;
    for (int i = 0; i < 4; i++)
        q.motor[i] = HOVER;

    imu = sense(&q);
    attitude_init(&att, &imu);
    control_init();

    int steps = (int)(s->duration * LOOP_HZ);
    for (int i = 0; i < steps; i++) {
        double t = (double)i / LOOP_HZ;

        imu = sense(&q);
        attitude_update(&att, &imu, LOOP_DT);
        control_out_t out = control_update(&att, &sp, LOOP_DT);
        mixer_mix(HOVER, out.roll, out.pitch, out.yaw, cmd);
        step(&q, cmd, LOOP_DT);

        if (fabs(q.roll) > fabs(r.peak_roll))
            r.peak_roll = q.roll;
        if (fabs(q.pitch) > fabs(r.peak_pitch))
            r.peak_pitch = q.pitch;
        if (fabs(q.roll - s->roll_sp) > 2.0)
            r.settle_roll = t;

        if (csv)
            fprintf(csv, "%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f\n",
                    t, q.roll, att.roll, q.pitch, att.pitch, q.rate[2],
                    cmd[0], cmd[1], cmd[2], cmd[3]);
    }
    r.final_roll = q.roll;
    r.final_pitch = q.pitch;
    r.final_yaw_rate = q.rate[2];
    return r;
}

int main(int argc, char **argv)
{
    FILE *csv = (argc > 1 && strcmp(argv[1], "--csv") == 0) ? stdout : NULL;
    result_t r;

    srand(1);
    if (csv)
        printf("t,roll,roll_est,pitch,pitch_est,yaw_rate,m1,m2,m3,m4\n");

    /* hold level */
    r = fly(&(scenario_t){0, 0, 0, 0, 3.0}, csv);
    if (!csv)
        printf("level hold:       roll %.2f  pitch %.2f\n", r.final_roll, r.final_pitch);
    CHECK_NEAR(r.final_roll, 0.0, 1.0);
    CHECK_NEAR(r.final_pitch, 0.0, 1.0);

    /* roll step to 20 deg */
    r = fly(&(scenario_t){20, 0, 0, 0, 3.0}, csv);
    if (!csv)
        printf("roll step 20:     final %.2f  peak %.2f  settled in %.2f s\n",
               r.final_roll, r.peak_roll, r.settle_roll);
    CHECK_NEAR(r.final_roll, 20.0, 1.0);
    CHECK(r.peak_roll < 23.0);
    CHECK(r.settle_roll < 1.5);

    /* pitch step to -15 deg (nose down) */
    r = fly(&(scenario_t){0, -15, 0, 0, 3.0}, csv);
    if (!csv)
        printf("pitch step -15:   final %.2f  peak %.2f\n", r.final_pitch, r.peak_pitch);
    CHECK_NEAR(r.final_pitch, -15.0, 1.0);
    CHECK(r.peak_pitch > -18.0);

    /* recover from being knocked to 25 deg */
    r = fly(&(scenario_t){0, 0, 0, 25, 3.0}, csv);
    if (!csv)
        printf("recover from 25:  final %.2f\n", r.final_roll);
    CHECK_NEAR(r.final_roll, 0.0, 1.0);

    /* yaw at 90 deg/s */
    r = fly(&(scenario_t){0, 0, 90, 0, 3.0}, csv);
    if (!csv)
        printf("yaw rate 90:      final %.1f deg/s\n", r.final_yaw_rate);
    CHECK_NEAR(r.final_yaw_rate, 90.0, 9.0);
    CHECK_NEAR(r.final_roll, 0.0, 1.0);

    if (csv)
        return 0;
    return check_summary("flight sim");
}
