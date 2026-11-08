#ifndef CONFIG_H
#define CONFIG_H

/* Control loop */
#define LOOP_HZ             500
#define LOOP_DT             (1.0f / LOOP_HZ)

/* RC (PPM), channel numbers are zero based */
#define RC_CHANNELS         8
#define CH_ROLL             0
#define CH_PITCH            1
#define CH_THROTTLE         2
#define CH_YAW              3
#define CH_ARM              4
#define RC_MIN              1000
#define RC_MID              1500
#define RC_MAX              2000
#define RC_DEADBAND         10
#define RC_TIMEOUT_MS       100
#define ARM_THRESHOLD       1700    /* arm switch above this = armed */
#define THROTTLE_ARM_MAX    1050    /* throttle must be below this to arm */

/* Flight limits */
#define MAX_ANGLE_DEG       30.0f
#define MAX_RATE_DPS        200.0f
#define MAX_YAW_RATE_DPS    180.0f

/* Motor output (us) */
#define MOTOR_STOP          1000
#define MOTOR_IDLE          1080
#define MOTOR_MAX           2000

/* Attitude filter */
#define COMP_ALPHA          0.995f  /* gyro weight, ~0.4 s time constant at 500 Hz */

/*
 * Gains. PID outputs are in throttle units (0..1), rate errors in deg/s.
 * These are conservative starting values, tune with props off first,
 * then tethered.
 */
#define ANGLE_P             4.0f

#define RATE_RP_P           0.0012f
#define RATE_RP_I           0.0020f
#define RATE_RP_D           0.00002f

#define RATE_YAW_P          0.0030f
#define RATE_YAW_I          0.0020f
#define RATE_YAW_D          0.0f

#define PID_I_LIMIT         0.15f
#define PID_OUT_LIMIT       0.40f

#endif
