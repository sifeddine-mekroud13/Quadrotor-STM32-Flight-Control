#include <stdint.h>
#include "board.h"
#include "i2c.h"
#include "mpu6050.h"

#define MPU_ADDR        0x68
#define REG_SMPLRT_DIV  0x19
#define REG_CONFIG      0x1A
#define REG_GYRO_CFG    0x1B
#define REG_ACCEL_CFG   0x1C
#define REG_ACCEL_OUT   0x3B
#define REG_PWR_MGMT_1  0x6B
#define REG_WHO_AM_I    0x75

#define ACC_LSB_PER_G     4096.0f   /* +-8 g */
#define GYRO_LSB_PER_DPS  16.4f     /* +-2000 deg/s */

static float gyro_bias[3];

int mpu6050_init(void)
{
    uint8_t id;

    i2c_init();
    delay_ms(100);

    if (i2c_read_regs(MPU_ADDR, REG_WHO_AM_I, &id, 1))
        return -1;
    (void)id;   /* clones report different ids, so don't check it */

    if (i2c_write_reg(MPU_ADDR, REG_PWR_MGMT_1, 0x80))   /* reset */
        return -1;
    delay_ms(100);

    if (i2c_write_reg(MPU_ADDR, REG_PWR_MGMT_1, 0x01) ||  /* wake, gyro X clock */
        i2c_write_reg(MPU_ADDR, REG_SMPLRT_DIV, 0x00) ||
        i2c_write_reg(MPU_ADDR, REG_CONFIG, 0x03) ||      /* DLPF ~44 Hz */
        i2c_write_reg(MPU_ADDR, REG_GYRO_CFG, 0x18) ||
        i2c_write_reg(MPU_ADDR, REG_ACCEL_CFG, 0x10))
        return -1;

    delay_ms(50);
    return 0;
}

static int read_raw(int16_t raw[7])
{
    uint8_t b[14];

    if (i2c_read_regs(MPU_ADDR, REG_ACCEL_OUT, b, 14))
        return -1;
    for (int i = 0; i < 7; i++)
        raw[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    return 0;
}

/* Keep the board still while this runs (about 1 s). */
void mpu6050_calibrate_gyro(void)
{
    int32_t sum[3] = {0, 0, 0};
    int16_t raw[7];
    int n = 0;

    for (int i = 0; i < 1000; i++) {
        if (read_raw(raw) == 0) {
            sum[0] += raw[4];
            sum[1] += raw[5];
            sum[2] += raw[6];
            n++;
        }
        delay_ms(1);
    }
    if (n == 0)
        return;
    for (int i = 0; i < 3; i++)
        gyro_bias[i] = (float)sum[i] / n / GYRO_LSB_PER_DPS;
}

int mpu6050_read(imu_data_t *d)
{
    int16_t raw[7];

    if (read_raw(raw))
        return -1;
    for (int i = 0; i < 3; i++) {
        d->acc[i] = raw[i] / ACC_LSB_PER_G;
        d->gyro[i] = raw[4 + i] / GYRO_LSB_PER_DPS - gyro_bias[i];
    }
    return 0;
}
