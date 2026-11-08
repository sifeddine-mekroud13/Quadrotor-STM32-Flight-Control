#ifndef MPU6050_H
#define MPU6050_H

typedef struct {
    float acc[3];   /* g */
    float gyro[3];  /* deg/s, bias removed */
} imu_data_t;

int mpu6050_init(void);
void mpu6050_calibrate_gyro(void);
int mpu6050_read(imu_data_t *d);

#endif
