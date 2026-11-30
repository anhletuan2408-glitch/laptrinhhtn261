#ifndef CBB_MPU6050_H
#define CBB_MPU6050_H

#include <stdbool.h>

typedef struct {
    float x_g;
    float y_g;
    float z_g;
} CBB_Accel;

typedef struct {
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
} CBB_ImuData;

bool CBB_MPU6050_Init(void);
bool CBB_MPU6050_ReadAccel(CBB_Accel *accel);
bool CBB_MPU6050_ReadImu(CBB_ImuData *imu);

#endif
